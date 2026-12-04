"""Sampled RB5 motion for the original RoboDK station. Distances are in mm."""

from math import acos, atan2, ceil, cos, degrees, dist, hypot, pi, sin
from time import sleep

from robodk import robolink as rl
from robodk.robomath import rotx, rotz, transl

from bearing_b001.rejects import SURFACES as REJECT_SURFACES
from bearing_cell.geometry import PICK_TAB


# The product touches these surfaces only after alignment at its destination.
SEAT_SURFACES = {
    "B001 datum con1_pick": "CON1",
    "B001 datum inspection": "B001 vision nest",
    "B001 datum handoff": "B001 handoff table",
    "B001 datum gauge": "B001 rotary gauge body",
    "B001 datum con2_load": "CON2",
    "B001 datum con2_pick": "CON2",
    "B001 datum deck": "B001 AGV loading shelf",
    "B001 datum pallet": "Pallet",
    **REJECT_SURFACES,
}
PRODUCT_NAMES = {"B001", "B002", "B003"}


def _errors(actual, expected):
    delta = expected.inv() * actual
    cosine = (sum(delta[i, i] for i in range(3)) - 1) / 2
    return dist(delta.Pos(), (0, 0, 0)), degrees(acos(max(-1, min(1, cosine))))


def _verify(actual, expected, label):
    mm, deg = _errors(actual, expected)
    if mm > 0.4 or deg > 0.15:
        raise RuntimeError(f"{label}: pose error {mm:.3f} mm, {deg:.3f} deg")
    return mm, deg


def _item(r, name, kind):
    item = r.Item(name, kind)
    if not item.Valid() or item.Name() != name:
        raise RuntimeError(f"Missing station item {name}")
    return item


class Arm:
    """Move a gripped tray between two stationary, horizontal seat datums."""

    def __init__(self, r, name):
        if r.RunMode() != rl.RUNMODE_SIMULATE:
            raise RuntimeError("Bearing transfer requires a RoboDK simulation")
        self.r, self.name = r, name
        self.robot = _item(r, name, rl.ITEM_TYPE_ROBOT)
        self.tool = _item(r, name + "_Tool", rl.ITEM_TYPE_TOOL)
        self.tcp = self.tool.PoseTool()
        self.grip = transl(*PICK_TAB) * rotz(pi/2) * rotx(pi)
        self.home_joints = self.robot.JointsHome().list()
        self.lower, self.upper = (limit.list() for limit in self.robot.JointLimits()[:2])
        self.held = None
        self.on_step = None
        self.delay = 0.012
        self.stats = {"joint_samples": 0, "pair_tests": 0, "product_pair_tests": 0,
                      "transfers": [], "seating_contacts": []}
        self.segments = []
        self.obstacles = []
        for other in ("RB1", "RB2", "RB3"):
            if other != name:
                self.obstacles.extend([_item(r, other, rl.ITEM_TYPE_ROBOT),
                                       _item(r, other + "_Tool", rl.ITEM_TYPE_TOOL)])
        for equipment in ("CON1", "CON2", "AGV1"):
            self.obstacles.append(_item(r, equipment, rl.ITEM_TYPE_ROBOT))
        # The two fixed arms are bolted to their own cylindrical mount. Check
        # the other mount, all nearby equipment meshes and the original cargo.
        objects = r.ItemList(rl.ITEM_TYPE_OBJECT)
        self.obstacles.extend(item for item in objects
                              if item.Name() not in PRODUCT_NAMES and item.Name() != name + " Frame Base")
        self.products = [item for item in objects if item.Name() in PRODUCT_NAMES]
        self.obstacles = [(item, item.Name()) for item in self.obstacles]

    def parked(self):
        joints = self.robot.Joints().list()
        return self.held is None and max(abs(a-b) for a,b in zip(joints,self.home_joints)) < 0.15

    def _ik(self, pose, previous):
        solution = self.robot.SolveIK(pose, previous, self.tcp).list()
        if len(solution) < 6:
            raise RuntimeError(f"{self.name}: unreachable TCP at {pose.Pos()}")
        joints = []
        for angle, near, low, high in zip(solution, previous, self.lower, self.upper):
            rotations = [angle + 360 * k for k in range(-2, 3)
                         if low - 1e-6 <= angle + 360 * k <= high + 1e-6]
            if not rotations:
                raise RuntimeError(f"{self.name}: no equivalent joint value inside limits")
            joints.append(min(rotations, key=lambda value: abs(value-near)))
        return joints

    def _vertical(self, contact, clearance, above, seed):
        steps = ceil(clearance / 18)
        path = []
        for i in range(steps + 1):
            fraction = i / steps if above else 1 - i / steps
            pose = transl(0, 0, clearance * fraction) * contact
            seed = self._ik(pose, seed)
            path.append(seed)
        return path

    def _carry(self, start, end, seed):
        # Sweep around the robot column with the tray level. The two placement
        # frames can have different yaw, for example the rotated pallet frame.
        x1, y1, z1 = start.Pos()
        x2, y2, z2 = end.Pos()
        r1, r2 = hypot(x1, y1), hypot(x2, y2)
        angle = atan2(y1, x1)
        sweep = (atan2(y2, x2) - angle + pi) % (2 * pi) - pi
        # Opposite seats at the two AGV docks leave two equal arcs. Use the
        # open +Y aisle. The -Y half of the packing dock faces the fence.
        if abs(abs(sweep) - pi) < 0.01 and sin(angle + sweep/2) < 0:
            sweep += 2*pi if sweep < 0 else -2*pi
        yaw = atan2(start[1, 0], start[0, 0])
        turn = (atan2(end[1, 0], end[0, 0]) - yaw + pi) % (2 * pi) - pi
        count = max(1, ceil((abs(sweep)*max(r1,r2) + abs(r1-r2) + abs(z1-z2))/28),
                    ceil(abs(degrees(turn))/7))
        path = []
        for index in range(1, count + 1):
            t = index/count
            radius = r1 + (r2-r1)*t
            polar = angle + sweep*t
            pose = transl(radius*cos(polar), radius*sin(polar), z1+(z2-z1)*t) * rotz(yaw+turn*t) * rotx(pi)
            joints = self._ik(pose, seed)
            if max(abs(a-b) for a,b in zip(joints,seed)) > 55:
                raise RuntimeError(f"{self.name}: discontinuous IK branch during carry")
            path.append(joints)
            seed = joints
        return path

    def _check_contacts(self, label, landing, gripping):
        actors = [self.robot, self.tool]
        if self.held is not None:
            actors.append(self.held)
        for obstacle, name in self.obstacles:
            for actor in actors:
                self.stats["pair_tests"] += 1
                if not self.r.Collision(actor, obstacle):
                    continue
                if actor == self.held and landing is not None and name == landing[1]:
                    _verify(actor.PoseAbs(), landing[0].PoseAbs(), self.name+" surface contact")
                    self.stats["seating_contacts"].append(name)
                    continue
                raise RuntimeError(f"{self.name} {label}: {actor.Name()} collides with {name}")

        for product in self.products:
            for actor in actors:
                # A rigidly attached tray follows the gripper. It must still
                # clear the robot links, other trays and all unrelated fixtures.
                if actor == product or (actor == self.tool and product == self.held):
                    continue
                self.stats["pair_tests"] += 1
                self.stats["product_pair_tests"] += 1
                if not self.r.Collision(actor, product):
                    continue
                if actor == self.tool and product == gripping:
                    tcp = self.robot.PoseAbs() * self.robot.SolveFK(self.robot.Joints(), self.tcp)
                    _verify(tcp, product.PoseAbs()*self.grip, self.name+" suction contact")
                    continue
                raise RuntimeError(f"{self.name} {label}: {actor.Name()} collides with {product.Name()}")

    def _move(self, targets, label, landing=None, gripping=None):
        if self.r.RunMode() != rl.RUNMODE_SIMULATE:
            raise RuntimeError("Simulation mode changed")
        start_count = self.stats["joint_samples"]
        previous = self.robot.Joints().list()
        for target in targets:
            delta = [b-a for a,b in zip(previous,target)]
            count = max(1, ceil(max(map(abs,delta)) / 4))
            for i in range(1,count+1):
                self.robot.setJoints([a + d*i/count for a,d in zip(previous,delta)])
                self.stats["joint_samples"] += 1
                self._check_contacts(label, landing, gripping)
                if self.on_step is not None:
                    self.on_step()
                if self.delay:
                    sleep(self.delay)
            previous = target
        error = max(abs(a-b) for a,b in zip(self.robot.Joints().list(),previous))
        if error > 0.15:
            raise RuntimeError(f"{self.name} {label}: joint feedback error {error:.3f} deg")
        self.segments.append({"stage": label, "samples": self.stats["joint_samples"]-start_count})

    def home(self):
        if self.held is not None:
            raise RuntimeError(f"{self.name}: cannot park while holding a tray")
        self._move([self.home_joints], "park")
        return self.parked()

    def retreat(self):
        return self.home()

    def transfer(self, part, source, dest):
        if self.held is not None or not all(item.Valid() for item in (part,source,dest)):
            raise RuntimeError(f"{self.name}: invalid transfer or tool occupied")
        # Products may be added after loading a single-product station.
        if len(self.products) < len(PRODUCT_NAMES) or part not in self.products:
            self.products = [item for item in self.r.ItemList(rl.ITEM_TYPE_OBJECT)
                             if item.Name() in PRODUCT_NAMES]
        source_pose, dest_pose = source.PoseAbs(), dest.PoseAbs()
        _verify(part.PoseAbs(), source_pose, self.name+" source seat")
        if any(other != part and other.Parent() == dest for other in self.products):
            raise RuntimeError(f"{self.name}: destination {dest.Name()} is occupied")
        base = self.robot.PoseAbs()
        # The grip remains fixed relative to the bearing. Its rotation follows
        # the destination seat, including the original pallet's quarter turn.
        grip = self.grip
        pick, drop = (base.inv()*p*grip for p in (source_pose,dest_pose))
        if any(abs(p[2,2] + 1) > 0.0001 for p in (pick,drop)):
            raise RuntimeError(f"{self.name}: tray seats must be level")
        # Face the work before reaching, so the shoulder and elbow fold above
        # the original pedestals and above the LD-250 chassis.
        seed = self.home_joints.copy()
        seed[0] = degrees(atan2(pick.Pos()[1], pick.Pos()[0]))
        height = max(pick.Pos()[2], drop.Pos()[2]) + 105.0
        pick_clearance, drop_clearance = height-pick.Pos()[2], height-drop.Pos()[2]
        descent = self._vertical(pick, pick_clearance, False, seed)
        lift = list(reversed(descent))
        carry = self._carry(transl(0,0,pick_clearance)*pick,
                            transl(0,0,drop_clearance)*drop, lift[-1])
        lower = self._vertical(drop, drop_clearance, False, carry[-1])
        self._move([descent[0]], "approach")
        self._move(descent[1:], "pickup", gripping=part)
        _verify(base*self.robot.SolveFK(self.robot.Joints(),self.tcp), source.PoseAbs()*grip,
                self.name+" pickup TCP")
        _verify(part.PoseAbs(), source.PoseAbs(), self.name+" pickup seat")
        part.setParentStatic(self.tool)
        self.held = part
        if part.Parent() != self.tool:
            raise RuntimeError(f"{self.name}: tray attach failed")
        _verify(part.PoseAbs(), source_pose, self.name+" grasp")
        self._move(lift[1:], "lift")
        self._move(carry, "carry")
        surface = SEAT_SURFACES.get(dest.Name(), dest.Name())
        self._move(lower[1:], "place", (dest, surface))
        _verify(base*self.robot.SolveFK(self.robot.Joints(),self.tcp), dest.PoseAbs()*grip,
                self.name+" placement TCP")
        _verify(part.PoseAbs(), dest.PoseAbs(), self.name+" placement seat")
        part.setParentStatic(dest)
        if part.Parent() != dest:
            raise RuntimeError(f"{self.name}: tray release failed")
        self.held = None
        mm, angle = _verify(part.PoseAbs(),dest.PoseAbs(),self.name+" release")
        self._move(list(reversed(lower))[1:], "withdraw")
        self.stats["transfers"].append({"part": part.Name(), "from": source.Name(), "to": dest.Name(),
                                        "release_error_mm": mm, "release_error_deg": angle})
        return self.stats["transfers"][-1]
