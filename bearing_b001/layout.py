"""Transport datums and simulated axes for the supplied RoboDK station, in mm."""

from math import ceil, cos, dist, radians, sin
from time import sleep

from robodk import robolink as rl
from robodk.robomath import Mat, eye, transl
from bearing_cell.geometry import Mesh, rgba


# World coordinates measured on the original station. CON1 surface is 2 mm
# below its origin. CON2's native moving frame already lies on its belt.
FIXED = {
    "feed": (-980, -1090, 148),
    "con1_pick": (-2250, -1090, 148),
    "inspection": (-2060, -640, 380),
    "handoff": (-2440, 0, 400),
    "gauge": (-2060, 490, 390),
    "con2_load": (-2260, 1100, 366.5),
    "con2_pick": (-600, 1100, 366.5),
    "pallet": (1940, 2300, 190.13),
}
DECK_OFFSET = (265, 0, 515)
# AGV1 has world base (500,-2340,20). Waypoints are chassis XY in world
# coordinates. The east end of the original U-shaped enclosure is open.
STANDBY = (500, -2340)
LOAD = (165, 1100)
PACK = (2770, 2300)
EAST_AISLE_X = 3150
FRAME_NAMES = {key: "B001 datum " + key for key in (*FIXED, "deck")}
DECK_SHELF = "B001 AGV loading shelf"
TOLERANCE = 0.4
# Three 210 mm trays with 50 mm free between them. The last tray starts at
# the single-product feed datum; even its vacuum tab is fully on the belt.
LOT_START_X = (-1500, -1240, -980)


def _item(r, name, kind):
    obj = r.Item(name, kind)
    if not obj.Valid() or obj.Name() != name:
        raise RuntimeError(f"Missing station item {name}")
    return obj


def _level_seat(part, frame):
    if part.Parent() != frame:
        raise RuntimeError(f"{part.Name()} is not attached to {frame.Name()}")
    delta = frame.PoseAbs().inv() * part.PoseAbs()
    if dist(delta.Pos(), (0, 0, 0)) > TOLERANCE or any(
        abs(delta[i,j] - int(i == j)) > .003 for i in range(3) for j in range(3)
    ):
        raise RuntimeError(f"{part.Name()} is misaligned at {frame.Name()}")


def _create_frame(r, name, parent, pose):
    frame = r.AddFrame(name, parent)
    frame.setPose(pose)
    frame.setVisible(False)
    return frame


def _shape(r, parent, name, mesh):
    packets = []
    for color, vertices in mesh.faces.items():
        packets.extend([Mat([list(v) for v in vertices]).tr(), list(color)])
    obj = r.AddShape(packets)
    obj.setName(name)
    obj.setParent(parent)
    obj.setPose(eye(4))
    obj.setVisible(True, False)


def _add_deck(r, seat):
    # Shelf uprights start on the measured flat chassis roof at local Z=383.
    mesh = Mesh()
    steel, plate = rgba(83, 101, 108), rgba(182, 199, 201)
    for x in (-76, 80):
        for y in (-50, 50):
            mesh.box(steel, (x-7, y-7, -132), (x+7, y+7, -10))
    mesh.box(plate, (-92,-69,-10), (155,69,0))
    _shape(r, seat, DECK_SHELF, mesh)


def ensure_fixture_supports(r, frames):
    """Seat the camera, handoff table and gauge on floor-mounted benches."""
    steel, plate = rgba(106, 127, 132), rgba(143, 164, 167)
    for key, left, right, top in (("inspection",-143,116,-104), ("handoff",-70,163,-90),
                                  ("gauge",-91,116,-104)):
        name = "B001 pedestal " + key
        frame = frames[key]
        if any(child.Name() == name for child in frame.Childs()):
            continue
        floor = 25 - frame.PoseAbs().Pos()[2]
        mesh = Mesh()
        mesh.box(plate, (left,-80,top-10), (right,80,top))
        for x in (left+12, right-12):
            for y in (-68, 68):
                mesh.box(steel, (x-8,y-8,floor), (x+8,y+8,top-10))
        _shape(r, frame, name, mesh)


def build_layout(r, station):
    """Add transport datums to a fresh station copy without moving its equipment."""
    if r.RunMode() != rl.RUNMODE_SIMULATE or station != r.ActiveStation():
        raise RuntimeError("Build requires the active simulation station")
    main = _item(r, "Main Base", rl.ITEM_TYPE_FRAME)
    pallet = _item(r, "Pallet", rl.ITEM_TYPE_OBJECT)
    for key, position in FIXED.items():
        parent = pallet if key == "pallet" else main
        _create_frame(r, FRAME_NAMES[key], parent, parent.PoseAbs().inv() * transl(*position))
    mobile = _item(r, "AGV1", rl.ITEM_TYPE_ROBOT)
    seat = _create_frame(r, FRAME_NAMES["deck"], mobile, transl(*DECK_OFFSET))
    _add_deck(r, seat)
    return Layout(r)


class Layout:
    def __init__(self, r):
        self.r = r
        self.frames = {key: _item(r, name, rl.ITEM_TYPE_FRAME) for key, name in FRAME_NAMES.items()}
        self._sim_only()
        ensure_fixture_supports(r, self.frames)
        self.belts = {name: _item(r, name, rl.ITEM_TYPE_ROBOT) for name in ("CON1", "CON2")}
        self.carriers = {name: _item(r, name + " Sub", rl.ITEM_TYPE_FRAME) for name in self.belts}
        self.mobile = _item(r, "AGV1", rl.ITEM_TYPE_ROBOT)
        self.mobile_arm = _item(r, "RB3", rl.ITEM_TYPE_ROBOT)
        self.mobile_tool = _item(r, "RB3_Tool", rl.ITEM_TYPE_TOOL)
        self.shelf = _item(r, DECK_SHELF, rl.ITEM_TYPE_OBJECT)
        # The CAD places the native wheel tread at z=20 on a floor with top
        # z=25. The new shelf feet bolt to the chassis roof at z=403.
        # Only these permanent support contacts on native link 4 are exempt.
        room = _item(r, "Room", rl.ITEM_TYPE_OBJECT)
        for support in (room, self.shelf):
            if not r.setCollisionActivePair(rl.COLLISION_OFF, self.mobile, support, 4, 0):
                raise RuntimeError(f"Cannot register AGV1 support contact with {support.Name()}")
        self.blockers = [*self.belts.values(), _item(r, "Panels", rl.ITEM_TYPE_OBJECT),
                         _item(r, "Pallet", rl.ITEM_TYPE_OBJECT)]
        self.motion_trace = []
        self._pending = []
        self.on_step = None
        self.delay = .014
        self.moving = False

    def _sim_only(self):
        if self.r.RunMode() != rl.RUNMODE_SIMULATE:
            raise RuntimeError("Transport requires RoboDK simulation mode")

    def reset(self, product=None):
        self._sim_only()
        if self.moving:
            raise RuntimeError("Cannot reset axes in motion")
        if product is not None:
            product.setParent(self.frames["feed"])
            product.setPose(eye(4))
        for belt in self.belts.values():
            belt.setJoints([0])
        self.mobile.setJoints([0,0,0,0])
        self.motion_trace.clear()
        self._pending.clear()

    def prepare_lot(self, parts):
        """Reset once and put the ordered lot on the original moving CON1 link."""
        parts = list(parts)
        if len(parts) != len(LOT_START_X) or any(
            not part.Valid() or part.Type() != rl.ITEM_TYPE_OBJECT for part in parts
        ) or len({part.item for part in parts}) != len(parts):
            raise ValueError("Supply three distinct product objects in feed order")
        self.reset()
        carrier = self.carriers["CON1"]
        home = carrier.PoseAbs().inv()
        _, y, z = FIXED["feed"]
        for part, x in zip(parts, LOT_START_X):
            part.setParent(carrier)
            part.setPose(home * transl(x, y, z))
            self._pending.append((part, x))

    def index_next(self, product, on_step=None):
        """Advance every waiting tray, release only the queue head at RB1."""
        self._sim_only()
        belt = self.belts["CON1"]
        if self.moving or belt.Busy() or not self._pending or self._pending[0][0] != product:
            raise RuntimeError("CON1 requires a stopped axis and the next queued product")
        finish = self.frames["con1_pick"]
        if any(c.Type() == rl.ITEM_TYPE_OBJECT for c in finish.Childs()):
            raise RuntimeError("Clear the previous product from the CON1 pickup before indexing")
        axis = belt.Joints().list()[0]
        _, y, z = FIXED["feed"]
        queue = [part for part, x in self._pending]
        for part, x in self._pending:
            if part.Parent() != self.carriers["CON1"] or dist(part.PoseAbs().Pos(), (x+axis,y,z)) > TOLERANCE:
                raise RuntimeError(f"{part.Name()} is outside its assigned CON1 seat")
        self._advance_belt("CON1", queue, finish, on_step)
        self._pending.pop(0)

    def _tick(self, callback):
        if callback is not None:
            callback()
        if self.delay:
            sleep(self.delay)

    def _index(self, name, source, dest, product, on_step):
        self._sim_only()
        belt = self.belts[name]
        if self.moving or belt.Busy() or abs(belt.Joints().list()[0]) > TOLERANCE:
            raise RuntimeError(f"{name} is not at its starting station")
        start, finish = self.frames[source], self.frames[dest]
        _level_seat(product, start)
        product.setParentStatic(self.carriers[name])
        self._advance_belt(name, [product], finish, on_step)

    def _advance_belt(self, name, products, finish, on_step):
        belt = self.belts[name]
        axis_start = belt.Joints().list()[0]
        starts = [part.PoseAbs().Pos() for part in products]
        travel = finish.PoseAbs().Pos()[0] - starts[0][0]
        count = max(1, ceil(abs(travel)/30))
        head = products[0]
        self.moving = True
        try:
            error = 0.0
            for step in range(1,count+1):
                offset = travel * step/count
                belt.setJoints([axis_start + offset])
                for part, initial in zip(products, starts):
                    expected = [initial[0]+offset, *initial[1:]]
                    error = max(error, dist(part.PoseAbs().Pos(), expected))
                    if error > TOLERANCE:
                        raise RuntimeError(f"{part.Name()} did not follow {name} axis")
                self._tick(on_step or self.on_step)
            head.setParentStatic(finish)
            _level_seat(head, finish)
            self.motion_trace.append(dict(device=name, steps=count, distance_mm=abs(travel),
                                          product=head.Name(), moving_products=[p.Name() for p in products],
                                          axis_end_mm=axis_start+travel, max_follow_error_mm=round(error, 4)))
        finally:
            self.moving = False

    def index_con1(self, product, on_step=None):
        self._index("CON1", "feed", "con1_pick", product, on_step)

    def index_con2(self, product, on_step=None):
        self._index("CON2", "con2_load", "con2_pick", product, on_step)

    def _at(self, xy, heading=0):
        actual = self.mobile.Joints().list()
        target = [xy[0]-STANDBY[0], xy[1]-STANDBY[1], 0, heading]
        return max(abs(a-b) for a,b in zip(actual,target)) < TOLERANCE

    def require_stopped(self, dock):
        position = {"load": LOAD, "pack": PACK, "standby": STANDBY}[dock]
        if self.moving or self.mobile.Busy() or not self._at(position):
            raise RuntimeError(f"AGV1 must be stopped at {dock}")
        return True

    def _drive(self, depart, arrive, origin, destination, product, on_step):
        self._sim_only()
        self.require_stopped(depart)
        current = self.mobile_arm.Joints().list()
        parked = self.mobile_arm.JointsHome().list()
        if self.mobile_arm.Busy() or max(abs(a-b) for a,b in zip(current, parked)) > 0.15:
            raise RuntimeError("RB3 must be parked before AGV1 departure")
        deck = self.frames["deck"]
        if product is not None:
            _level_seat(product, deck)
        elif any(c != self.shelf for c in deck.Childs()):
            raise RuntimeError("Empty AGV1 required for collection")
        moving_items = [self.mobile, self.mobile_arm, self.mobile_tool, self.shelf]
        if product is not None:
            moving_items.append(product)
        # LD-250 is differential drive. Rotate while stopped at the east aisle,
        # drive the second leg nose-first, then reverse along X into each dock.
        previous = (*origin, 0)
        waypoints = [(EAST_AISLE_X,origin[1],0), (EAST_AISLE_X,origin[1],90),
                     (EAST_AISLE_X,destination[1],90), (EAST_AISLE_X,destination[1],0),
                     (*destination,0)]
        total, rotation, count, pairs, error = 0.0, 0.0, 0, 0, 0.0
        self.moving = True
        try:
            for point in waypoints:
                distance = dist(previous[:2], point[:2])
                turn = abs(point[2] - previous[2])
                steps = max(1, ceil(distance/65), ceil(turn/7))
                for i in range(1,steps+1):
                    x,y,yaw = [a+(b-a)*i/steps for a,b in zip(previous,point)]
                    self.mobile.setJoints([x-STANDBY[0],y-STANDBY[1],0,yaw])
                    if not self._at((x,y), yaw):
                        raise RuntimeError("AGV1 axis feedback error")
                    for moving in moving_items:
                        for obstacle in self.blockers:
                            pairs += 1
                            if self.r.Collision(moving, obstacle):
                                raise RuntimeError(f"AGV1 travel: {moving.Name()} intersects {obstacle.Name()}")
                    if product is not None:
                        angle = radians(yaw)
                        dx, dy, dz = DECK_OFFSET
                        expected = (x + dx*cos(angle)-dy*sin(angle),
                                    y + dx*sin(angle)+dy*cos(angle), 20+dz)
                        error = max(error, dist(product.PoseAbs().Pos(), expected))
                        if error > TOLERANCE:
                            raise RuntimeError("Payload did not follow AGV1")
                    self._tick(on_step or self.on_step)
                count += steps
                total += distance
                rotation += turn
                previous = point
        finally:
            self.moving = False
        self.require_stopped(arrive)
        if product is not None:
            _level_seat(product, deck)
        self.motion_trace.append(dict(device="AGV1", origin=depart, destination=arrive, steps=count,
                                      distance_mm=round(total, 2), rotation_deg=round(rotation, 2),
                                      collision_pair_tests=pairs,
                                      max_follow_error_mm=round(error, 4)))

    def drive_to_load(self, on_step=None):
        self._drive("standby", "load", STANDBY, LOAD, None, on_step)

    def drive_to_pack(self, product, on_step=None):
        self._drive("load", "pack", LOAD, PACK, product, on_step)
