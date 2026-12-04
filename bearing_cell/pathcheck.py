"""RoboDK collision matrix and swept-segment checks for the inspection cell."""

from itertools import combinations


def _items(group):
    if group is None:
        return []
    if hasattr(group, "item"):
        return [group]
    if isinstance(group, dict):
        group = group.values()
    result = []
    for item in group:
        result.extend(_items(item))
    return result


def _key(a, b, la=0, lb=0):
    return tuple(sorted(((a.item, int(la)), (b.item, int(lb)))))


class PathViolation(RuntimeError):
    pass


class CollisionMap:
    def __init__(self, r, robot, tool, carriers, fixed_equipment, conveyor):
        self.r, self.robot, self.tool, self.conveyor = r, robot, tool, conveyor
        self.carriers = {name: _items(parts) for name, parts in carriers.items()}
        self.fixed = {i.item: i for i in _items(fixed_equipment) + [conveyor]}
        self.products = {k: [] for k in self.carriers}
        self.active = set()
        self.baseline = {}
        self.mesh = {i.item: i for i in [robot, tool, *self.fixed.values(), *_items(carriers)]}
        self.names = {i.item: i.Name() for i in self.mesh.values()}
        self.issues, self.exemptions = [], {}
        self.checked_moves = self.checked_poses = 0
        self.joint_step_deg, self.linear_step_mm = 2.0, 5.0
        n = len(robot.Joints().list())
        # The belt mechanism's mesh is on the stationary base (link 0). The
        # mechanical conveyor coordinate moves the feed reference in the station.
        for a, b in combinations(range(n+1), 2):
            if b-a > 1:
                self._add(robot, robot, a, b)
        for link in range(n+1):
            for fixed in self.fixed.values():
                self._add(robot, fixed, link)
            if link < n:
                self._add(robot, tool, link)
            for part in _items(carriers):
                self._add(robot, part, link)
        for fixed in self.fixed.values():
            self._add(tool, fixed)
        for parts in self.carriers.values():
            for part in parts:
                self._add(tool, part)
                for fixed in self.fixed.values():
                    self._add(part, fixed)
        for first, second in combinations(self.carriers.values(), 2):
            for a in first:
                for b in second:
                    self._add(a, b)
        # Remove the station's default blanket pairs between catalog assets in
        # this cell (e.g. bolted gauge bodies). Preserve unrelated station items.
        existing = {_key(a,b,la,lb) for a,b,la,lb in r.CollisionActivePairList()
                    if a.item in self.mesh and b.item in self.mesh}
        self.active = existing
        self._apply(set(self.baseline))
        r.setCollisionActive(1)

    def _add(self, a, b, la=0, lb=0):
        k = _key(a,b,la,lb)
        self.baseline[k] = True

    def _apply(self, requested):
        keys = sorted(self.active.symmetric_difference(requested))
        if keys:
            states = [int(k in requested) for k in keys]
            self.r.setCollisionActivePairList(states, [self.mesh[k[0][0]] for k in keys],
                                              [self.mesh[k[1][0]] for k in keys],
                                              [k[0][1] for k in keys], [k[1][1] for k in keys])
        self.active = requested

    def _refresh(self):
        allowed = set(self.exemptions)
        for exceptions in self.products.values():
            allowed.update(exceptions)
        self._apply(set(self.baseline).difference(allowed))

    def contacts(self, product_id, supports=(), gripping=False):
        """Replace this product's permitted current contacts; do not affect others.

        The runner enables a contact only at approach/touch/lift for its actual
        source or destination and enables the TCP contact only for its active tray.
        Passing an empty set of supports enables every transit obstacle check.
        """
        pieces = self.carriers[product_id]
        allowed = set()
        for support in _items(supports):
            if support.item not in self.fixed:
                raise ValueError(f"Unregistered support: {support.Name()}")
            for part in pieces:
                allowed.add(_key(part, support))
        if gripping:
            allowed.add(_key(pieces[0], self.tool))
        self.products[product_id] = allowed
        self._refresh()

    def fixed_mount(self, a, b, reason, link_a=0, link_b=0):
        """Record a physical mount contact, for example robot base to its pedestal."""
        k = _key(a, b, link_a, link_b)
        if k not in self.baseline or not reason:
            raise ValueError("Unknown collision pair or missing mount justification")
        self.exemptions[k] = reason
        self._refresh()

    def _actual_collisions(self):
        return [{"a": a.Name(), "a_link": la, "b": b.Name(), "b_link": lb}
                for a,b,la,lb in self.r.CollisionPairs()]

    def pose(self, label):
        """Check current robot, conveyors, seated trays, tool and fixtures."""
        self.checked_poses += 1
        if self.r.Collisions():
            self._fail(label, self._actual_collisions(), "collision")

    def _fail(self, label, pairs, cause):
        issue = {"location": label, "cause": cause, "pairs": pairs}
        self.issues.append(issue)
        raise PathViolation(str(issue))

    def preflight(self, motion, destination, label=""):
        """Test the interpolated move, restoring the starting joints even on error."""
        joints = self.robot.Joints().list()
        self.checked_moves += 1
        try:
            mode = motion.upper().replace("MOVE", "")
            if mode == "J":
                result = self.robot.MoveJ_Test(joints, destination, self.joint_step_deg)
            elif mode == "L":
                result = self.robot.MoveL_Test(joints, destination, self.linear_step_mm)
            else:
                raise ValueError(f"Unknown motion {motion!r}")
            if result > 0:
                self._fail(label, self._actual_collisions(), f"swept motion collision ({result})")
            if result < 0:
                self._fail(label, [], f"unreachable or infeasible linear motion ({result})")
        finally:
            self.robot.setJoints(joints)

    def _describe(self, k):
        return [[self.names[node], link] for node, link in k]

    def summary(self):
        actual = {_key(a,b,la,lb) for a,b,la,lb in self.r.CollisionActivePairList()
                  if a.item in self.mesh and b.item in self.mesh}
        missing = self.active.difference(actual)
        return {"move_tests": self.checked_moves, "pose_tests": self.checked_poses,
                "joint_step_deg": self.joint_step_deg, "linear_step_mm": self.linear_step_mm,
                "configured_pairs": len(self.baseline), "enabled_pairs": len(actual),
                "active_pairs": [self._describe(k) for k in sorted(actual)],
                "missing_active_pairs": [self._describe(k) for k in sorted(missing)],
                "fixed_mounts": [{"pair": self._describe(k), "reason": v} for k,v in self.exemptions.items()],
                "intended_current_contacts": {p:[self._describe(k) for k in sorted(ks)] for p,ks in self.products.items()},
                "issues": list(self.issues)}


def configure(r, robot, tool, carriers, fixed_equipment, conveyor):
    """Build the per-link mask. carriers maps product IDs to tray mesh(es), tray first."""
    return CollisionMap(r, robot, tool, carriers, fixed_equipment, conveyor)
