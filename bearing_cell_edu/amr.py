"""Omron LD-250 transport lane, loading deck and dock interlocks (millimetres)."""

from math import ceil, hypot
from pathlib import Path
import time

from robodk import robolink as rl
from robodk.robomath import Mat, eye, transl

from geometry import Mesh, rgba


AMR_NAME = "Omron LD-250"
DECK_NAME = "LD-250 single-tray deck"
PAYLOAD_NAME = "LD-250 tray seat"
STRIPES_NAME = "Transport lane markings"
BODY_LINK = 4
LANE_Y = 180.0
STANDBY_X = -1675.0
DOCK_X = -915.0
PACK_X = -2600.0
SEAT_OFFSET = (340.0, 0.0, 700.0)
DOCK_TRAY_XYZ = (DOCK_X + SEAT_OFFSET[0], LANE_Y, SEAT_OFFSET[2])
PACK_TRAY_XYZ = (PACK_X + SEAT_OFFSET[0], LANE_Y, SEAT_OFFSET[2])
STEP_MM = 20.0
POSITION_TOL_MM = 0.35


def _name(r, name, kind):
    item = r.Item(name, kind)
    if not item.Valid() or item.Name() != name:
        raise RuntimeError(f"Missing station item: {name}")
    return item


def _shape(r, mesh, parent, name, pose):
    shapes = []
    for color, points in mesh.faces.items():
        shapes.extend([Mat([list(p) for p in points]).tr(), list(color)])
    item = r.AddShape(shapes)
    item.setName(name)
    item.setParent(parent)
    item.setPose(pose)
    item.setVisible(True, False)
    return item


def _deck():
    """Load shelf at z=700, bolted through uprights to the mobile platform."""
    steel, top, trim = rgba(85, 102, 110), rgba(199, 207, 207), rgba(43, 128, 133)
    mesh = Mesh()
    # Mesh origin is the centre of a bearing, on the tray's bottom plane.
    mesh.box(steel, (-185, -112, -222), (93, 112, -207))
    for x in (-141, 68):
        for y in (-82, 82):
            mesh.box(steel, (x - 12, y - 12, -207), (x + 12, y + 12, -14))
    mesh.box(steel, (-160, -100, -14), (160, 100, -5))
    mesh.box(top, (-66, -62, -5), (158, 62, 0))
    for y in (-60, 56):
        mesh.box(trim, (-58, y, 0), (150, y + 3, 3))
    return mesh


def _markings():
    """A slab, station paint and two apron labels, all below wheel contact."""
    mesh = Mesh()
    lane, pack, handoff = rgba(84, 101, 103), rgba(49, 145, 94), rgba(219, 147, 44)
    mesh.box(rgba(189, 193, 184), (-3300, -1000, -16), (950, 760, -8))
    # The apron on the near side keeps the station names visible when occupied.
    for center, color, label in ((PACK_X, pack, "PACK"), (DOCK_X, handoff, "DOCK")):
        mesh.box(color, (center - 500, LANE_Y + 420, -7),
                 (center + 500, LANE_Y + 440, -5))
        _floor_label(mesh, label, center, LANE_Y + 554)
    for y in (LANE_Y - 390, LANE_Y + 390):
        for x in range(-3100, -400, 150):
            mesh.box(lane, (x, y, -4), (x + 80, y + 9, -2))
    for center, color in ((PACK_X, pack), (DOCK_X, handoff)):
        for side in (-1, 1):
            x = center + side * 505
            for edge in (-1, 1):
                y = LANE_Y + edge * 374
                mesh.box(color, (min(x, x - side * 82), y - 5, -4),
                         (max(x, x - side * 82), y + 5, -2))
                mesh.box(color, (x - 5, min(y, y - edge * 68), -4),
                         (x + 5, max(y, y - edge * 68), -2))
    return mesh


def _floor_label(mesh, word, x, y):
    """Paint letter strokes on the slab, facing the overview from the +Y aisle."""
    glyphs = {
        "P": [[(0,0),(0,1),(.74,1),(1,.8),(1,.63),(.74,.5),(0,.5)]],
        "A": [[(0,0),(.41,1),(.59,1),(1,0)],[(.18,.42),(.82,.42)]],
        "C": [[(1,.85),(.77,1),(.20,1),(0,.79),(0,.21),(.20,0),(.77,0),(1,.15)]],
        "K": [[(0,0),(0,1)],[(1,1),(0,.43)],[(.36,.63),(1,0)]],
        "D": [[(0,0),(0,1),(.62,1),(1,.72),(1,.28),(.62,0),(0,0)]],
        "O": [[(.22,0),(0,.21),(0,.79),(.22,1),(.78,1),(1,.79),(1,.21),(.78,0),(.22,0)]],
    }
    ink = rgba(39, 59, 63)
    letter_w, letter_h, pitch = 75, 85, 105
    start_x = x + ((len(word)-1)*pitch + letter_w)/2
    for i, char in enumerate(word):
        for path in glyphs[char]:
            for a, b in zip(path, path[1:]):
                ax, ay = start_x-i*pitch-a[0]*letter_w, y-a[1]*letter_h
                bx, by = start_x-i*pitch-b[0]*letter_w, y-b[1]*letter_h
                length = hypot(bx-ax, by-ay)
                nx, ny = -6*(by-ay)/length, 6*(bx-ax)/length
                mesh.quad(ink, (ax+nx, ay+ny, -3), (ax-nx, ay-ny, -3),
                          (bx-nx, by-ny, -3), (bx+nx, by+ny, -3))


def build_mobile(r, station):
    model = Path(__file__).resolve().parents[1] / "Models" / "Omron-LD-250.robot"
    body = r.AddFile(str(model), station)
    if not body.Valid() or len(body.Joints().list()) != 4:
        raise RuntimeError(f"Cannot load four-axis LD-250 from {model}")
    body.setName(AMR_NAME)
    body.Parent().setPose(eye(4))
    body.Parent().setVisible(False)
    body.setVisible(True, False)
    seat = r.AddFrame(PAYLOAD_NAME, body)
    seat.setPose(transl(*SEAT_OFFSET))
    seat.setVisible(False)
    _shape(r, _deck(), body, DECK_NAME, transl(*SEAT_OFFSET))
    _shape(r, _markings(), station, STRIPES_NAME, eye(4))
    body.Parent().setParam("Tree", "collapse")
    mobile = Mobile(r)
    mobile.reset()
    return mobile


class Mobile:
    """Drive the catalogue model using its X, Y, Z and heading coordinates.

    This aisle uses forward travel for docking and straight reverse travel to
    the packing bay. Both runs hold the lateral, vertical and heading axes
    fixed. The LD-250's CAD chassis is on its native last link (number 4).
    """

    def __init__(self, r):
        self.body = _name(r, AMR_NAME, rl.ITEM_TYPE_ROBOT)
        self.deck = _name(r, DECK_NAME, rl.ITEM_TYPE_OBJECT)
        self.payload_frame = _name(r, PAYLOAD_NAME, rl.ITEM_TYPE_FRAME)
        self._moving = False
        self.samples = []

    @property
    def stopped(self):
        return not self._moving and not self.body.Busy()

    def _at(self, x):
        expected = [x, LANE_Y, 0.0, 0.0]
        actual = self.body.Joints().list()
        return len(actual) == 4 and all(abs(a - b) <= POSITION_TOL_MM
                                        for a, b in zip(actual, expected))

    def docked(self):
        return self.stopped and self._at(DOCK_X)

    def at_pack(self):
        return self.stopped and self._at(PACK_X)

    def reset(self):
        """Station initialisation, while the inspection controller resets the lot."""
        self.body.setJoints([STANDBY_X, LANE_Y, 0, 0])
        self._moving = False
        self.samples.clear()

    def payloads(self):
        return [item for item in self.payload_frame.Childs()
                if item.Type() == rl.ITEM_TYPE_OBJECT]

    def validate_payload(self, tray):
        if self.payloads() != [tray]:
            raise RuntimeError("LD-250 tray identity or occupancy mismatch")
        pose = tray.Pose()
        if max(abs(v) for v in pose.Pos()) > POSITION_TOL_MM:
            raise RuntimeError("LD-250 tray not seated at its loading datum")
        if max(abs(pose[i, j] - float(i == j))
               for i in range(3) for j in range(3)) > 0.002:
            raise RuntimeError("LD-250 tray orientation does not match its nest")
        return True

    def _travel(self, destination, name, on_step, tray):
        start = self.body.Joints().list()[0]
        steps = max(1, ceil(abs(destination - start) / STEP_MM))
        self._moving = True
        try:
            for step in range(1, steps + 1):
                x = start + (destination - start) * step / steps
                self.body.setJoints([x, LANE_Y, 0.0, 0.0])
                if not self._at(x):
                    raise RuntimeError("LD-250 position feedback outside tolerance")
                if tray is not None:
                    self.validate_payload(tray)
                    expected = (x + SEAT_OFFSET[0], LANE_Y, SEAT_OFFSET[2])
                    if max(abs(a - b) for a, b in zip(tray.PoseAbs().Pos(), expected)) > POSITION_TOL_MM:
                        raise RuntimeError("Product failed to follow the moving LD-250")
                if on_step is not None:
                    on_step(f"LD-250 {name} {step}/{steps}")
                self.samples.append((name, round(x, 2)))
                time.sleep(0.022)
        finally:
            self._moving = False

    def move_to_dock(self, on_step=None):
        if not self.stopped or self.payloads() or not self._at(STANDBY_X):
            raise RuntimeError("Dispatch requires an empty LD-250 at standby")
        self._travel(DOCK_X, "docking", on_step, None)
        if not self.docked():
            raise RuntimeError("LD-250 has not docked")

    def move_to_pack(self, on_step=None, *, tray, arm_clear):
        if not self.docked() or not arm_clear():
            raise RuntimeError("Departure requires a stopped docked LD-250 and cleared robot arm")
        self.validate_payload(tray)
        self._travel(PACK_X, "packing", on_step, tray)
        if not self.at_pack():
            raise RuntimeError("LD-250 failed to stop at packing")
