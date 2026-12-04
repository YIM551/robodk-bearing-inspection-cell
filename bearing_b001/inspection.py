"""Bearing lot carriers and two shared RoboDK inspection fixtures (millimetres)."""

from dataclasses import dataclass
from itertools import count
from math import degrees, radians
from pathlib import Path
import sys
import tempfile
import time

from robodk.robomath import eye, pose_angle, rotz, transl

PROJECT = Path(__file__).resolve().parents[1]
for module_dir in (PROJECT, PROJECT / "bearing_cell", PROJECT / "bearing_cell_edu"):
    if str(module_dir) not in sys.path:
        sys.path.append(str(module_dir))

from bearing_cell import geometry
from bearing_cell.station import shape
from bearing_cell.vision import inspect_seal as evaluate_seal
from bearing_cell_edu.inspection import optical_frame


PICK_TAB = geometry.PICK_TAB
VIBRATION_INPUTS = {"B001": 0.42, "B002": 0.42, "B003": 1.34}
VIBRATION_INDEX = VIBRATION_INPUTS["B001"]
VIBRATION_THRESHOLD = 1.00
OPTICAL_HOUSING = "B001 vision camera housing"
ROTARY_SPINDLE = "B001 measuring spindle"
ROTARY_PROBE = "B001 vibration probe"


def _shape(r, frame, name, mesh):
    return shape(r, name, mesh.faces.items(), frame, eye(4))


def create_product(r, station, feed, code="B001"):
    """Create the requested bearing and its carrier as a single rigid station item."""
    if code not in VIBRATION_INPUTS:
        raise ValueError(f"Unknown bearing identifier: {code}")
    if not station.Valid() or not feed.Valid():
        raise ValueError(f"Missing {code} station or infeed datum")
    groups = list(geometry.tray().faces.items())
    bx, by, bz = geometry.BEARING_ON_TRAY
    for color, points in geometry.bearing(sealed=code != "B002").faces.items():
        groups.append((color, [(x + bx, y + by, z + bz) for x, y, z in points]))
    return shape(r, code, groups, feed, eye(4))


def create_stand(r, frame, name):
    """Build a tray stand with its top surface on the supplied carrier datum."""
    return _shape(r, frame, name, geometry.output_table())


@dataclass
class Optics:
    frame: object
    housing: object


@dataclass
class Rotary:
    frame: object
    spindle: object
    probe: object


def create_optics(r, frame):
    _shape(r, frame, "B001 vision nest", geometry.fixture())
    return Optics(frame, _shape(r, frame, OPTICAL_HOUSING, geometry.camera()))


def create_rotary(r, frame):
    _shape(r, frame, "B001 rotary gauge body", geometry.fixture())
    spindle = geometry.spindle()
    # At full travel the hub seats against the underside of the inner race at Z=8.
    spindle.ring(geometry.STEEL, (0, 0), 10.5, 16.5, -18, -14)
    return Rotary(frame, _shape(r, frame, ROTARY_SPINDLE, spindle),
                  _shape(r, frame, ROTARY_PROBE, geometry.probe()))


def _child(frame, name):
    for child in frame.Childs():
        if child.Name() == name:
            return child
    raise RuntimeError(f"Missing {name} under {frame.Name()}")


def find_optics(r, frame):
    return Optics(frame, _child(frame, OPTICAL_HOUSING))


def find_rotary(r, frame):
    return Rotary(frame, _child(frame, ROTARY_SPINDLE), _child(frame, ROTARY_PROBE))


def _require_seated(frame, part):
    if not frame.Valid() or not part.Valid():
        raise RuntimeError("The bearing carrier and its inspection datum must exist")
    code = part.Name()
    if code not in VIBRATION_INPUTS:
        raise RuntimeError(f"Unexpected bearing carrier: {code}")
    if part.Parent() != frame:
        raise RuntimeError(f"{code} is not seated on {frame.Name()}")
    relative = frame.PoseAbs().inv() * part.PoseAbs()
    error_mm = sum(value ** 2 for value in relative.Pos()) ** 0.5
    if error_mm > 0.5 or degrees(pose_angle(relative)) > 0.5:
        raise RuntimeError(f"{code} is outside the {frame.Name()} inspection datum")
    return code


def inspect_seal(r, optics, part, output_dir):
    """Photograph the seated bearing through the fixture's calibrated virtual lens."""
    code = _require_seated(optics.frame, part)
    folder = Path(output_dir)
    folder.mkdir(parents=True, exist_ok=True)
    # A fresh, empty directory prevents a failed capture from reusing an old frame.
    with tempfile.TemporaryDirectory(prefix="bearing_optics_") as tmp:
        for exposure in range(1, 4):
            raw = Path(tmp) / f"lens_{exposure}.png"
            png = optical_frame(r, optics.frame, raw)
            _require_seated(optics.frame, part)
            metrics = evaluate_seal(png)
            # Following a station/tab switch, OpenGL can return a blank first frame.
            if metrics.get("reason") != "insufficient contrast":
                break
            r.Update()
            time.sleep(.2)
        for attempt in count(1):
            stem = code if attempt == 1 else f"{code}_{attempt:02d}"
            raw_name, image_name = f"{stem}_lens.png", f"{stem}_seal.png"
            if (folder / image_name).exists():
                continue
            try:
                raw_file = (folder / raw_name).open("xb")
            except FileExistsError:
                continue
            with raw_file:
                raw_file.write(raw.read_bytes())
            (folder / image_name).write_bytes(png)
            break
    return {**metrics, "product": code, "exposures": exposure, "passed": metrics["seal"] == "PRESENT",
            "source": "RoboDK calibrated fixture view",
            "raw_image": raw_name, "image": image_name}


def inspect_rotation(r, rotary, part, animate=True):
    """Engage the spindle and probe; the vibration index is an educational input."""
    code = _require_seated(rotary.frame, part)
    spindle_home, probe_home = eye(4), eye(4)
    spindle_up = transl(*geometry.SPINDLE_TRAVEL)
    try:
        rotary.spindle.setPose(spindle_up)
        rotary.probe.setPose(transl(*geometry.PROBE_TRAVEL))
        for angle in (range(0, 361, 30) if animate else (360,)):
            rotary.spindle.setPose(spindle_up * rotz(radians(angle)))
            r.Update()
            if animate:
                time.sleep(0.04)
        _require_seated(rotary.frame, part)
    finally:
        rotary.probe.setPose(probe_home)
        rotary.spindle.setPose(spindle_home)
        r.Update()
    index = VIBRATION_INPUTS[code]
    return {"source": "simulated", "product": code, "index": index,
            "threshold": VIBRATION_THRESHOLD, "passed": index <= VIBRATION_THRESHOLD,
            "spindle_degrees": 360}
