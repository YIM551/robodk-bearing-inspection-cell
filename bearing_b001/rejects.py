"""Floor-mounted, separate tray seats for optical and vibration rejects."""

from robodk import robolink as rl
from robodk.robomath import transl

from bearing_b001.layout import _shape
from bearing_cell.geometry import FRAME, output_table, rgba


REJECTS = {
    "SEAL_NG": ((-2680, -230, 375), "Seal NG", rgba(204, 94, 39)),
    "VIB_NG": ((-2700, 250, 385), "Vibration NG", rgba(154, 66, 105)),
}
SURFACES = {label + " seat": label + " stand" for _, label, _ in REJECTS.values()}


def _child(parent, name, kind):
    matches = [c for c in parent.Childs() if c.Name() == name]
    if len(matches) > 1 or (matches and matches[0].Type() != kind):
        raise RuntimeError(f"Ambiguous reject fixture {name} under {parent.Name()}")
    return matches[0] if matches else None


def ensure_rejects(r, station):
    """Return both seat frames, adding missing parts on this active station."""
    if r.RunMode() != rl.RUNMODE_SIMULATE or r.ActiveStation() != station:
        raise RuntimeError("Reject fixtures require the active simulation station")
    frames = {}
    for code, (position, label, color) in REJECTS.items():
        name = label + " seat"
        frame = _child(station, name, rl.ITEM_TYPE_FRAME)
        if frame is None:
            frame = r.AddFrame(name, station)
            frame.setPose(station.PoseAbs().inv() * transl(*position))
            frame.setVisible(False)
        if _child(frame, SURFACES[name], rl.ITEM_TYPE_OBJECT) is None:
            mesh = output_table()
            bottom = 25 - frame.PoseAbs().Pos()[2]
            for x in (-56, 148):
                for y in (-51, 50):
                    mesh.box(FRAME, (x-7, y-7, bottom), (x+7, y+7, -90))
            mesh.box(color, (-65, -62, -33), (159, -57, -11))
            _shape(r, frame, SURFACES[name], mesh)
        frames[code] = frame
    return frames
