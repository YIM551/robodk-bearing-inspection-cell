"""Open or reuse the local B001 RoboDK simulator and load the copied station."""
import os
from pathlib import Path
import shutil
import socket
import subprocess
import tempfile
import time

from robodk import robolink as rl

HERE = Path(__file__).resolve().parent
SOURCE = HERE / "skeleton" / "261204.관통프로젝트.rdk"
STATION = HERE / "Bearing_B001.rdk"
STAMP = "skeleton-bearing-b001-v1"
LOT_STATION = HERE / "Bearing_Lot.rdk"
LOT_STAMP = "skeleton-bearing-lot-v1"


def listening(port):
    try:
        with socket.create_connection(("127.0.0.1", port), .25):
            return True
    except OSError:
        return False


def connect(port):
    if not listening(port):
        exe = Path(os.environ.get("ROBODK_HOME", "C:/RoboDK")) / "bin/RoboDK-GL2.exe"
        proc = subprocess.Popen([str(exe), "-NEWINSTANCE", f"-PORT={port}", "-NOSPLASH",
                                 "-AllowExternalAPI"], env={**os.environ, "QT_OPENGL": "software"})
        for _ in range(120):
            if listening(port):
                break
            if proc.poll() is not None:
                raise RuntimeError("RoboDK exited during startup")
            time.sleep(.25)
        else:
            raise TimeoutError(f"RoboDK did not open its local API on {port}")
    r = rl.Robolink(robodk_ip="127.0.0.1", port=port)
    r.setRunMode(rl.RUNMODE_SIMULATE)
    if r.RunMode() != rl.RUNMODE_SIMULATE:
        raise RuntimeError("Simulation mode is required")
    return r


def get_station(r, target=STATION, source=SOURCE, schema="B001_SCHEMA", stamp=STAMP):
    for s in r.getOpenStations():
        if s.Name() == target.stem:
            r.setActiveStation(s)
            if r.getParam(schema) != stamp or Path(r.getParam("FILE_OPENSTATION")).resolve() != target:
                raise RuntimeError(f"Another open station uses the name {target.stem}")
            return s, False
    if target.is_file():
        s = r.AddFile(str(target))
        if not s.Valid() or r.getParam(schema) != stamp:
            raise RuntimeError(f"Unrecognized project station at {target}")
        return s, False
    # Load from a temporary copy so RoboDK cannot save changes back into the supplied skeleton.
    with tempfile.TemporaryDirectory(prefix="bearing_b001_build_") as tmp:
        scratch = Path(tmp) / "B001 construction.rdk"
        shutil.copyfile(source, scratch)
        s = r.AddFile(str(scratch))
    if not s.Valid():
        raise RuntimeError(f"Cannot open {source}")
    r.setActiveStation(s)
    return s, True
