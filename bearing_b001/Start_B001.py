"""Run the B001 cycle from the active RoboDK station."""
import os
from pathlib import Path
import subprocess

from robodk.robolink import Robolink


if __name__ == "__main__":
    link = Robolink()
    directory = Path(link.getParam("PATH_OPENSTATION"))
    runner = directory / "launch.ps1"
    if not runner.is_file():
        raise FileNotFoundError("Keep Bearing_B001.rdk and launch.ps1 in the same folder.")
    env = os.environ.copy()
    env.pop("PYTHONPATH", None)
    port = str(link.PORT)
    link.Disconnect()
    results = directory / "results"
    results.mkdir(exist_ok=True)
    with (results / "last_macro_run.log").open("w", encoding="utf-8") as log:
        subprocess.run(["powershell.exe", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File",
                        str(runner), "--port", port], env=env, check=True, cwd=directory,
                       stdout=log, stderr=subprocess.STDOUT)
