"""RoboDK station entry point for a three-bearing inspection lot."""
import os
from pathlib import Path
import subprocess

from robodk.robolink import Robolink


if __name__ == "__main__":
    link = Robolink()
    folder = Path(link.getParam("PATH_OPENSTATION"))
    port = str(link.PORT)
    link.Disconnect()
    runner = folder / "launch.ps1"
    if not runner.is_file():
        raise FileNotFoundError("Keep Bearing_Lot.rdk and launch.ps1 in the same folder.")
    env = os.environ.copy()
    env.pop("PYTHONPATH", None)
    results = folder / "results" / "lot"
    results.mkdir(parents=True, exist_ok=True)
    with (results / "last_macro_run.log").open("w", encoding="utf-8") as log:
        subprocess.run(["powershell.exe", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File",
                        str(runner), "--lot", "--port", port], cwd=folder, env=env,
                       stdout=log, stderr=subprocess.STDOUT, check=True)
