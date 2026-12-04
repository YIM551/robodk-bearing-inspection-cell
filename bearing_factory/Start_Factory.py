"""Launch the local operator panel from this RoboDK station."""
import os
from pathlib import Path
import subprocess
from robodk.robolink import Robolink

if __name__ == "__main__":
    link = Robolink()
    folder = Path(link.getParam("PATH_OPENSTATION"))
    port = str(link.PORT)
    link.Disconnect()
    runner = folder / "launch_factory.ps1"
    if not runner.is_file():
        raise FileNotFoundError("Keep Bearing_Factory.rdk with its launcher.")
    env = os.environ.copy()
    env.pop("PYTHONPATH", None)
    subprocess.Popen(["powershell.exe", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File",
                      str(runner), "--port", port, "--auto-start"], cwd=folder, env=env,
                     creationflags=subprocess.CREATE_NO_WINDOW)
