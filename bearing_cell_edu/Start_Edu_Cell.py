"""RoboDK station macro that launches the inspection and transport demonstration."""

import os
from pathlib import Path
import subprocess
import sys


def project_directory(station_path):
    source = Path(station_path)
    if source.suffix.lower() == ".rdk":
        source = source.parent
    for candidate in (source, source / "bearing_cell_edu", Path(__file__).resolve().parent):
        if (candidate / "launch.ps1").is_file() and (candidate / "run.py").is_file():
            return candidate
    raise FileNotFoundError("Place Bearing_QC_Edu.rdk and the bearing_cell_edu scripts together.")


def main():
    from robodk.robolink import Robolink

    link = Robolink(robodk_ip="127.0.0.1", port=int(os.environ.get("ROBODK_API_PORT", "20500")))
    try:
        base = project_directory(link.getParam("PATH_OPENSTATION") or os.getcwd())
    except FileNotFoundError:
        base = project_directory(link.getParam("EDU_PROJECT_DIR") or os.getcwd())
    env = os.environ.copy()
    env["BEARING_EDU_PORT"] = str(link.PORT)
    # RoboDK starts macros with its own SDK search path. The runner uses the
    # project's virtual environment. Windows' live environment is case-insensitive.
    env.pop("PYTHONPATH", None)
    shell = Path(os.environ["SystemRoot"]) / "System32/WindowsPowerShell/v1.0/powershell.exe"
    args = [str(shell), "-NoProfile", "-ExecutionPolicy", "RemoteSigned", "-File", str(base / "launch.ps1")]
    if "--manual" in sys.argv[1:]:
        args.append("--manual")
    result = subprocess.run(args, cwd=base, env=env, creationflags=subprocess.CREATE_NO_WINDOW)
    if result.returncode:
        link.ShowMessage("Educational bearing cell stopped. Check the runner output.", False)
        raise SystemExit(result.returncode)


if __name__ == "__main__":
    main()
