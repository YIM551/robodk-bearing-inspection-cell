"""Connect to an existing RoboDK window, or start one if none is open (Windows)."""
import json
import os
from pathlib import Path
import socket
import subprocess
import time

from robodk import robolink as rl


def running_instances():
    query = """
    $apps = @(Get-Process -Name RoboDK,RoboDK-GL2 -ErrorAction SilentlyContinue)
    if (!$apps.Count) { Write-Output '[]'; exit }
    $listeners = @(Get-NetTCPConnection -State Listen -ErrorAction SilentlyContinue |
        Where-Object { $_.OwningProcess -in $apps.Id })
    $rows = @(foreach ($app in $apps) {
        [pscustomobject]@{ pid=$app.Id; ports=@($listeners | Where-Object OwningProcess -eq $app.Id |
        Select-Object -ExpandProperty LocalPort) }
    })
    ConvertTo-Json -InputObject $rows -Compress
    """
    result = subprocess.run(["powershell.exe", "-NoProfile", "-Command", query], capture_output=True,
                            check=True, creationflags=subprocess.CREATE_NO_WINDOW, timeout=20)
    return json.loads(result.stdout.decode("ascii").strip())


def connect_educational():
    preferred = int(os.environ.get("BEARING_EDU_PORT", 20632))
    active = running_instances()
    ports = {p for row in active for p in row["ports"]}
    if active:
        # Reuse even a standard installation's normal 20500 window. No camera popup is needed.
        candidates = [p for p in dict.fromkeys([preferred, 20500, *sorted(ports)]) if p in ports]
    else:
        exe = Path(os.environ.get("ROBODK_HOME", "C:/RoboDK")) / "bin" / "RoboDK-GL2.exe"
        if not exe.is_file():
            raise FileNotFoundError(exe)
        proc = subprocess.Popen([str(exe), f"-PORT={preferred}", "-NOSPLASH", "-AllowExternalAPI"],
                                env={**os.environ, "QT_OPENGL": "software"})
        for _ in range(100):
            try:
                with socket.create_connection(("127.0.0.1", preferred), .3):
                    break
            except OSError:
                if proc.poll() is not None:
                    raise RuntimeError("RoboDK exited during startup")
                time.sleep(.25)
        candidates = [preferred]
    for port in candidates:
        # Explicit IP prevents the SDK from launching another window on a failed connection.
        r = rl.Robolink(robodk_ip="127.0.0.1", port=port)
        if r.Connect() != 1:
            continue
        license_name = r.License()[0]
        if "educat" not in license_name.lower():
            r.Disconnect()
            raise RuntimeError("This run requires the educational license. Current license: " + license_name)
        r.setRunMode(rl.RUNMODE_SIMULATE)
        return r, license_name
    raise RuntimeError("Cannot reach the existing RoboDK window. Enable the local RoboDK API and try again.")
