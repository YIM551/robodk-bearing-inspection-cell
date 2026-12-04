"""Sequence the bearing inspections and expose a local condition-and-count monitor."""

import base64
import json
import socket
import threading
import time
from contextlib import ExitStack

import cv2

from cell_io import Inspector, LocalServer, Modbus, pack_message
from vision import decode_frame, demo_frame


STATES = {"IDLE": 0, "ARRIVED": 1, "VISION": 2, "SPIN": 3, "HOLD": 4, "RELEASE": 5}
VERDICTS = {"PENDING": 0, "OK": 1, "SEAL_NG": 2, "VIB_NG": 3}
REGISTERS = ("state", "product_number", "result", "arrived", "ok", "ng", "hold",
             "seal_ng", "vib_ng", "stale_replies", "request_number")


class InspectionHeld(RuntimeError):
    """The repeat inspection also failed, so the tray stays in the fixture."""


class CellController:
    def __init__(self, timeout=5.0, modbus_port=0, inspection_port=0, inject_timeout=True,
                 vibration_inputs=None, test_dwell=0.15):
        if timeout <= 0 or test_dwell < 0:
            raise ValueError("timeout must be positive and test dwell cannot be negative")
        self.timeout = timeout
        self.inject_timeout = inject_timeout
        self.test_dwell = test_dwell
        self.vibration_inputs = dict(vibration_inputs if vibration_inputs is not None else
                                     {"B001": 0.42, "B002": 0.42, "B003": 1.34})
        self.inspection_port, self.modbus_port = inspection_port, modbus_port
        self.state = "IDLE"
        self.active = None
        self.result = "PENDING"
        self.request_number = 0
        self.stale_replies = 0
        self.events = []
        self.finished = {}
        self._arrived = set()
        self._lock = threading.RLock()
        self._retry = threading.Event()
        self._start = time.monotonic()
        self._pending = bytearray()
        self._resources = None

    def __enter__(self):
        if self._resources is not None:
            raise RuntimeError("Controller is already running")
        with ExitStack() as stack:
            inspector = LocalServer(self.inspection_port, Inspector, self)
            stack.callback(inspector.close)
            monitor = LocalServer(self.modbus_port, Modbus, self)
            stack.callback(monitor.close)
            self.inspection_port = inspector.server_address[1]
            self.modbus_port = monitor.server_address[1]
            self._socket = stack.enter_context(socket.create_connection(("127.0.0.1", self.inspection_port)))
            self._resources = stack.pop_all()
        return self

    def __exit__(self, *exc):
        self._resources.close()
        self._resources = None

    def _event(self, event, **details):
        with self._lock:
            self.events.append({"time_s": round(time.monotonic()-self._start, 4),
                                "event": event, "product": self.active, **details})

    def snapshot(self):
        with self._lock:
            counts = list(self.finished.values())
            return {"state": self.state, "product": self.active, "result": self.result,
                    "arrived": len(self._arrived), "ok": counts.count("OK"),
                    "ng": counts.count("SEAL_NG")+counts.count("VIB_NG"),
                    "hold": int(self.state == "HOLD"), "seal_ng": counts.count("SEAL_NG"),
                    "vib_ng": counts.count("VIB_NG"), "stale_replies": self.stale_replies,
                    "request_number": self.request_number}

    def registers(self):
        s = self.snapshot()
        s["product_number"] = int(s["product"][1:]) if s["product"] else 0
        s["state"], s["result"] = STATES[s["state"]], VERDICTS[s["result"]]
        return [s[key] for key in REGISTERS]

    def arrive(self, product_id):
        with self._lock:
            if self.active or product_id in self._arrived:
                raise ValueError("Occupied cell or duplicate product ID")
            if (product_id not in self.vibration_inputs or not product_id.startswith("B")
                    or not product_id[1:].isdigit() or not 0 < int(product_id[1:]) <= 65535):
                raise ValueError(f"Invalid or unconfigured product {product_id!r}")
            self._arrived.add(product_id)
            self.active, self.state, self.result = product_id, "ARRIVED", "PENDING"
            self._event("arrived")

    def retry(self):
        with self._lock:
            if self.state == "HOLD":
                self._retry.set()
                return True
            return False

    def _hold(self, reason, attempt, on_hold):
        with self._lock:
            self._retry.clear()
            self.state = "HOLD"
            self._event("hold", reason=reason, snapshot=self.snapshot())
        if attempt >= 2:
            raise InspectionHeld(f"{self.active}: {reason} on repeat inspection")
        if on_hold:
            on_hold(self.active)
        self._retry.wait()
        self._event("retry_approved")

    def _send(self, test, **extra):
        with self._lock:
            self.request_number += 1
            number = self.request_number
        message = {"product": self.active, "test": test, "request": number, **extra}
        self._socket.sendall(pack_message(message))
        self._event("request", test=test, request=number)
        return number

    def _receive(self, test, number):
        deadline = time.monotonic() + self.timeout
        while True:
            while b"\n" not in self._pending:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                self._socket.settimeout(remaining)
                try:
                    data = self._socket.recv(8192)
                except socket.timeout:
                    return None
                if not data:
                    raise ConnectionError("Inspection socket closed")
                self._pending.extend(data)
            line, _, rest = self._pending.partition(b"\n")
            self._pending = bytearray(rest)
            reply = json.loads(line)
            if (reply["product"], reply["test"], reply["request"]) == (self.active, test, number):
                self._event("result", **reply)
                return reply
            with self._lock:
                self.stale_replies += 1
                self._event("stale_ignored", received_request=reply["request"],
                            expected_request=number, received_product=reply["product"],
                            received_test=reply["test"], received_index=reply.get("index"))

    def inspect(self, product_id, on_motion=None, on_hold=None, image=None):
        """Called after tray seating, robot withdrawal and clamp confirmation.

        Motion callbacks are synchronous: they must return only after the requested
        fixture operation is complete. If no hold handler is supplied, Modbus coil
        0 allows an external operator to retry. The runner confirms a deposit with
        placed() only after the tray has physically reached its output position.
        """
        with self._lock:
            if product_id != self.active or self.state != "ARRIVED":
                raise ValueError("Inspections require the active untested tray")
        for attempt in (1, 2):
            with self._lock:
                self.state = "VISION"
            frame = image() if callable(image) else image
            if frame is None and image is None:
                frame = demo_frame(product_id != "B002")
            if frame is None:
                self._hold("camera produced no frame", attempt, on_hold)
                continue
            try:
                ok, encoded = cv2.imencode(".png", decode_frame(frame))
            except (ValueError, cv2.error):
                ok = False
            if not ok:
                self._hold("invalid camera frame", attempt, on_hold)
                continue
            number = self._send("seal", image=base64.b64encode(encoded).decode("ascii"))
            reply = self._receive("seal", number)
            seal = reply["seal"] if reply else "UNKNOWN"
            if seal in ("MISSING", "PRESENT"):
                break
            self._hold("vision response missing or ambiguous", attempt, on_hold)
        if seal == "MISSING":
            return self._release("SEAL_NG")

        for attempt in (1, 2):
            with self._lock:
                self.state = "SPIN"
            self._event("test_engage")
            if on_motion:
                on_motion("test_engage")
            try:
                time.sleep(self.test_dwell)
            finally:
                if on_motion:
                    on_motion("test_retract")
                self._event("test_retract")
            # The test station returns its reading after the mechanical test finishes.
            number = self._send("vibration")
            reply = self._receive("vibration", number)
            if reply is not None:
                return self._release("OK" if reply["index"] <= 1.0 else "VIB_NG")
            self._hold("vibration response timeout", attempt, on_hold)

    def _release(self, verdict):
        with self._lock:
            self.state, self.result = "RELEASE", verdict
            self._event("release", decision=verdict)
        return verdict

    def placed(self, product_id, decision):
        with self._lock:
            if self.finished.get(product_id) == decision:
                return False
            if self.state != "RELEASE" or (product_id, decision) != (self.active, self.result):
                raise ValueError("No matching release for this deposit")
            self.finished[product_id] = decision
            self._event("placed", decision=decision)
            self.active, self.state, self.result = None, "IDLE", "PENDING"
            return True
