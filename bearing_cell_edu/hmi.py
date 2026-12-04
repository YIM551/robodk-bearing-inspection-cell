"""Inspection and transport telemetry for the educational two-robot cell."""

import argparse
from pathlib import Path
import struct
import sys
import tkinter as tk
from tkinter import ttk


LEGACY_CELL = Path(__file__).resolve().parent.parent / "bearing_cell"
if str(LEGACY_CELL) not in sys.path:
    sys.path.append(str(LEGACY_CELL))

from control import CellController, REGISTERS, STATES, VERDICTS
from monitor import RESULT_NAMES, STATE_NAMES, modbus_request, request_retry


PORT = 15021
PRODUCTS = ("B001", "B002", "B003")
TRANSPORT = ("IDLE", "REQUESTED", "DOCKING", "DOCKED", "LOADING", "LOADED", "IN_TRANSIT", "DELIVERED")
TRANSPORT_LABELS = ("대기", "운송 요청", "도킹 대기", "도킹 완료", "트레이 적재 중", "상판 적재 완료", "포장 구역으로 이동", "운송 완료")
LOCATIONS = ("STANDBY", "ROUTE_DOCK", "DOCK", "ROUTE_PACK", "PACK")
LOCATION_LABELS = ("대기 지점", "도크로 이동", "인계 도크", "포장 구역으로 이동", "포장 구역")
EDU_REGISTERS = REGISTERS + (
    "transport_state", "transport_product_number", "transport_request",
    "transport_requests", "transport_completed", "location", "docked", "loaded",
    "departure_permitted", "B001_result", "B002_result", "B003_result",
)


class EduController(CellController):
    """Keep shipment numbers independent of inspection counts, using the same Modbus device."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._transport_state = "IDLE"
        self._request = 0
        self._shipment_product = None
        self._requested = {}
        self._completed = set()
        self._equipment = dict(location="STANDBY", docked=False, loaded=False, departure_permitted=False)

    def equipment(self, *, location=None, docked=None, loaded=None, departure_permitted=None):
        """Publish discrete feedback from the simulated vehicle and hand-off area."""
        if location is not None and location not in LOCATIONS:
            raise ValueError(f"Unrecognized LD-250 location: {location}")
        changes = dict(location=location, docked=docked, loaded=loaded, departure_permitted=departure_permitted)
        with self._lock:
            for key, value in changes.items():
                if value is not None:
                    self._equipment[key] = value

    def update_transport(self, state, product="B001", request=1):
        """Advance one verified milestone; repeated notifications never double-count an order."""
        if state not in TRANSPORT[1:] or not 1 <= request <= 65535:
            raise ValueError("Invalid transport milestone or request ID")
        with self._lock:
            if state == "REQUESTED":
                if request in self._requested:
                    if self._requested[request] != product:
                        raise ValueError("A transport ID was reused for a different product")
                    return False
                if self._transport_state not in ("IDLE", "DELIVERED"):
                    raise ValueError("The vehicle is still serving the previous transport request")
                if self.finished.get(product) != "OK" or product in self._requested.values():
                    raise ValueError("A shipment requires a newly deposited, accepted product")
                self._requested[request] = product
                self._shipment_product, self._request = product, request
            else:
                if (self._shipment_product, self._request) != (product, request):
                    raise ValueError("Transport product or request does not match the current order")
                if state == self._transport_state:
                    return False
                if TRANSPORT.index(state) != TRANSPORT.index(self._transport_state) + 1:
                    raise ValueError(f"Invalid transport transition {self._transport_state} -> {state}")
                e = self._equipment
                if state in ("DOCKED", "LOADING") and not (e["location"] == "DOCK" and e["docked"] and not e["loaded"]):
                    raise ValueError("Loading requires a docked LD-250 with an empty deck")
                if state == "LOADED" and not (e["docked"] and e["loaded"]):
                    raise ValueError("Tray seating was not confirmed at the dock")
                if state == "IN_TRANSIT" and not (e["loaded"] and e["departure_permitted"]):
                    raise ValueError("Departure requires a seated tray and release from the hand-off area")
                if state == "DELIVERED":
                    if not (e["location"] == "PACK" and e["loaded"]):
                        raise ValueError("Transport completion requires the tray at the packing stop")
                    self._completed.add(request)
            self._transport_state = state
            self._event("transport", transport_state=state, transport_request=request,
                        transport_product=product, **self._equipment)
            return True

    def snapshot(self):
        with self._lock:
            return {
                **super().snapshot(), "transport_state": self._transport_state,
                "transport_product": self._shipment_product, "transport_request": self._request,
                "transport_requests": len(self._requested), "transport_completed": len(self._completed),
                **self._equipment,
            }

    def registers(self):
        with self._lock:
            base = super().registers()
            e = self._equipment
            return base + [
                TRANSPORT.index(self._transport_state),
                int(self._shipment_product[1:]) if self._shipment_product else 0,
                self._request, len(self._requested), len(self._completed),
                LOCATIONS.index(e["location"]), int(e["docked"]), int(e["loaded"]),
                int(e["departure_permitted"]),
                *(VERDICTS[self.finished.get(code, "PENDING")] for code in PRODUCTS),
            ]


def read_status(port):
    size = len(EDU_REGISTERS)
    reply = modbus_request(port, struct.pack(">BHH", 3, 0, size))
    if len(reply) != 2 + size * 2 or reply[1] != size * 2:
        raise ValueError("교육용 셀 레지스터 응답 크기 오류")
    return dict(zip(EDU_REGISTERS, struct.unpack(">" + "H" * size, reply[2:])))


class Panel:
    def __init__(self, window, port):
        self.window, self.port = window, port
        self.sample = {}
        self.retry_key = None
        window.title("베어링 검사와 양품 이송")
        frame = ttk.Frame(window, padding=(20, 17))
        frame.pack(fill="both", expand=True)
        for col in range(4):
            frame.columnconfigure(col, weight=1)
        self.connection = tk.StringVar(value="제어기 연결 대기")
        ttk.Label(frame, text="베어링 검사와 양품 이송", font=("Malgun Gothic", 16, "bold")).grid(
            row=0, column=0, columnspan=4, sticky="w")
        ttk.Label(frame, textvariable=self.connection).grid(row=1, column=0, columnspan=4, sticky="w", pady=(2, 13))
        self.counts = {}
        for col, (key, name) in enumerate((("arrived", "투입"), ("ok", "양품"), ("ng", "불량"), ("hold", "검사 보류"))):
            ttk.Label(frame, text=name).grid(row=2, column=col)
            self.counts[key] = tk.StringVar(value="—")
            ttk.Label(frame, textvariable=self.counts[key], font=("Malgun Gothic", 17, "bold")).grid(row=3, column=col)
        self.rows = {}
        for n, key in enumerate(PRODUCTS):
            self.rows[key] = tk.StringVar(value="미투입")
            ttk.Label(frame, text=key, font=("Malgun Gothic", 10, "bold")).grid(row=4+n, column=0, sticky="w")
            ttk.Label(frame, textvariable=self.rows[key]).grid(row=4+n, column=1, columnspan=3, sticky="w", pady=2)
        ttk.Separator(frame).grid(row=7, column=0, columnspan=4, sticky="ew", pady=11)
        fields = (("mission", "운송 요청"), ("status", "운송 상태"), ("vehicle", "이동로봇 위치"),
                  ("signals", "인계 신호"), ("log", "운송 집계"))
        self.details = {}
        for n, (key, name) in enumerate(fields):
            ttk.Label(frame, text=name).grid(row=8+n, column=0, sticky="w", pady=2)
            self.details[key] = tk.StringVar(value="—")
            ttk.Label(frame, textvariable=self.details[key]).grid(row=8+n, column=1, columnspan=3, sticky="w")
        self.retry = ttk.Button(frame, text="보류 제품 재검", command=self.submit_retry, state="disabled")
        self.retry.grid(row=13, column=0, columnspan=4, sticky="ew", pady=(12, 0))
        window.minsize(495, 455)
        window.after(0, self.poll)

    def refresh(self, s):
        self.sample = s
        self.connection.set(f"관제 연결 중   127.0.0.1:{self.port}")
        for key, var in self.counts.items():
            var.set(str(s[key]))
        for i, code in enumerate(PRODUCTS, 1):
            verdict = s[code + "_result"]
            if verdict:
                self.rows[code].set(RESULT_NAMES[verdict])
            elif s["product_number"] == i:
                self.rows[code].set(STATE_NAMES[s["state"]])
            else:
                self.rows[code].set("미투입")
        self.details["mission"].set(f"#{s['transport_request']}  ·  B{s['transport_product_number']:03d}"
                                    if s["transport_request"] else "대기")
        self.details["status"].set(TRANSPORT_LABELS[s["transport_state"]])
        self.details["vehicle"].set(LOCATION_LABELS[s["location"]])
        self.details["signals"].set("   ·   ".join((
            "도킹" if s["docked"] else "도크 밖",
            "상판 적재" if s["loaded"] else "상판 비움",
            "출발 허가" if s["departure_permitted"] else "출발 대기",
        )))
        self.details["log"].set(f"요청 {s['transport_requests']}건   ·   완료 {s['transport_completed']}건")
        key = s["product_number"], s["request_number"]
        if s["state"] != STATES["HOLD"]:
            self.retry_key = None
        self.retry.state(["!disabled"] if s["hold"] and key != self.retry_key else ["disabled"])

    def submit_retry(self):
        try:
            request_retry(self.port)
        except (OSError, ValueError) as e:
            self.connection.set(f"재검 전송 실패 · {e}")
        else:
            self.retry_key = self.sample["product_number"], self.sample["request_number"]
            self.retry.state(["disabled"])

    def poll(self):
        try:
            self.refresh(read_status(self.port))
        except (OSError, ValueError, IndexError):
            self.connection.set("연결 종료 · 최종 수량 표시" if self.sample else "제어기 연결 대기")
            self.retry.state(["disabled"])
        self.window.after(180, self.poll)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="베어링 검사와 양품 이송 관제 화면")
    parser.add_argument("--port", type=int, default=PORT)
    window = tk.Tk()
    Panel(window, parser.parse_args().port)
    window.mainloop()
