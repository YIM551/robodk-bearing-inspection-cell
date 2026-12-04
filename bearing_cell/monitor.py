"""Operator panel for the bearing cell's loopback Modbus TCP server."""

import argparse
import socket
import struct
import tkinter as tk
from tkinter import ttk

from cell_io import read_exact
from control import REGISTERS, STATES, VERDICTS


STATE_LABELS = dict(zip(("IDLE", "ARRIVED", "VISION", "SPIN", "HOLD", "RELEASE"),
                        ("대기", "제품 도착", "씰 검사", "회전 검사", "검사 보류", "반출")))
RESULT_LABELS = {"PENDING": "판정 대기", "OK": "양품", "SEAL_NG": "씰 누락", "VIB_NG": "진동 초과"}
STATE_NAMES = {value: STATE_LABELS[name] for name, value in STATES.items()}
RESULT_NAMES = {value: RESULT_LABELS[name] for name, value in VERDICTS.items()}


def modbus_request(port, pdu):
    header = struct.pack(">HHHB", 1, 0, len(pdu) + 1, 1)
    with socket.create_connection(("127.0.0.1", port), timeout=0.3) as channel:
        channel.sendall(header + pdu)
        with channel.makefile("rb") as stream:
            header = read_exact(stream, 7)
            if not header:
                raise ConnectionError("응답 없음")
            transaction, protocol, length, unit = struct.unpack(">HHHB", header)
            if (transaction, protocol, unit) != (1, 0, 1) or not 2 <= length <= 254:
                raise ValueError("Modbus 응답 헤더 오류")
            reply = read_exact(stream, length - 1)
    if not reply or reply[0] != pdu[0]:
        raise ValueError("요청이 거부되었습니다.")
    return reply


def read_status(port):
    count = len(REGISTERS)
    reply = modbus_request(port, struct.pack(">BHH", 3, 0, count))
    if len(reply) != 2 + count * 2 or reply[1] != count * 2:
        raise ValueError("레지스터 응답 크기 오류")
    return dict(zip(REGISTERS, struct.unpack(">" + "H" * count, reply[2:])))


def request_retry(port):
    request = struct.pack(">BHH", 5, 0, 0xFF00)
    if modbus_request(port, request) != request:
        raise ValueError("재검 명령 응답 오류")


class OperatorPanel:
    def __init__(self, root, port):
        self.root = root
        self.port = port
        self.seen = False
        self.last = {}
        self.retry_key = None
        root.title("베어링 최종 검사 · 운전 관제")
        root.minsize(475, 345)
        frame = ttk.Frame(root, padding=18)
        frame.pack(fill="both", expand=True)
        for i in range(4):
            frame.columnconfigure(i, weight=1)
        self.connection = tk.StringVar(value="연결 대기")
        ttk.Label(frame, text="베어링 최종 검사", font=("Malgun Gothic", 17, "bold")).grid(
            row=0, column=0, columnspan=4, sticky="w")
        ttk.Label(frame, textvariable=self.connection).grid(
            row=1, column=0, columnspan=4, sticky="w", pady=(3, 14))
        self.counts = {}
        for i, (key, text) in enumerate((("arrived", "투입"), ("ok", "양품"),
                                         ("ng", "불량"), ("hold", "보류"))):
            ttk.Label(frame, text=text).grid(row=2, column=i)
            self.counts[key] = tk.StringVar(value="—")
            ttk.Label(frame, textvariable=self.counts[key], font=("Malgun Gothic", 18, "bold")).grid(
                row=3, column=i, pady=(0, 8))
        ttk.Separator(frame).grid(row=4, column=0, columnspan=4, sticky="ew", pady=6)
        self.details = {}
        labels = (("state", "공정 상태"), ("product", "제품 번호"), ("result", "검사 판정"),
                  ("requests", "요청 / 지연 응답 무시"), ("breakdown", "불량 사유별 수량"))
        for row, (key, text) in enumerate(labels, 5):
            ttk.Label(frame, text=text).grid(row=row, column=0, columnspan=2, sticky="w", pady=2)
            self.details[key] = tk.StringVar(value="—")
            ttk.Label(frame, textvariable=self.details[key], font=("Malgun Gothic", 10, "bold")).grid(
                row=row, column=2, columnspan=2, sticky="w", pady=2)
        self.retry = ttk.Button(frame, text="현재 제품 재검", command=self.request, state="disabled")
        self.retry.grid(row=10, column=0, columnspan=4, sticky="ew", pady=(14, 0))
        root.after(0, self.poll)

    def request(self):
        try:
            request_retry(self.port)
        except (OSError, ValueError) as error:
            self.connection.set(f"재검 전달 실패 · {error}")
        else:
            self.retry_key = self.last.get("product_number"), self.last.get("request_number")
            self.retry.state(["disabled"])
            self.connection.set("재검 요청을 보냈습니다.")

    def poll(self):
        try:
            sample = read_status(self.port)
        except (OSError, ValueError):
            status = "연결 종료 · 마지막 수량 표시" if self.seen else "제어기 연결 대기"
            self.connection.set(f"{status}    127.0.0.1:{self.port}")
            self.retry.state(["disabled"])
        else:
            self.last = sample
            self.seen = True
            self.connection.set(f"Modbus TCP 연결    127.0.0.1:{self.port}")
            for key, variable in self.counts.items():
                variable.set(str(sample[key]))
            self.details["state"].set(STATE_NAMES.get(sample["state"], "알 수 없음"))
            self.details["product"].set(f"B{sample['product_number']:03d}" if sample["product_number"] else "—")
            self.details["result"].set(RESULT_NAMES.get(sample["result"], "알 수 없음"))
            self.details["requests"].set(f"{sample['request_number']} / {sample['stale_replies']}건")
            self.details["breakdown"].set(f"씰 누락 {sample['seal_ng']}   ·   진동 초과 {sample['vib_ng']}")
            if sample["state"] != STATES["HOLD"]:
                self.retry_key = None
            can_retry = sample["hold"] and self.retry_key != (sample["product_number"], sample["request_number"])
            self.retry.state(["!disabled"] if can_retry else ["disabled"])
        self.root.after(180, self.poll)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="베어링 검사 관제 화면")
    parser.add_argument("--port", type=int, default=15020)
    window = tk.Tk()
    OperatorPanel(window, parser.parse_args().port)
    window.mainloop()
