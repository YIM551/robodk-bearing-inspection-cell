"""Run the three-product commissioning sequence over both local network endpoints."""

import json
import socket
import struct
import time

import numpy as np

from control import CellController, REGISTERS
from cell_io import read_exact
from vision import demo_frame, inspect_seal


def modbus_request(port, pdu):
    with socket.create_connection(("127.0.0.1", port), timeout=2) as client:
        client.sendall(struct.pack(">HHHB", 1, 0, len(pdu)+1, 1) + pdu)
        with client.makefile("rb") as stream:
            tx, proto, length, unit = struct.unpack(">HHHB", read_exact(stream, 7))
            assert (tx, proto, unit) == (1, 0, 1)
            return read_exact(stream, length-1)


def monitor(port):
    reply = modbus_request(port, struct.pack(">BHH", 3, 0, len(REGISTERS)))
    assert reply[:2] == bytes((3, 2*len(REGISTERS)))
    return dict(zip(REGISTERS, struct.unpack(">"+"H"*len(REGISTERS), reply[2:])))


def main():
    assert inspect_seal(demo_frame(True))["seal"] == "PRESENT"
    assert inspect_seal(demo_frame(False))["seal"] == "MISSING"
    assert inspect_seal(np.zeros((320, 320, 3), np.uint8))["seal"] == "UNKNOWN"
    with CellController() as cell:
        hold_seen = []
        movements = []

        def approve(product):
            assert product == "B003"
            snapshot = monitor(cell.modbus_port)
            assert (snapshot["arrived"], snapshot["ok"], snapshot["ng"], snapshot["hold"]) == (3, 1, 1, 1)
            hold_seen.append(snapshot)
            retry_pdu = struct.pack(">BHH", 5, 0, 0xff00)
            assert modbus_request(cell.modbus_port, retry_pdu) == retry_pdu

        times = {}
        for product, expected in (("B001","OK"), ("B002","SEAL_NG"), ("B003","VIB_NG")):
            started = time.monotonic()
            cell.arrive(product)
            decision = cell.inspect(product, lambda stage: movements.append((product, stage)), approve)
            assert decision == expected
            assert cell.placed(product, decision)
            assert not cell.placed(product, decision)
            times[product] = round(time.monotonic()-started, 3)
        assert len(hold_seen) == 1
        assert [p for p,s in movements if s=="test_engage"] == ["B001","B003","B003"]
        final = monitor(cell.modbus_port)
        assert (final["arrived"], final["ok"], final["ng"], final["hold"],
                final["stale_replies"]) == (3,1,2,0,1)
        first = next(e for e in cell.events if e["product"]=="B003" and e["event"]=="request" and e["test"]=="vibration")
        held = next(e for e in cell.events if e["event"]=="hold")
        assert held["time_s"]-first["time_s"] >= cell.timeout-0.01
        print(json.dumps({"test": "PASS", "input": "synthetic overhead frames", "hold": hold_seen[0],
                          "final": final, "times_s": times, "endpoints": {"inspector":cell.inspection_port,
                          "modbus":cell.modbus_port}}, indent=2))


if __name__ == "__main__":
    main()
