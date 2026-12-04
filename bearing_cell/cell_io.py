"""Loopback inspection socket and Modbus TCP endpoint used by the bearing cell."""

import base64
import json
import socketserver
import struct
import threading

from vision import inspect_seal


def pack_message(message):
    return json.dumps(message, separators=(",", ":")).encode("utf8") + b"\n"


class LocalServer(socketserver.ThreadingTCPServer):
    daemon_threads = True
    allow_reuse_address = False

    def __init__(self, port, handler, owner):
        super().__init__(("127.0.0.1", port), handler)
        self.owner = owner
        self.thread = threading.Thread(target=self.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True)
        self.thread.start()

    def close(self):
        self.shutdown()
        self.server_close()
        self.thread.join()


class Inspector(socketserver.StreamRequestHandler):
    """The test fixture intentionally withholds B003's first vibration response."""

    def handle(self):
        withheld = {}
        while True:
            line = self.rfile.readline(6_000_000)
            if not line or not line.endswith(b"\n"):
                return
            try:
                req = json.loads(line)
                item, test, number = req["product"], req["test"], req["request"]
                reply = {"product": item, "test": test, "request": number}
                if test == "seal":
                    payload = base64.b64decode(req["image"], validate=True)
                    reply.update(inspect_seal(payload))
                elif test == "vibration":
                    if self.server.owner.inject_timeout and item == "B003" and item not in withheld:
                        withheld[item] = dict(reply, index=0.42)
                        continue
                    if item in withheld and withheld[item] is not None:
                        self.wfile.write(pack_message(withheld[item]))
                        withheld[item] = None
                    reply["index"] = self.server.owner.vibration_inputs[item]
                else:
                    return
                self.wfile.write(pack_message(reply))
            except (KeyError, ValueError, ConnectionError):
                return


def read_exact(stream, size):
    data = bytearray()
    while len(data) < size:
        part = stream.read(size - len(data))
        if not part:
            return None
        data.extend(part)
    return bytes(data)


class Modbus(socketserver.StreamRequestHandler):
    """Unit 1. FC03 reads the holding registers. FC05 writes retry coil 0."""

    def handle(self):
        while True:
            header = read_exact(self.rfile, 7)
            if header is None:
                return
            transaction, protocol, length, unit = struct.unpack(">HHHB", header)
            if protocol or not 2 <= length <= 254:
                return
            pdu = read_exact(self.rfile, length - 1)
            if pdu is None:
                return
            function = pdu[0]
            reply = bytes((function | 0x80, 1))
            if unit != 1:
                reply = bytes((function | 0x80, 11))
            elif function in (3, 5):
                if len(pdu) != 5:
                    reply = bytes((function | 0x80, 3))
                else:
                    offset, value = struct.unpack(">HH", pdu[1:])
                    if function == 3:
                        registers = self.server.owner.registers()
                        if not 1 <= value <= 125:
                            reply = bytes((0x83, 3))
                        elif offset + value > len(registers):
                            reply = bytes((0x83, 2))
                        else:
                            data = struct.pack(">"+"H"*value, *registers[offset:offset+value])
                            reply = bytes((3, len(data))) + data
                    elif offset != 0:
                        reply = bytes((0x85, 2))
                    elif value not in (0, 0xff00):
                        reply = bytes((0x85, 3))
                    else:
                        if value:
                            self.server.owner.retry()
                        reply = pdu
            self.wfile.write(struct.pack(">HHHB", transaction, 0, len(reply)+1, unit) + reply)
