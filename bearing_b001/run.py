"""Simulate a single shipment or a three-bearing inspection lot in RoboDK."""
import argparse
from contextlib import contextmanager
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import struct
import sys
import tempfile
import time

from robodk import robolink as rl
from robodk.robomath import cross, eye, normalize3, pose_angle

HERE = Path(__file__).resolve().parent
for directory in (HERE.parent, HERE.parent / "bearing_cell", HERE.parent / "bearing_cell_edu"):
    sys.path.append(str(directory))

from bearing_cell.control import CellController, REGISTERS
from bearing_cell.monitor import modbus_request, request_retry
from bearing_cell_edu.preview import write_preview
from bearing_b001 import inspection
from bearing_b001.layout import Layout, build_layout
from bearing_b001.lot_preview import write_lot_card
from bearing_b001.motion import Arm, SEAT_SURFACES
from bearing_b001.session import SOURCE, STATION, STAMP, LOT_STATION, LOT_STAMP, connect, get_station


def require(condition, detail):
    if not condition:
        raise RuntimeError(detail)


def xyz(item):
    return [round(v, 3) for v in item.PoseAbs().Pos()]


def seated(part, datum):
    delta = datum.PoseAbs().inv() * part.PoseAbs()
    pos = math.dist(delta.Pos(), [0, 0, 0])
    angle = math.degrees(pose_angle(delta))
    require(part.Parent() == datum and pos < .6 and angle < .6,
            f"{part.Name()} seating error at {datum.Name()}: {pos:.3f} mm, {angle:.3f} degrees")
    return {"position_error_mm": round(pos, 4), "rotation_error_deg": round(angle, 4)}


def original_pallet(part, layout):
    pallet = layout.frames["pallet"].Parent()
    require(pallet.Name() == "Pallet" and pallet.Type() == rl.ITEM_TYPE_OBJECT,
            "Shipping seat is not attached to the supplied pallet")
    return {**seated(part, layout.frames["pallet"]), "pallet": pallet.Name(),
            "world_xyz_mm": xyz(part), "pallet_local_xyz_mm":
                [round(v, 3) for v in (pallet.PoseAbs().inv() * part.PoseAbs()).Pos()]}


class Shipment(CellController):
    """Expose the B001 shipping count via the first register after the existing counters."""
    def __init__(self, port, lot=False):
        super().__init__(modbus_port=port, inject_timeout=lot,
                         vibration_inputs=inspection.VIBRATION_INPUTS)
        self.shipped = 0

    def registers(self):
        with self._lock:
            return super().registers() + [self.shipped]

    def read_counters(self):
        names = (*REGISTERS, "shipped")
        reply = modbus_request(self.modbus_port, struct.pack(">BHH", 3, 0, len(names)))
        require(len(reply) == 2 + len(names)*2 and reply[1] == len(names)*2, "Invalid Modbus reply")
        return dict(zip(names, struct.unpack(">" + "H"*len(names), reply[2:])))

    def operator_retry(self):
        """Show the existing Modbus panel while the tray stays on the test fixture."""
        import tkinter as tk
        from bearing_cell.monitor import OperatorPanel

        window = tk.Tk()
        OperatorPanel(window, self.modbus_port)

        def close_after_approval():
            if self._retry.is_set():
                window.destroy()
            else:
                window.after(100, close_after_approval)

        window.after(100, close_after_approval)
        window.mainloop()
        require(self._retry.is_set(), "Operator closed the panel before approving the retest")

    def confirm_unloaded(self, part, layout):
        final = original_pallet(part, layout)
        with self._lock:
            require(self.shipped == 0 and self.finished.get(part.Name()) == "OK",
                    "Pallet receipt requires one new accepted product")
            self.shipped = 1
        return final


class Record:
    def __init__(self, r, part, work):
        self.r, self.part, self.work = r, part, work
        self.start = time.monotonic()
        self.events = []
        self.scenes = []

    def event(self, stage):
        entry = {"stage": stage, "elapsed_s": round(time.monotonic() - self.start, 3),
                 "product": self.part.Name(), "parent": self.part.Parent().Name(),
                 "world_xyz_mm": xyz(self.part)}
        self.events.append(entry)
        print(f"{stage} | {entry['parent']} | {entry['world_xyz_mm']}", flush=True)

    def shot(self, caption, center, offset, filename=None):
        r = self.r
        z = normalize3(offset)
        x = normalize3(cross([0, 0, 1], z))
        camera = eye(4)
        camera.setVX(x)
        camera.setVY(cross(z, x))
        camera.setVZ(z)
        camera.setPos([a+b for a, b in zip(center, offset)])
        r.setViewPose(camera.inv())
        r.Render(True)
        r.Update()
        path = self.work / (filename or f"scene_{len(self.scenes)}.png")
        require(r.Command("Snapshot", str(path)) == "OK" and path.is_file(), "Scene capture failed")
        self.scenes.append((caption, path))

    def camera(self, product, caption, image):
        self.scenes.append((caption, image))


def setup(r):
    r.Render(True)
    st, new = get_station(r)
    if new:
        layout = build_layout(r, st)
        frames = layout.frames
        inspection.create_product(r, st, frames["feed"])
        inspection.create_optics(r, frames["inspection"])
        inspection.create_rotary(r, frames["gauge"])
        inspection.create_stand(r, frames["handoff"], "B001 handoff table")
        macro = r.AddFile(str(HERE / "Start_B001.py"), st)
        require(macro.Valid(), "Start_B001 macro not imported")
        st.setName(STATION.stem)
        r.setParam("B001_SCHEMA", STAMP)
        for item in st.Childs():
            item.setParam("Tree", "collapse")
        r.Save(str(STATION), st)
        require(STATION.is_file(), "Could not persist the new station")
        # Save As leaves PATH_OPENSTATION at the construction file until it is reopened.
        r.CloseStation()
        st = r.AddFile(str(STATION))
        r.setActiveStation(st)
    layout = Layout(r)
    frames = layout.frames
    part = r.Item("B001", rl.ITEM_TYPE_OBJECT)
    require(part.Valid() and part.Name() == "B001", "B001 carrier missing")
    optics = inspection.find_optics(r, frames["inspection"])
    rotary = inspection.find_rotary(r, frames["gauge"])
    return st, layout, part, optics, rotary


def setup_lot(r):
    """Extend a saved B001 cell into its own runnable three-product station."""
    from bearing_b001.rejects import ensure_rejects

    if not STATION.exists():
        setup(r)
    r.Render(True)
    st, new = get_station(r, target=LOT_STATION, source=STATION, schema="LOT_SCHEMA", stamp=LOT_STAMP)
    if new:
        try:
            require(r.getParam("B001_SCHEMA") == STAMP, "The lot requires the saved B001 cell")
            st.setName(LOT_STATION.stem)
            layout = Layout(r)
            ensure_rejects(r, st)
            products = [r.Item("B001", rl.ITEM_TYPE_OBJECT)]
            for code in ("B002", "B003"):
                products.append(inspection.create_product(r, st, layout.frames["feed"], code))
            layout.prepare_lot(products)
            # Neither the source station nor its embedded B001 launcher is modified.
            for child in st.Childs():
                if child.Name() == "Start_B001" and child.Type() == rl.ITEM_TYPE_PROGRAM_PYTHON:
                    child.Delete()
            require(r.AddFile(str(HERE / "Start_Lot.py"), st).Valid(), "Start_Lot could not be imported")
            r.setParam("LOT_SCHEMA", LOT_STAMP)
            r.Save(str(LOT_STATION), st)
        finally:
            r.CloseStation()
        st = r.AddFile(str(LOT_STATION))
        require(st.Valid() and r.getParam("LOT_SCHEMA") == LOT_STAMP, "Lot station did not reopen")
    layout = Layout(r)
    rejects = ensure_rejects(r, st)
    products = [r.Item(code, rl.ITEM_TYPE_OBJECT) for code in ("B001", "B002", "B003")]
    require([p.Name() for p in products] == ["B001", "B002", "B003"], "Incomplete lot")
    return (st, layout, products, inspection.find_optics(r, layout.frames["inspection"]),
            inspection.find_rotary(r, layout.frames["gauge"]), rejects)


class ProductionRun:
    def __init__(self, r, controller, work, lot, manual_retry, *, lot_setup=setup_lot, station_path=None):
        self.r, self.controller, self.work = r, controller, work
        self.lot, self.manual_retry = lot, manual_retry
        self.station_path = station_path or (LOT_STATION if lot else STATION)
        if lot:
            self.station, self.layout, self.products, self.optics, self.rotary, self.rejects = lot_setup(r)
            self.layout.prepare_lot(self.products)
        else:
            self.station, self.layout, part, self.optics, self.rotary = setup(r)
            self.products, self.rejects = [part], {}
            self.layout.reset(part)
            seated(part, self.layout.frames["feed"])
        self.frames = self.layout.frames
        self.rb1, self.rb2, self.rb3 = self.arms = [Arm(r, name) for name in ("RB1", "RB2", "RB3")]
        for arm in self.arms:
            arm.home()
        self.rec = Record(r, self.products[0], work)
        self.rows, self.holds = {}, []

    def ship(self, part):
        layout, rec, ctrl, f = self.layout, self.rec, self.controller, self.frames
        layout.index_con2(part)
        rec.event("CON2 indexed accepted " + part.Name())
        require(self.rb3.parked(), "RB3 must be parked before docking")
        layout.drive_to_load()
        layout.require_stopped("load")
        self.rb3.transfer(part, f["con2_pick"], f["deck"])
        self.rb3.home()
        seated(part, f["deck"])
        rec.event("RB3 loaded AGV deck")
        rec.shot("출고 도킹 완료 · RB3가 양품을 AGV 상판에 실었습니다.", xyz(part), (1140, -1080, 790))
        require(self.rb3.parked(), "RB3 must be parked for AGV travel")
        transit_recorded = False

        def record_transport():
            nonlocal transit_recorded
            if not transit_recorded and xyz(part)[0] > 2000:
                rec.event("B001 traveling on AGV deck")
                rec.shot("팔레트로 이동 중 · B001은 AGV 상판에 고정되어 있습니다.", xyz(part), (1150, 1250, 970))
                transit_recorded = True

        layout.drive_to_pack(part, on_step=record_transport)
        layout.require_stopped("pack")
        seated(part, f["deck"])
        rec.event("AGV stopped at pallet")
        require(ctrl.shipped == 0, "Shipment was counted before pallet placement")
        self.rb3.transfer(part, f["deck"], f["pallet"])
        self.rb3.home()
        return self.finish_shipment(part)

    def finish_shipment(self, part):
        ctrl, rec, layout = self.controller, self.rec, self.layout
        final = ctrl.confirm_unloaded(part, layout)
        rec.event("RB3 released on original pallet")
        rec.shot("출하 완료 · B001은 AGV에서 내려 원본 출하 팔레트 위에 놓였습니다.", xyz(part),
                 (790, 1160, 910), "B001_pallet.png")
        return final

    def held(self, part, code):
        ctrl, rec = self.controller, self.rec
        latest = ctrl.events[-1]
        require(latest["event"] == "hold" and latest["reason"] == "vibration response timeout"
                and code == part.Name() == "B003", f"Unexpected inspection hold: {latest}")
        require(self.rb2.parked(), "Gauge must be clear during HOLD")
        seat = seated(part, self.frames["gauge"])
        registers = ctrl.read_counters()
        require(registers["hold"] == 1 and registers["product_number"] == 3,
                "B003 hold did not reach the Modbus monitor")
        pending = next(e for e in reversed(ctrl.events) if e["event"] == "request")
        elapsed = latest["time_s"] - pending["time_s"]
        require(elapsed >= ctrl.timeout - .03, "Inspection held before the timeout")
        self.holds.append({"product": code, "reason": latest["reason"], "wait_s": round(elapsed, 3),
                           "parent": part.Parent().Name(), "request": pending["request"],
                           "seat": seat, "modbus_registers": registers})
        rec.event("vibration timeout: B003 held on gauge")
        rec.shot("B003 응답 지연 · 회전 지그에서 보류하고 재검 승인을 기다립니다.", xyz(part),
                 (850, -800, 650), "B003_hold.png")
        if self.manual_retry:
            ctrl.operator_retry()
        else:
            request_retry(ctrl.modbus_port)

    def process(self, part):
        ctrl, rec, f = self.controller, self.rec, self.frames
        code = part.Name()
        rec.part = part
        rec.event("infeed")
        ctrl.arrive(code)
        if self.lot:
            self.layout.index_next(part)
        else:
            self.layout.index_con1(part)
        rec.event("CON1 indexed")
        self.rb1.transfer(part, f["con1_pick"], f["inspection"])
        self.rb1.home()
        rec.event("RB1 placed at vision nest")
        rec.shot(f"RB1이 {code}을 외관 검사대에 놓고 카메라 시야를 비웁니다.", xyz(part), (900, -730, 730))
        optical = inspection.inspect_seal(self.r, self.optics, part, self.work)
        require(optical["seal"] in ("PRESENT", "MISSING"), f"Ambiguous camera result: {optical}")
        label = "파란색 씰 확인" if optical["passed"] else "씰 누락 확인"
        rec.camera(code, f"{code} 실제 검사 영상 · {label}", self.work / optical["image"])
        attempts = []

        def mechanical_test(event):
            if event != "test_engage":
                return
            if not attempts:
                self.rb1.transfer(part, f["inspection"], f["handoff"])
                self.rb1.home()
                rec.event("RB1 released at handoff")
                if not self.lot:
                    rec.shot("RB1이 트레이를 공용 인계대에 놓고 RB2에 넘깁니다.", xyz(part), (870, -510, 760))
                self.rb2.transfer(part, f["handoff"], f["gauge"])
                self.rb2.home()
                rec.event("RB2 placed at rotary gauge")
            else:
                seated(part, f["gauge"])
                rec.event("B003 retest on same gauge")
            attempts.append(inspection.inspect_rotation(self.r, self.rotary, part))

        decision = ctrl.inspect(code, image=(self.work / optical["image"]).read_bytes(),
                                on_motion=mechanical_test, on_hold=lambda active: self.held(part, active))
        replies = [e for e in ctrl.events if e["product"] == code and e["event"] == "result"]
        require(next(e["seal"] for e in replies if e["test"] == "seal") == optical["seal"],
                f"{code} camera and inspection socket disagree")
        vibration = None
        if attempts:
            vibration = attempts[-1]
            reply = next(e for e in replies if e["test"] == "vibration")
            require(reply["index"] == vibration["index"], "Stale or mismatched vibration result")
            rec.shot(f"{code} 회전 검사 · 모의 진동 지수 {vibration['index']:.2f}, 기준 1.00 이하",
                     xyz(part), (900, -830, 650))
        row = {"decision": decision, "optical": optical, "vibration": vibration,
               "rotation_attempts": len(attempts)}
        if decision == "OK":
            self.rb2.transfer(part, f["gauge"], f["con2_load"])
            self.rb2.home()
            seated(part, f["con2_load"])
            require(ctrl.placed(code, decision), "Duplicate accepted tray")
            row["destination"] = self.ship(part)
        else:
            require(decision in self.rejects, f"{code} needs an available reject station for {decision}")
            is_seal = decision == "SEAL_NG"
            arm, source = (self.rb1, f["inspection"]) if is_seal else (self.rb2, f["gauge"])
            target = self.rejects[decision]
            arm.transfer(part, source, target)
            arm.home()
            location = seated(part, target)
            require(ctrl.placed(code, decision), f"{code} reject counted twice")
            row["destination"] = {**location, "parent": target.Name(), "world_xyz_mm": xyz(part)}
            rec.event("optical reject placed" if is_seal else "vibration reject placed")
            text = "씰 누락 · RB1이 외관 불량대로 분리했습니다." if is_seal else "재검 진동 초과 · RB2가 진동 불량대로 분리했습니다."
            rec.shot(f"{code} {text}", xyz(part), (780, -760, 670), f"{code}_reject.png")
        row["modbus_after_placement"] = ctrl.read_counters()
        self.rows[code] = row

    def allowed_final_contacts(self):
        return {frozenset(("B001", "Pallet"))}

    def save_station(self):
        self.r.Save(str(self.station_path), self.station)
        require(self.station_path.stat().st_size > 1000000, "Station save failed")

    def execute(self):
        ctrl, rec = self.controller, self.rec
        caption = "B001 · B002 · B003을 한 배치로 투입합니다." if self.lot else "B001 한 개를 CON1에 투입합니다."
        rec.shot(caption, (-1400, -200, 240), (2000, -2500, 2200))
        for part in self.products:
            self.process(part)
        expected = {"B001":"OK", "B002":"SEAL_NG", "B003":"VIB_NG"} if self.lot else {"B001":"OK"}
        require(ctrl.finished == expected, f"Unexpected product decisions: {ctrl.finished}")
        counters = ctrl.read_counters()
        counts = {"arrived":len(expected), "ok":1, "ng":len(expected)-1, "hold":0, "shipped":1,
                  "seal_ng":int(self.lot), "vib_ng":int(self.lot), "stale_replies":int(self.lot)}
        require(all(counters[k] == v for k,v in counts.items()), f"Modbus counts mismatch: {counters}")
        require(self.rows["B001"]["destination"] == original_pallet(self.products[0], self.layout),
                "Previously shipped B001 moved")
        allowed = self.allowed_final_contacts()
        if self.lot:
            two, three = self.products[1:]
            for part in (two, three):
                frame = self.rejects[expected[part.Name()]]
                seated(part, frame)
                allowed.add(frozenset((part.Name(), SEAT_SURFACES[frame.Name()])))
            require(self.rejects["SEAL_NG"] != self.rejects["VIB_NG"] and
                    self.rows["B002"]["rotation_attempts"] == 0 and self.rows["B003"]["rotation_attempts"] == 2,
                    "Reject routing or test attempts mismatch")
            require(len(self.holds) == 1 and self.holds[0]["modbus_registers"]["ng"] == 1
                    and self.holds[0]["modbus_registers"]["shipped"] == 1, "Hold register mismatch")
            stale = [e for e in ctrl.events if e["event"] == "stale_ignored"]
            accepted = next(e for e in ctrl.events if e["event"] == "result" and
                            e["product"] == "B003" and e["test"] == "vibration")
            require(len(stale) == 1 and stale[0]["product"] == "B003" and
                    stale[0]["received_request"] == self.holds[0]["request"] and
                    stale[0]["expected_request"] == accepted["request"] and
                    stale[0]["received_index"] <= inspection.VIBRATION_THRESHOLD < accepted["index"],
                    "Previous B003 response was not discarded")
        self.r.Collisions()
        pairs = [[a.Name(), b.Name(), i, j] for a,b,i,j in self.r.CollisionPairs()]
        require(all(frozenset(pair[:2]) in allowed for pair in pairs), f"Unexpected final contacts: {pairs}")
        target = self.station_path
        if self.lot:
            card = write_lot_card(self.work, counters)
            rec.scenes.append(("연속 시운전 완료 · 투입 3개, 양품 출하 1개, 불량 분리 2개", card))
        self.save_station()
        write_preview(rec.scenes, self.work / ("lot_cycle.gif" if self.lot else "B001_cycle.gif"))
        report = {"status":"PASS", "RoboDK":self.r.Version(), "mode":"SIMULATE", "source":SOURCE.name,
                  "source_sha256":hashlib.sha256(SOURCE.read_bytes()).hexdigest(), "station":target.name,
                  "modbus_registers":counters, "events":rec.events, "inspection_socket":ctrl.events,
                  "arm_motion":{arm.name:arm.stats for arm in self.arms}, "transport_motion":self.layout.motion_trace,
                  "final_collision_pairs":pairs}
        if self.lot:
            report.update(products=self.rows, holds=self.holds,
                          retry_approval="operator Modbus coil 0" if self.manual_retry else "automatic Modbus coil 0")
        else:
            row = self.rows["B001"]
            report.update(product="B001", optical=row["optical"], vibration=row["vibration"],
                          decision=row["decision"], pallet=row["destination"])
        return report


@contextmanager
def single_run():
    import msvcrt
    key = hashlib.sha256(str(HERE).lower().encode()).hexdigest()[:16]
    with (Path(tempfile.gettempdir()) / ("bearing-b001-" + key + ".lock")).open("a+b") as lock:
        lock.seek(0)
        try:
            msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
        except OSError as exc:
            raise RuntimeError("Another B001 simulation is active") from exc
        try:
            yield
        finally:
            lock.seek(0)
            msvcrt.locking(lock.fileno(), msvcrt.LK_UNLCK, 1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=20741)
    parser.add_argument("--modbus-port", type=int, default=15031)
    parser.add_argument("--lot", action="store_true", help="run B001, B002 and B003 in sequence")
    parser.add_argument("--manual-retry", action="store_true", help="wait for the Modbus retry coil on B003")
    args = parser.parse_args()
    if args.manual_retry and not args.lot:
        parser.error("--manual-retry requires --lot")
    results = HERE / "results" / "lot" if args.lot else HERE / "results"
    results.mkdir(parents=True, exist_ok=True)
    with single_run(), tempfile.TemporaryDirectory(prefix="b001_cycle_") as tmp:
        r = connect(args.port)
        try:
            print("Connected to RoboDK", r.Version(), "in simulation mode", flush=True)
            r.setSimulationSpeed(6)
            with Shipment(args.modbus_port, args.lot) as controller:
                work = Path(tmp)
                report = ProductionRun(r, controller, work, args.lot, args.manual_retry).execute()
                result_file = work / ("lot_result.json" if args.lot else "B001_result.json")
                result_file.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
                evidence = sorted(f for f in work.iterdir() if f != result_file and not f.name.startswith("scene_"))
                for source in [*evidence, result_file]:
                    target = results / source.name
                    shutil.copyfile(source, target.with_suffix(target.suffix + ".new"))
                    os.replace(target.with_suffix(target.suffix + ".new"), target)
            print("PASS", json.dumps(report["modbus_registers"]), flush=True)
        finally:
            r.Disconnect()


if __name__ == "__main__":
    main()
