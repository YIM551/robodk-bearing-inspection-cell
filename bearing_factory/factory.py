"""Run the inspection, shared transfer, wrapping and dispatch simulation in RoboDK."""
import argparse
from functools import partial
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parent
sys.path.insert(0, str(PROJECT))

from robodk import robolink as rl
from bearing_b001 import inspection
from bearing_b001.layout import Layout
from bearing_b001.rejects import ensure_rejects
from bearing_b001.run import ProductionRun, Record, Shipment, require, seated, single_run, xyz
from bearing_b001.session import LOT_STATION, LOT_STAMP, connect, get_station
from bearing_cell.monitor import request_retry
from bearing_factory.campus import build_campus, overview
from bearing_factory.outbound import Outbound
from bearing_factory.panel import HeadlessControl, run_panel, tile_simulator

STATION = HERE / "Bearing_Factory.rdk"
STAMP = "bearing-factory-s1-s2-v1"
RESULTS = HERE / "results"
LOT = ("B001", "B002", "B003")
STAGES = {
    "infeed": "S1 투입",
    "CON1 indexed": "입고 컨베이어 도착",
    "RB1 placed at vision nest": "RB1 외관 검사",
    "RB1 released at handoff": "RB1 → RB2 인계",
    "RB2 placed at rotary gauge": "RB2 회전 검사",
    "CON2 indexed accepted B001": "양품 출고 컨베이어 도착",
    "RB3 loaded AGV deck": "AGV 상판 적재",
    "B001 traveling on AGV deck": "공용 물류 통로 이동",
    "AGV stopped at pallet": "S2 인계 도킹",
    "buffer": "S2 포장 대기 팔레트 인수",
    "to_wrapper": "포장기로 팔레트 이송",
    "wrapping": "회전 래핑",
    "to_dispatch": "최종 출하 도크로 이송",
    "dispatched": "출하 도크 정지 확인",
    "factory dispatch receipt": "출하 도크 인수 완료",
    "optical reject placed": "외관 불량대 분리 완료",
    "vibration timeout: B003 held on gauge": "진동 응답 지연 · 지그 보류",
    "B003 retest on same gauge": "동일 지그에서 진동 재검",
    "vibration reject placed": "진동 불량대 분리 완료",
}


class FactoryLayout(Layout):
    def __init__(self, r, control):
        super().__init__(r)
        self.control = control
        self.nominal_delay = self.delay

    def _tick(self, callback):
        self.control.checkpoint()
        self.delay = self.nominal_delay / self.control.speed
        super()._tick(callback)


class FactoryShipment(Shipment):
    def __init__(self, port, control):
        super().__init__(port, lot=True)
        self.control = control

    def operator_retry(self):
        self.control.wait_retry()
        request_retry(self.modbus_port)


def station_parts(r):
    products = [r.Item(code, rl.ITEM_TYPE_OBJECT) for code in LOT]
    require(all(part.Valid() and part.Name() == code for code, part in zip(LOT, products)), "Factory lot missing")
    return products


def factory_setup(r, control):
    r.Render(True)
    station, new = get_station(r, STATION, LOT_STATION, "FACTORY_SCHEMA", STAMP)
    if new:
        try:
            require(r.getParam("LOT_SCHEMA") == LOT_STAMP, "The saved three-product inspection cell is required")
            station.setName(STATION.stem)
            for child in station.Childs():
                if child.Type() == rl.ITEM_TYPE_PROGRAM_PYTHON and child.Name() == "Start_Lot":
                    child.Delete()
            build_campus(r, station)
            line = Outbound(r, station)
            line.reset()
            layout = FactoryLayout(r, control)
            layout.prepare_lot(station_parts(r))
            require(r.AddFile(str(HERE / "Start_Factory.py"), station).Valid(), "Factory launcher missing")
            r.setParam("FACTORY_SCHEMA", STAMP)
            overview(r)
            r.Save(str(STATION), station)
            require(STATION.is_file(), "Could not save factory station")
        finally:
            r.CloseStation()
        station = r.AddFile(str(STATION))
        require(station.Valid() and r.getParam("FACTORY_SCHEMA") == STAMP, "Factory station did not reopen")
    build_campus(r, station)
    layout = FactoryLayout(r, control)
    line = Outbound(r, station)
    line.reset()
    overview(r)
    components = (station, layout, station_parts(r), inspection.find_optics(r, layout.frames["inspection"]),
                  inspection.find_rotary(r, layout.frames["gauge"]), ensure_rejects(r, station))
    return components, line


class FactoryRecord(Record):
    def __init__(self, r, part, work, controller, control, publish):
        super().__init__(r, part, work)
        self.controller, self.control, self.publish = controller, control, publish

    def event(self, stage):
        super().event(stage)
        code = self.part.Name()
        title = STAGES[stage]
        counters = self.controller.read_counters()
        counters["dispatched"] = counters["shipped"]
        progress = round((counters["ng"] + counters["shipped"]) * 100 / len(LOT))
        self.publish(dict(stage=title, product=code, counters=counters, progress=progress,
                          history=f"{code} · {title}"))
        self.control.checkpoint(title)

    def shot(self, caption, center, offset, filename=None):
        try:
            super().shot(caption, center, offset, filename)
            self.publish({"scene_path": self.scenes[-1][1]})
        finally:
            overview(self.r)

    def camera(self, product, caption, image):
        super().camera(product, caption, image)
        self.publish(dict(product=product, camera_path=image, history=caption))

    def factory_view(self, filename, caption):
        overview(self.r)
        self.r.Render(True)
        self.r.Update()
        path = self.work / filename
        require(self.r.Command("Snapshot", str(path)) == "OK" and path.is_file(), "Factory overview capture failed")
        self.scenes.append((caption, path))
        self.publish(dict(scene_path=path))
        return path


class FactoryRun(ProductionRun):
    def __init__(self, r, controller, work, control, publish):
        self.control, self.publish = control, publish
        components, self.outbound = factory_setup(r, control)
        super().__init__(r, controller, work, True, True, lot_setup=lambda _:components, station_path=STATION)
        self.rec = FactoryRecord(r, self.products[0], work, controller, control, publish)
        for arm in self.arms:
            arm.on_step = partial(self.arm_tick, arm, arm.delay)
        self.pack_trace = None
        self.dispatch_counts = None

    def arm_tick(self, arm, delay):
        self.control.checkpoint()
        arm.delay = delay / self.control.speed

    def process(self, part):
        super().process(part)
        code = part.Name()
        row = self.rows[code]
        names = {"OK":"최종 출하 도크", "SEAL_NG":"외관 불량대", "VIB_NG":"진동 불량대"}
        self.publish(dict(product=code, result=row["decision"], destination=names[row["decision"]]))

    def finish_shipment(self, part):
        require(self.rb3.parked(), "RB3 must be clear before moving the pallet")
        seated(part, self.frames["pallet"])
        before = self.controller.read_counters()
        require(before["ok"] == 1 and before["shipped"] == 0, "S2 handoff cannot count as dispatch")
        last_stage = None
        wrap_samples = 0

        def on_motion(stage):
            nonlocal last_stage, wrap_samples
            if stage != last_stage:
                last_stage = stage
                self.rec.event(stage)
                if stage == "buffer":
                    self.rec.shot("RB3가 S2 포장 대기 팔레트에 B001을 인계했습니다.", xyz(part),
                                  (900, 1200, 900))
                elif stage == "to_dispatch":
                    self.rec.shot("래핑 완료 · 포장된 팔레트가 출하 도크로 출발합니다.", xyz(part),
                                  (2100, 2150, 1700), "factory_wrapped.png")
            else:
                self.control.checkpoint()
            if stage == "wrapping":
                wrap_samples += 1
                if wrap_samples == 8:
                    self.rec.shot("S2 회전 포장기에서 팔레트가 회전합니다.", xyz(part),
                                  (2100, 2150, 1700), "factory_wrapping.png")

        self.pack_trace = self.outbound.deliver(part, on_motion, lambda: self.control.speed)
        self.outbound.verify_dispatched(part)
        require(self.controller.shipped == 0, "Dispatch counter advanced before final dock feedback")
        final = self.controller.confirm_unloaded(part, self.layout)
        self.dispatch_counts = {"at_buffer": before["shipped"], "after_dock": self.controller.shipped}
        self.rec.event("factory dispatch receipt")
        self.rec.shot("B001 포장 완료 · 최종 출하 도크에서 1개를 인수했습니다.", xyz(part),
                      (940, 1190, 960), "B001_pallet.png")
        return final

    def allowed_final_contacts(self):
        return super().allowed_final_contacts() | set(self.outbound.intended_contacts)

    def save_station(self):
        self.outbound.verify_dispatched(self.products[0])
        self.rec.factory_view("factory_overview.png", "S1 검사 · 공용 물류 통로 · S2 포장 및 최종 출하")
        super().save_station()

    def execute(self):
        self.rec.factory_view("factory_start.png", "베어링 팩토리 · S1 입고부터 S2 최종 출하까지")
        report = super().execute()
        require(self.pack_trace is not None and self.dispatch_counts == {"at_buffer":0, "after_dock":1},
                "Incomplete packing and dispatch")
        report["factory_transport"] = self.pack_trace
        report["factory_dock"] = self.outbound.verify_dispatched(self.products[0])
        report["dispatch_counter"] = self.dispatch_counts
        report["retry_approval"] = "factory control panel or automatic Modbus coil 0"
        report["source_station"] = LOT_STATION.name
        report["source_station_sha256"] = hashlib.sha256(LOT_STATION.read_bytes()).hexdigest()
        return report


def run_factory(port, modbus_port, control, publish, *, with_panel=False):
    RESULTS.mkdir(exist_ok=True)
    with single_run(), tempfile.TemporaryDirectory(prefix="bearing_factory_") as scratch:
        control.checkpoint()
        publish(dict(stage="공장 스테이션 여는 중", progress=0))
        r = connect(port)
        try:
            work = Path(scratch)
            r.setSimulationSpeed(6)
            with FactoryShipment(modbus_port, control) as controller:
                run = FactoryRun(r, controller, work, control, publish)
                if with_panel:
                    tile_simulator(r)
                report = run.execute()
            report_file = work / "factory_result.json"
            report_file.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
            for item in sorted(work.iterdir(), key=lambda f:f == report_file):
                if item.name.startswith("scene_"):
                    continue
                target = RESULTS / ("factory_cycle.gif" if item.name == "lot_cycle.gif" else item.name)
                pending = target.with_suffix(target.suffix + ".new")
                shutil.copyfile(item, pending)
                os.replace(pending, target)
            counters = report["modbus_registers"]
            publish(dict(stage="시운전 완료", progress=100, counters={**counters, "dispatched":counters["shipped"]},
                         scene_path=RESULTS / "factory_overview.png", camera_path=RESULTS / "B003_seal.png",
                         history="최종 도크 인수 및 두 불량대 안착 확인"))
            print("PASS", json.dumps(counters), flush=True)
            return report
        except (Exception, KeyboardInterrupt):
            # After interruption restore only this runner's copy to its last complete save.
            if (STATION.exists() and r.ActiveStation().Name() == STATION.stem
                    and r.getParam("FACTORY_SCHEMA") == STAMP
                    and Path(r.getParam("FILE_OPENSTATION")).resolve() == STATION):
                r.CloseStation()
                r.AddFile(str(STATION))
            raise
        finally:
            r.Disconnect()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=20745)
    parser.add_argument("--modbus-port", type=int, default=15035)
    parser.add_argument("--headless", action="store_true", help="run without the control panel")
    parser.add_argument("--auto-start", action="store_true", help="launch the panel and start one lot")
    parser.add_argument("--speed", type=float, choices=(.5, 1., 2., 4.), default=1.)
    args = parser.parse_args()
    worker = partial(run_factory, args.port, args.modbus_port, with_panel=not args.headless)
    if args.headless:
        worker(HeadlessControl(speed=args.speed), lambda data: None)
    else:
        initial = RESULTS / "factory_overview.png"
        run_panel(worker, initial if initial.exists() else None, auto_start=args.auto_start)


if __name__ == "__main__":
    main()
