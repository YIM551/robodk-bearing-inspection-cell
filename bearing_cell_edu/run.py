"""Run the educational two-robot lot and verify it in the live RoboDK station."""
import argparse
import json
from math import dist
from pathlib import Path
import sys
import tempfile
import time

HERE = Path(__file__).resolve().parent
sys.path.append(str(HERE.parent / "bearing_cell"))
from robodk import robolink as rl
from robodk.robomath import eye, normalize3, cross
from amr import Mobile, build_mobile, PACK_TRAY_XYZ
from hmi import EduController, read_status
from inspection import InspectionRun, build_inspection
from preview import write_preview
from session import connect_educational

STATION = HERE / "Bearing_QC_Edu.rdk"
STAMP = "bearing-inspection-transport-edu-1"
LOT = ("B001", "B002", "B003")


def verify(condition, detail):
    if not condition:
        raise RuntimeError(detail)


def point_view(r, center, offset):
    z = normalize3(offset)
    x = normalize3(cross([0, 0, 1], z))
    pose = eye(4)
    pose.setVX(x)
    pose.setVY(cross(z, x))
    pose.setVZ(z)
    pose.setPos([a+b for a,b in zip(center,offset)])
    r.setViewPose(pose.inv())


def overview(r):
    point_view(r, (-1040,-50,450), (3100,3650,2450))


def workstation(r, rebuild):
    previous_stations=set(s.item for s in r.getOpenStations())
    loaded = next((s for s in r.getOpenStations() if s.Name()==STATION.stem), None)
    if loaded:
        r.setActiveStation(loaded)
        verify(r.getParam("EDU_CELL_SCHEMA")==STAMP, "Station name already in use")
        if not rebuild:
            return loaded
        r.CloseStation()
    if STATION.is_file() and not rebuild:
        s = r.AddFile(str(STATION))
        verify(s.Valid() and r.getParam("EDU_CELL_SCHEMA")==STAMP, "Invalid education station file")
        return s
    station = build_inspection(r, STATION.stem)
    build_mobile(r, station)
    r.AddFile(str(HERE / "Start_Edu_Cell.py"), station)
    r.setParam("EDU_CELL_SCHEMA", STAMP)
    r.setParam("EDU_PROJECT_DIR",str(HERE))
    for child in station.Childs():
        child.setParam("Tree","collapse")
    overview(r)
    r.Save(str(STATION), station)
    for other in r.getOpenStations():
        if other!=station and other.item not in previous_stations and other.Name().startswith("New Station") and not other.Childs():
            r.setActiveStation(other)
            r.CloseStation()
    r.setActiveStation(station)
    verify(STATION.exists() and STATION.stat().st_size>100000, "Station save failed")
    return station


class Batch:
    def __init__(self,r,cell,arm,mobile,folder,temp):
        self.r,self.cell,self.arm,self.mobile=r,cell,arm,mobile
        self.folder,self.temp=folder,temp
        self.frames=[]
        self.hand_off=[]
        self.guards_tested=[]
        self.start_time=time.monotonic()

    def shot(self,caption,center=None):
        if center:
            point_view(self.r,center,(1500,1900,1430))
        else:
            overview(self.r)
        path=self.temp / ("scene_%02d.png" % len(self.frames))
        guard=self.arm.gear["guard"]
        was_visible=guard.Visible()
        try:
            # Reveal the two robots for the still frame. No mechanism moves during capture.
            guard.setVisible(False)
            self.r.Command("Tree","Hidden")
            self.r.Render(True)
            self.r.Update()
            self.r.Command("Snapshot",str(path))
        finally:
            guard.setVisible(was_visible,False)
            self.r.Command("Tree","Visible")
        verify(path.is_file() and path.stat().st_size>1000,"Viewport capture failed")
        self.frames.append((caption,path))

    def record(self,stage):
        self.hand_off.append(dict(stage=stage,time_s=round(time.monotonic()-self.start_time,3),
                                  arm_clear=self.arm.home_clear(),mobile_stopped=self.mobile.stopped,
                                  mobile_joints=[round(x,3) for x in self.mobile.body.Joints().list()],
                                  payloads=[o.Name() for o in self.mobile.payloads()],
                                  tray_xyz_mm=[round(x,3) for x in self.arm.products["B001"].PoseAbs().Pos()],
                                  telemetry=self.cell.snapshot()))

    def blocked(self,label,call):
        try:
            call()
        except (ValueError,RuntimeError) as exc:
            self.guards_tested.append(dict(test=label,result="blocked",reason=str(exc)))
        else:
            raise RuntimeError("Missing interlock: "+label)

    def deliver(self,code):
        m,c,arm=self.mobile,self.cell,self.arm
        tray=arm.products[code]
        verify(arm.occupied.get("OK 01")==code and arm.home_clear(),"OK buffer not ready")
        start=time.monotonic()
        verify(c.update_transport("REQUESTED",code,1),"Transport request not registered")
        verify(not c.update_transport("REQUESTED",code,1),"Request counted twice")
        c.update_transport("DOCKING")
        self.record("request issued; docking confirmation withheld")
        self.blocked("loading while undocked",lambda:arm.load_mobile(code,m))
        verify(arm.occupied.get("OK 01")==code and not m.payloads() and arm.home_clear(),
               "Tray moved before dock confirmation")
        self.shot("B001 양품 판정 · 도킹을 기다리는 동안 트레이는 OK 01에 유지",(-400,95,500))
        time.sleep(1)
        c.equipment(location="ROUTE_DOCK")
        m.move_to_dock(arm.check.pose)
        verify(m.docked() and not m.payloads() and arm.home_clear(),"Docking feedback mismatch")
        c.equipment(location="DOCK",docked=True)
        c.update_transport("DOCKED")
        self.record("vehicle stationary and deck empty")
        c.update_transport("LOADING")
        arm.load_mobile(code,m)
        verify(m.docked() and m.validate_payload(tray) and arm.home_clear() and not arm.held,
               "Loading or arm clearance failed")
        c.equipment(loaded=True)
        c.update_transport("LOADED")
        self.record("tray seated and gripper clear")
        self.shot("도킹 완료 · RB5-850이 B001을 LD-250 상판에 인계",(-380,120,520))
        self.blocked("departure without clearance signal",
                     lambda:m.move_to_pack(tray=tray,arm_clear=lambda:False))
        verify(m.docked() and m.validate_payload(tray),"Vehicle moved against departure interlock")
        c.equipment(departure_permitted=arm.home_clear())
        c.update_transport("IN_TRANSIT")
        c.equipment(location="ROUTE_PACK",docked=False)
        def in_transit(label):
            arm.check.pose(label)
            verify(arm.home_clear(),"RB5 entered shared space during AMR travel")
            if label.endswith(" 42/85"):
                self.shot("포장 구역으로 운반 · B001이 상판과 함께 이동")
        m.move_to_pack(in_transit,tray=tray,arm_clear=arm.home_clear)
        verify(m.at_pack() and m.validate_payload(tray) and dist(tray.PoseAbs().Pos(),PACK_TRAY_XYZ)<.4,
               "Tray did not arrive at packing stop")
        c.equipment(location="PACK",docked=False,loaded=True,departure_permitted=False)
        c.update_transport("DELIVERED")
        verify(not c.update_transport("DELIVERED"),"Duplicate delivery completion")
        self.record("B001 stopped on vehicle at packing")
        return round(time.monotonic()-start,3)

    def execute(self,license_name,manual):
        r,c,arm,m=self.r,self.cell,self.arm,self.mobile
        self.shot("시작 · 베어링 3개 공급, 이동로봇 대기")
        for i,code in enumerate(LOT):
            arm.one(c,code,i)
            if code=="B001":
                self.frames.append(("B001 검사 영상 · 파란 씰 확인, 모의 진동 지수 0.42",arm.out/"B001_camera.png"))
                transit_s=self.deliver(code)
            elif code=="B002":
                self.frames.append(("B002 검사 영상 · 씰이 빠져 볼과 케이지가 노출됨",arm.out/"B002_camera.png"))
                self.shot("B002 씰 누락 · 회전 검사 생략 후 NG 01 격리",(75,80,535))
        stats=arm.check.summary()
        verify(not stats["issues"] and not stats["missing_active_pairs"], "Collision check failed")
        end=c.snapshot()
        expected={"arrived":3,"ok":1,"ng":2,"hold":0,"seal_ng":1,"vib_ng":1,
                  "stale_replies":1,"transport_requests":1,"transport_completed":1}
        verify(all(end[k]==v for k,v in expected.items()),"Incorrect final counts: "+str(end))
        verify(c.finished==dict(zip(LOT,("OK","SEAL_NG","VIB_NG"))),"Wrong verdict by product")
        verify(len(arm.holds)==1 and arm.holds[0]["product"]=="B003" and
               arm.holds[0]["hold"]==1,"Missing B003 hold")
        verify("OK 01" not in arm.occupied and m.at_pack() and m.validate_payload(arm.products["B001"]),
               "Final packing position or empty buffer check failed")
        final={}
        for code,where in zip(LOT,("PACK / LD-250","NG 01","NG 02")):
            item=arm.products[code]
            if code!="B001":
                dock=arm.places[where].Parent()
                verify(arm.occupied.get(where)==code and item.Parent()==dock and
                       dist(item.PoseAbs().Pos(),dock.PoseAbs().Pos())<.4,"Wrong destination: "+code)
            final[code]=dict(verdict=c.finished[code],destination=where,parent=item.Parent().Name(),
                             xyz_mm=[round(v,3) for v in item.PoseAbs().Pos()])
        registers=read_status(c.modbus_port)
        verify(all(registers[k]==v for k,v in expected.items()) and
               registers["loaded"]==1 and registers["B001_result"]==1 and
               registers["B002_result"]==2 and registers["B003_result"]==3,
               "Modbus feedback mismatched")
        exposure=next(e for e in c.events if e["event"]=="hold" and e["product"]=="B003")
        first_vibration=next(e for e in c.events if e["event"]=="request" and e["product"]=="B003" and e["test"]=="vibration")
        waiting=round(exposure["time_s"]-first_vibration["time_s"],3)
        verify(waiting>=4.98 and arm.holds[0]["ng"]==1 and arm.holds[0]["ok"]==1,
               "B003 timed hold or counts failed")
        verify(not any(e["product"]=="B002" and e["event"]=="test_engage" for e in c.events),
               "Rotation test should be skipped on seal failure")
        self.shot("B003 재검 후 진동 초과 · NG 02 격리",(75,80,535))
        self.shot("시운전 완료 · 투입 3개, 양품 운송 1개, 불량 격리 2개")
        report={"status":"PASS","RoboDK":r.Version(),"license":license_name,"station":STATION.name,
                "API_port":r.PORT,"run_mode":"SIMULATE","retry":"external Modbus coil 0" if manual else "automatic demonstration",
                "inputs":{"seal":"OpenCV on RoboDK-rendered scene","vibration":"simulated unitless index"},
                "counts":end,"verified_locations":final,"modbus_feedback":registers,
                "inspection_seconds":arm.cycle_times,"shipment_seconds":transit_s,"B003_timeout_seconds":waiting,
                "holds":arm.holds,"collision_checks":stats,"interlock_tests":self.guards_tested,
                "handoff_trace":self.hand_off,"mobile_path":{"step_mm":20,"samples":m.samples},"events":c.events}
        write_preview(self.frames,self.folder/"simulation.gif")
        (self.folder/"test_result.json").write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding="utf-8")
        print("PASS", json.dumps(expected),self.folder,flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--build",action="store_true",help="rebuild the educational station before running")
    p.add_argument("--manual",action="store_true",help="wait for an operator retry via Modbus on B003")
    p.add_argument("--speed",type=float,default=6)
    p.add_argument("--modbus-port",type=int,default=15021)
    p.add_argument("--output",type=Path,default=HERE/"results")
    args=p.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    with EduController(modbus_port=args.modbus_port) as c, tempfile.TemporaryDirectory(prefix="bearing_edu_demo_") as td:
        r,license_name=connect_educational()
        print("RoboDK",r.Version(),license_name,"port",r.PORT,flush=True)
        try:
            workstation(r,args.build)
            m=Mobile(r)
            arm=InspectionRun(r,args.output,speed=args.speed,manual=args.manual,mobile=m)
            Batch(r,c,arm,m,args.output,Path(td)).execute(license_name,args.manual)
        finally:
            r.Disconnect()

if __name__=="__main__":
    main()

