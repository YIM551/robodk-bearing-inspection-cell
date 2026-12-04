"""Inspection station, robot sweeps and real optical images for the two-robot scenario."""
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import cv2
import numpy as np
from robodk import robolink as rl
from robodk.robomath import Mat, eye, transl, rotz, rotx, pi

PROJECT = Path(__file__).resolve().parents[1]
for path in (PROJECT, PROJECT / 'bearing_cell'):
    if str(path) not in sys.path:
        sys.path.append(str(path))
from bearing_cell.main import Run, require, named, close_xyz
from station import BATCH, BELT, NAMES, build, tcp_at, station_location
from geometry import PICK_TAB
from camera import _camera_axes, LENS_MM, FACE_PLANE_Z_MM, FIELD_WIDTH_MM, RECTIFIED_PIXELS
from pathcheck import CollisionMap
from amr import BODY_LINK, DOCK_TRAY_XYZ


def build_inspection(r, name):
    """Construct a new station from the original catalogue/CAD meshes."""
    station = build(r)
    station.setName(name)
    legacy_macro = r.Item('Start_Cell', rl.ITEM_TYPE_PROGRAM_PYTHON)
    if legacy_macro.Valid() and legacy_macro.Name() == 'Start_Cell':
        legacy_macro.Delete()
    robot = named(r, NAMES['robot'], rl.ITEM_TYPE_ROBOT)
    robot.setPoseFrame(robot.Parent())
    named(r, NAMES['belt']).Parent().setPose(transl(*BELT))
    # Enclose the packing stop too. The supplied CAD had previously been scaled to 70%.
    guard = named(r, NAMES['guard'])
    guard.Scale(1.0 / 0.70)
    guard.setPose(transl(-2200, 0, -166))
    return station


def optical_frame(r, dock, snapshot_path):
    """Capture the active station through the fixture lens, using the main 3D view.

    RoboDK's OpenGL view looks down -Z, while the calibrated image uses +Z.
    The viewport's 30-degree vertical field is independent of its pixel size.
    A homography rectifies the bearing top face before OpenCV checks the seal.
    """
    axes = _camera_axes()
    lens = np.eye(4)
    lens[:3,:3] = axes @ np.diag([1, -1, -1])
    lens[:3,3] = LENS_MM
    previous = r.ViewPose()
    try:
        r.Command('Tree', 'Hidden')
        r.setViewPose((dock.PoseAbs() * Mat(lens.tolist())).inv())
        r.Render(True)
        response = r.Command('Snapshot', str(snapshot_path))
        require(response == 'OK' and snapshot_path.exists(), 'RoboDK optical snapshot failed')
        raw = cv2.imdecode(np.fromfile(snapshot_path, dtype=np.uint8), cv2.IMREAD_COLOR)
        require(raw is not None, 'Unreadable optical snapshot')
    finally:
        r.setViewPose(previous)
        r.Command('Tree', 'Visible')
    h,w = raw.shape[:2]
    half = FIELD_WIDTH_MM / 2
    corners = np.array([[-half,half], [half,half], [half,-half], [-half,-half]])
    camera_xyz = (np.column_stack((corners, np.full(4, FACE_PLANE_Z_MM))) - LENS_MM) @ axes
    pixels = (camera_xyz[:,:2] / camera_xyz[:,2,None]) * (h/2 / np.tan(np.deg2rad(15)))
    pixels += ((w-1)/2, (h-1)/2)
    last = RECTIFIED_PIXELS - 1
    dst = np.float32([[0,0],[last,0],[last,last],[0,last]])
    transform = cv2.getPerspectiveTransform(pixels.astype(np.float32), dst)
    image = cv2.warpPerspective(raw, transform, (RECTIFIED_PIXELS,RECTIFIED_PIXELS))
    ok, png = cv2.imencode('.png', image)
    require(ok, 'Encoding the inspection image failed')
    return png.tobytes()


class CellMap(CollisionMap):
    def add_mobile_checks(self, mobile, static):
        # Native LD-250 CAD is on link 4. The frame axes 0..3 have no CAD.
        body, deck = mobile.body, mobile.deck
        for equipment in static:
            self._add(body,equipment,BODY_LINK,0)
            self._add(deck,equipment)
        for link in range(len(self.robot.Joints().list())+1):
            self._add(self.robot,body,link,BODY_LINK)
        self._add(self.tool,body,0,BODY_LINK)
        for pieces in self.carriers.values():
            for piece in pieces:
                self._add(piece,body,0,BODY_LINK)
        self._refresh()


class InspectionRun(Run):
    def __init__(self, r, output_dir, speed=8, manual=False, mobile=None):
        self.mobile = mobile
        self.r = r
        self.args = SimpleNamespace(speed=speed, manual=manual, output=Path(output_dir))
        self.out = self.args.output
        self.out.mkdir(parents=True,exist_ok=True)
        self.robot=named(r,NAMES['robot'],rl.ITEM_TYPE_ROBOT)
        self.tool=named(r,NAMES['tool'],rl.ITEM_TYPE_TOOL)
        self.belt=named(r,NAMES['belt'],rl.ITEM_TYPE_ROBOT)
        self.gear={key:named(r,NAMES[key]) for key in ('fixture','spindle','probe','clamp','camera','sensor','furniture','guard')}
        self.places={p:named(r,p+' stand') for p in ('OK 01','NG 01','NG 02')}
        self.dock=named(r,'Inspection dock')
        self.queue=named(r,'Feed queue')
        self.products={p:named(r,p,rl.ITEM_TYPE_OBJECT) for p in BATCH}
        self.robot.setPoseFrame(self.robot.Parent())
        self.belt.Parent().setPose(transl(*BELT))
        self.robot.setPoseTool(self.tool)
        self.home=self.robot.JointsHome().list()
        self.results={};self.holds=[];self.occupied={};self.spinning=False
        self.locked=False;self.held=None;self.belt_stopped=True
        self.cycle_times={}
        r.setSimulationSpeed(speed)
        self.robot.setSpeed(320,95,900,280)
        self.reset()
        equipment=list(self.gear.values())+list(self.places.values())
        if mobile:
            mobile.reset()
        scene_parts=equipment + ([mobile.body, mobile.deck] if mobile else [])
        self.check=CellMap(r,self.robot,self.tool,self.products,scene_parts,self.belt)
        if mobile:
            self.check.add_mobile_checks(mobile,equipment+[self.belt])
        self.check.fixed_mount(self.robot,self.gear['furniture'],'RB5 base bolted to pedestal')
        for code in BATCH:self.check.contacts(code,[self.belt])
        self.check.pose('initial inspection cell')

    def one(self, cell, code, i):
        self.label(code+' | Infeed')
        self.feed(i,code)
        start=time.monotonic()
        cell.arrive(code)
        self.transfer(code,'Infeed','Gauge')
        self.clamp(True)
        def photograph():
            png=optical_frame(self.r,self.dock,self.out/(code+'_lens.png'))
            (self.out/(code+'_camera.png')).write_bytes(png)
            return png
        def hold(product):
            require(self.actuators_home() and self.locked and self.home_clear()
                    and self.occupied.get('Gauge') == product, 'Unsecured HOLD')
            self.holds.append(cell.snapshot())
            self.label(product+' | Inspection HOLD')
            if not self.args.manual:
                time.sleep(.6)
                cell.retry()
        decision=cell.inspect(code, on_motion=self.spin, on_hold=hold, image=photograph)
        self.label(code+' | '+decision)
        self.clamp(False)
        slots=['OK 01'] if decision=='OK' else ['NG 01','NG 02']
        slot=next((k for k in slots if k not in self.occupied),None)
        require(slot is not None,'Output full: carrier remains at gauge')
        self.transfer(code,'Gauge',slot)
        require(cell.placed(code,decision),'Duplicate product count')
        self.results[code]={'decision':decision,'slot':slot,'world_xyz_mm':[round(v,3) for v in self.products[code].PoseAbs().Pos()]}
        self.cycle_times[code]=round(time.monotonic()-start,3)
        return decision

    def load_mobile(self, code, mobile):
        """The arm may enter the shared area only after dock arrival and stop."""
        require(mobile is self.mobile and mobile.docked() and not mobile.payloads(),
                'Mobile dock not ready for loading')
        require(self.occupied.get('OK 01') == code and self.results[code]['decision']=='OK'
                and not self.held and self.home_clear(), 'Product not ready for handoff')
        part=self.products[code]
        source='OK 01'
        self.above(source)
        self.check.contacts(code,self.surfaces(source),gripping=True)
        self.go('L',tcp_at(source),source+' pickup for LD-250')
        require(close_xyz(part.PoseAbs(),station_location(source)) and close_xyz(self.robot.Pose(),tcp_at(source)),
                'Tool and buffered tray are misaligned')
        part.setParentStatic(self.tool)
        require(part.Parent()==self.tool,'Tray lift failed')
        self.held=code
        del self.occupied[source]
        self.go('L',tcp_at(source,195),source+' lift for LD-250')
        self.check.contacts(code,[],gripping=True)
        require(mobile.docked() and not mobile.payloads(),'Dock changed before robot entry')
        docking = mobile.payload_frame.PoseAbs()
        require(close_xyz(docking,transl(*DOCK_TRAY_XYZ)), 'Unexpected mobile placement')
        contact = self.robot.Parent().PoseAbs().inv()*docking*transl(*PICK_TAB)*rotz(pi/2)*rotx(pi)
        above = transl(0,0,195)*contact
        dock_seed=[170, 10, 100, -35, 90, -170]
        joints=self.robot.SolveIK(above,dock_seed,self.tool.PoseTool()).list()
        require(len(joints)==6,'Unreachable mobile load pose')
        self.go('J',joints,'LD-250 approach')
        self.check.contacts(code,[mobile.deck],gripping=True)
        self.go('L',contact,'LD-250 deposit')
        require(close_xyz(part.PoseAbs(),docking) and mobile.docked(),'Unconfirmed deck seating')
        part.setParentStatic(mobile.payload_frame)
        mobile.validate_payload(part)
        self.held=None
        self.occupied['AMR dock']=code
        self.go('L',above,'LD-250 withdraw')
        self.check.contacts(code,[mobile.deck])
        self.go('J',self.home,'clear shared dock')
        return self.home_clear()


