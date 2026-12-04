"""Run the three-bearing batch in RoboDK and record its actual positions and inspections."""
import argparse
import json
import os
from pathlib import Path
import time
import socket
import subprocess

from robodk import robolink as rl
from robodk.robomath import eye, transl, rotz, pi
from control import CellController
from geometry import SPINDLE_TRAVEL, PROBE_TRAVEL, CLAMP_TRAVEL
from pathcheck import configure
from station import (BATCH, BASE_HEIGHT, DECK, FEED_PITCH, HERE, NAME, NAMES,
                     POSITIONS, QUEUE, STATION, build, overview, station_location, tcp_at)

def require(condition,message):
    if not condition: raise RuntimeError(message)

def close_xyz(p,q,eps=0.35):
    return max(abs(a-b) for a,b in zip(p.Pos(),q.Pos()))<=eps

def named(r,name,kind=None):
    item=r.Item(name) if kind is None else r.Item(name,kind)
    require(item.Valid() and item.Name()==name,f'Missing station item: {name}')
    return item

def connect(rebuild=False):
    port=int(os.environ.get('BEARING_CELL_PORT','20510'))
    def listening():
        try:
            with socket.create_connection(('127.0.0.1',port),.35): return True
        except OSError: return False
    if not listening():
        exe=Path(os.environ.get('ROBODK_HOME','C:/RoboDK'))/'bin'/'RoboDK-GL2.exe'
        require(exe.is_file(),f'Missing software-graphics RoboDK: {exe}')
        proc=subprocess.Popen([str(exe),'-NEWINSTANCE',f'-PORT={port}','-NOSPLASH','-SKIPINI','-AllowExternalAPI'],
                              env={**os.environ,'QT_OPENGL':'software'})
        for _ in range(120):
            if listening():break
            require(proc.poll() is None,'RoboDK GL2 exited during startup')
            time.sleep(.2)
        require(listening(),'RoboDK GL2 did not start the API')
    r=rl.Robolink(port=port)
    opened=[s for s in r.getOpenStations() if s.Name()==NAME]
    if opened: r.setActiveStation(opened[0])
    if rebuild:
        if opened:
            require(r.getParam('CELL_SCHEMA')=='bearing-qc-v1','Another station uses this name')
            r.CloseStation()
        s=build(r);r.Save(str(STATION),s)
    elif not opened:
        require(STATION.is_file(),'Build the station first with --build')
        r.AddFile(str(STATION))
    require(r.ActiveStation().Name()==NAME and r.getParam('CELL_SCHEMA')=='bearing-qc-v1',
            'Active station is not the bearing inspection cell')
    r.setRunMode(rl.RUNMODE_SIMULATE)
    return r

class Run:
    def __init__(self,r,args):
        self.r,self.args=r,args
        self.robot=named(r,NAMES['robot'],rl.ITEM_TYPE_ROBOT)
        self.tool=named(r,NAMES['tool'],rl.ITEM_TYPE_TOOL)
        self.belt=named(r,NAMES['belt'],rl.ITEM_TYPE_ROBOT)
        self.gear={key:named(r,NAMES[key]) for key in ('fixture','spindle','probe','clamp','camera','sensor','furniture','guard')}
        self.places={p:named(r,p+' stand') for p in ('OK 01','NG 01','NG 02')}
        self.dock=named(r,'Inspection dock');self.queue=named(r,'Feed queue')
        self.products={p:named(r,p,rl.ITEM_TYPE_OBJECT) for p in BATCH}
        self.robot.setPoseFrame(eye(4));self.robot.setPoseTool(self.tool)
        self.home=self.robot.JointsHome().list()
        self.out=args.output;self.out.mkdir(parents=True,exist_ok=True)
        self.results={};self.holds=[];self.occupied={};self.spinning=False
        self.locked=False;self.held=None;self.belt_stopped=True
        self.started={};self.cycle_times={}
        r.setSimulationSpeed(args.speed)
        self.robot.setSpeed(320,95,900,280)
        self.reset()
        self.check=configure(r,self.robot,self.tool,self.products,[self.gear,self.places],self.belt)
        self.check.fixed_mount(self.robot,self.gear['furniture'],'RB5 base bolted to support',link_a=0)
        for code in BATCH:self.check.contacts(code,[self.belt])
        self.check.pose('initial home and three queued carriers')

    def reset(self):
        r=self.r;r.setCollisionActive(0);r.Render(False)
        try:
            self.belt.setJoints([0])
            for i,(code,part) in enumerate(self.products.items()):
                part.setParent(self.queue);part.setPose(transl(QUEUE[i],POSITIONS['Infeed'][1],DECK))
            for key in ('clamp','spindle','probe'):self.gear[key].setPose(eye(4))
            self.robot.setJoints(self.home)
        finally:r.Render(True)
        overview(r)

    def label(self,txt):
        print(txt,flush=True);self.r.ShowMessage(txt,False)

    def home_clear(self):
        return max(abs(a-b) for a,b in zip(self.robot.Joints().list(),self.home)) < 0.12

    def go(self,mode,target,label):
        require(not self.spinning,'Robot motion prohibited while spindle is active')
        self.check.preflight(mode,target,label)
        if mode=='J':self.robot.MoveJ(target)
        else:self.robot.MoveL(target)
        self.check.pose(label+' endpoint')

    def above(self,label):
        j=self.robot.SolveIK(tcp_at(label,195),self.home,self.tool.PoseTool()).list()
        require(len(j)==6,'Approach out of reach: '+label)
        self.go('J',j,label+' approach')

    def surfaces(self,where):
        if where=='Infeed':return [self.belt]
        if where=='Gauge':return [self.gear['fixture'],self.gear['clamp'],self.gear['spindle'],self.gear['probe']]
        return [self.places[where]]

    def feed(self,i,code):
        require(self.home_clear() and not self.locked and 'Gauge' not in self.occupied,'Feed interlock')
        self.belt_stopped=False
        for k in range(1,15):
            self.belt.setJoints([(i+k/14)*FEED_PITCH])
            self.check.pose(f'{code} conveyor {k}/14')
            time.sleep(0.018)
        self.belt_stopped=True
        require(close_xyz(self.products[code].PoseAbs(),station_location('Infeed')),f'{code} missed stop: {self.products[code].PoseAbs().Pos()}')
        self.occupied['Infeed']=code

    def transfer(self,code,source,dest):
        p=self.products[code]
        require(self.occupied.get(source)==code and dest not in self.occupied,'Source or destination occupancy conflict')
        require(not self.held and self.belt_stopped,'Grip or belt interlock')
        if source=='Gauge' or dest=='Gauge':
            require(not self.locked and self.actuators_home(),'Gauge still engaged')
        self.above(source)
        self.check.contacts(code,self.surfaces(source),gripping=True)
        self.go('L',tcp_at(source),source+' pickup')
        expected=station_location(source)
        require(close_xyz(p.PoseAbs(),expected) and close_xyz(self.robot.Pose(),tcp_at(source)),
                'Vacuum interlock: tool not over the requested tray')
        p.setParentStatic(self.tool);self.held=code
        require(p.Parent()==self.tool and close_xyz(p.PoseAbs(),expected),'Vacuum attachment failed')
        del self.occupied[source]
        self.go('L',tcp_at(source,195),source+' lift')
        self.check.contacts(code,[],gripping=True)
        self.above(dest)
        self.check.contacts(code,self.surfaces(dest),gripping=True)
        self.go('L',tcp_at(dest),dest+' set down')
        expected=station_location(dest)
        require(close_xyz(p.PoseAbs(),expected),'Tray did not arrive at '+dest)
        dest_frame=self.dock if dest=='Gauge' else self.places[dest].Parent()
        p.setParentStatic(dest_frame);self.held=None
        require(p.Parent()==dest_frame and close_xyz(p.PoseAbs(),expected),'Release failed')
        self.occupied[dest]=code
        self.go('L',tcp_at(dest,195),dest+' withdraw')
        self.check.contacts(code,self.surfaces(dest))
        self.go('J',self.home,'robot clear')

    def actuators_home(self):
        return not self.spinning and all(close_xyz(self.gear[k].Pose(),eye(4),0.1) for k in ('spindle','probe'))

    def clamp(self,close):
        require(self.home_clear() and self.actuators_home(),'Gauge clamp interlock')
        self.gear['clamp'].setPose(transl(*CLAMP_TRAVEL) if close else eye(4))
        self.locked=close
        self.check.pose('clamp closed' if close else 'clamp open')

    def spin(self,stage):
        require(self.home_clear() and self.locked and 'Gauge' in self.occupied,'Inspection interlock')
        if stage=='test_engage':
            require(self.actuators_home(),'Spindle not at home before engaging')
            for step in range(1,6):
                self.gear['spindle'].setPose(transl(0,0,SPINDLE_TRAVEL[2]*step/5))
                self.gear['probe'].setPose(transl(0,PROBE_TRAVEL[1]*step/5,0))
                self.check.pose('coupling and probe approach')
            self.spinning=True
            for step in range(1,17):
                self.gear['spindle'].setPose(transl(*SPINDLE_TRAVEL)*rotz(step*pi/4))
                self.check.pose('spindle rotation');time.sleep(.012)
        elif stage=='test_retract':
            self.spinning=False
            for step in range(4,-1,-1):
                self.gear['spindle'].setPose(transl(0,0,SPINDLE_TRAVEL[2]*step/5))
                self.gear['probe'].setPose(transl(0,PROBE_TRAVEL[1]*step/5,0))
                self.check.pose('spindle and probe retract')
        else:raise ValueError(stage)

    def one(self,cell,code,i):
        from camera import capture
        self.label(code+'  |  Infeed')
        self.feed(i,code);start=time.monotonic();cell.arrive(code)
        self.transfer(code,'Infeed','Gauge');self.clamp(True)
        def photograph():
            image=capture(self.r,self.optics)
            (self.out/(code+'_camera.png')).write_bytes(image)
            return image
        def hold(product):
            require(self.actuators_home() and self.locked and self.home_clear() and self.occupied['Gauge']==product,'Hold interlock failed')
            self.holds.append(cell.snapshot())
            self.label(product+'  |  Inspection HOLD - retry')
            if not self.args.manual:
                time.sleep(.6);cell.retry()
        result=cell.inspect(code,on_motion=self.spin,on_hold=hold,image=photograph)
        self.label(code+'  |  '+result)
        self.clamp(False)
        candidates=['OK 01'] if result=='OK' else ['NG 01','NG 02']
        slot=next((k for k in candidates if k not in self.occupied),None)
        require(slot,'Output full: batch paused before pickup')
        self.transfer(code,'Gauge',slot)
        require(cell.placed(code,result),'Duplicate deposit')
        self.results[code]={'decision':result,'slot':slot,'world_xyz_mm':[round(v,3) for v in self.products[code].PoseAbs().Pos()]}
        self.cycle_times[code]=round(time.monotonic()-start,3)

    def execute(self):
        from camera import make_camera
        self.optics=make_camera(self.r,self.dock)
        cell=self.cell
        if cell:
            for i,code in enumerate(BATCH):self.one(cell,code,i)
            end=cell.snapshot()
            require([end[k] for k in ('arrived','ok','ng','hold','stale_replies')]==[3,1,2,0,1],str(end))
            require([self.occupied[k] for k in ('OK 01','NG 01','NG 02')]==list(BATCH),'Incorrect physical deposits')
            require(len(self.holds)==1 and self.holds[0]['product']=='B003' and self.holds[0]['hold']==1,'Unexpected HOLD')
            for k,code in self.occupied.items():
                require(close_xyz(self.products[code].PoseAbs(),station_location(k)),'Final location mismatch')
            self.check.pose('batch complete')
            stats=self.check.summary()
            require(not stats['missing_active_pairs'],'Some configured collision pairs were not checked: '+str(stats['missing_active_pairs'][:5]))
            report={'status':'PASS','robodk_version':self.r.Version(),'mode':'RoboDK simulation',
                    'optics':'RoboDK rendered scene and OpenCV','vibration':'simulated test readings',
                    'auto_retry':not self.args.manual,'counts':end,'products':self.results,'hold_snapshots':self.holds,
                    'wall_cycle_seconds':self.cycle_times,'collision_checks':stats,'events':cell.events}
            (self.out/'test_result.json').write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding='utf-8')
            self.label('Batch complete  |  3 inspected  |  1 OK  |  2 NG')
            time.sleep(.8)
        overview(self.r)
        self.r.Command('Snapshot',str(self.out/'station_complete.png'))
        print('PASS',self.out/'test_result.json',flush=True)

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build',action='store_true',help='Rebuild supplied station from scratch and run')
    parser.add_argument('--manual',action='store_true',help='Wait at HOLD for retry via Modbus coil 0')
    parser.add_argument('--speed',type=float,default=6)
    parser.add_argument('--modbus-port',type=int,default=15020)
    parser.add_argument('--output',type=Path,default=HERE/'results')
    args=parser.parse_args()
    with CellController(modbus_port=args.modbus_port) as cell:
        r=connect(args.build)
        run=Run(r,args);run.cell=cell;run.execute()

if __name__=='__main__':main()

