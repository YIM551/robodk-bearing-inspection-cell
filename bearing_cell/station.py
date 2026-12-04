"""Build the portable RoboDK station from the supplied hardware and local CAD shapes (mm)."""
from pathlib import Path
from robodk import robolink as rl
from robodk.robomath import Mat, eye, transl, rotz, rotx, pi
from geometry import build_parts, Mesh, rgba, PICK_TAB, BEARING_ON_TRAY

HERE = Path(__file__).resolve().parent
STATION = HERE / 'Bearing_QC.rdk'
NAME = STATION.stem
BASE_HEIGHT = 600
DECK = 700
POSITIONS = {'Infeed': (150,-525), 'Gauge': (465,-20),
             'OK 01': (360,380), 'NG 01': (110,515), 'NG 02': (-150,500)}
BATCH = ('B001', 'B002', 'B003')
# The belt moves along local +X. Its upper belt surface is at local Z=-2.
BELT = (-1640,-745,DECK+2)
FEED_PITCH = 350
QUEUE = tuple(POSITIONS['Infeed'][0] - FEED_PITCH*(i+1) for i in range(3))
NAMES = {'robot':'RB5-850', 'tool':'VGC10', 'belt':'Infeed conveyor',
         'fixture':'Gauge body', 'spindle':'Measuring spindle', 'probe':'Vibration probe',
         'clamp':'Tray clamp', 'camera':'Camera housing','sensor':'Arrival sensor',
         'furniture':'Workstation supports','guard':'Perimeter guard'}
def frame(r,name,parent,pose):
    obj=r.AddFrame(name,parent);obj.setPose(pose);obj.setVisible(False);return obj

def shape(r,name,groups,parent,pose):
    packets=[]
    for color,vertices in groups:
        packets.extend([Mat([list(p) for p in vertices]).tr(),list(color)])
    obj=r.AddShape(packets);obj.setName(name);obj.setParent(parent);obj.setPose(pose)
    obj.setVisible(True,False)
    return obj

def supports():
    m=Mesh(); dark=rgba(59,73,81); light=rgba(152,168,168); mat=rgba(83,111,116)
    def support(x,y,sx,sy,top):
        m.box(mat,(x-sx,y-sy,top-18),(x+sx,y+sy,top))
        for xx in (x-sx+15,x+sx-15):
            for yy in (y-sy+15,y+sy-15):
                m.box(light,(xx-12,yy-12,2),(xx+12,yy+12,top-18))
                m.box(dark,(xx-20,yy-20,0),(xx+20,yy+20,6))
    support(0,0,110,110,BASE_HEIGHT)
    support(465,-20,141,103,DECK-104)
    for pos in ['OK 01','NG 01','NG 02']:
        x,y=POSITIONS[pos];support(x+47,y,107,65,DECK-90)
    for x in (-1490,-700,210):
        for y in (-718,-327):
            m.box(light,(x-16,y-16,0),(x+16,y+16,DECK-58))
            m.box(dark,(x-32,y-30,0),(x+32,y+30,7))
    return list(m.faces.items())

def station_location(name):
    return transl(*POSITIONS[name],DECK)

def tcp_at(location,lift=0):
    # Cartesian commands are relative to robot base and use its active TCP.
    x,y=POSITIONS[location];tx,ty,tz=PICK_TAB
    return transl(x+tx,y+ty,DECK-BASE_HEIGHT+tz+lift)*rotz(pi/2)*rotx(pi)

def build(r):
    s=r.AddStation(NAME);r.setRunMode(rl.RUNMODE_SIMULATE)
    r.Render(False)
    try:
        parts=build_parts()
        models=HERE.parent/'Models'
        robot=r.AddFile(str(models/'RB5-850.robot'),s)
        robot.setName(NAMES['robot']);robot.Parent().setPose(transl(0,0,BASE_HEIGHT))
        tool=r.AddFile(str(models/'OnRobot-VGC10-Vacuum-Gripper.tool'),robot)
        tool.setName(NAMES['tool']);robot.setPoseTool(tool);robot.setPoseFrame(eye(4))
        robot.setJoints(robot.JointsHome())
        conveyor=r.AddFile(str(models/'Conveyor-Belt-2m.robot'),s)
        conveyor.setName(NAMES['belt']);conveyor.Parent().setPose(transl(*BELT))
        conveyor.setJoints([0])
        fence=r.AddFile(str(models/'Cell-Safety-Panels.sld'),s)
        fence.setName(NAMES['guard']);fence.Scale(0.70);fence.setPose(transl(-1430,-110,-116))
        fence.setColor([0.50,0.61,0.65,0.22])
        shape(r,NAMES['furniture'],supports(),s,eye(4))
        gauge=frame(r,'Inspection dock',s,station_location('Gauge'))
        for name in ['fixture','spindle','probe','clamp','camera']:
            shape(r,NAMES[name],parts[name],gauge,eye(4))
        # The photoeye looks across the belt from its far side.
        shape(r,NAMES['sensor'],parts['stop_sensor'],s,transl(150,-753,DECK-22)*rotz(pi/2))
        for label in ('OK 01','NG 01','NG 02'):
            nest=frame(r,label+' dock',s,station_location(label))
            shape(r,label+' stand',parts['output_table'],nest,eye(4))
        queue=frame(r,'Feed queue',conveyor,transl(*[-n for n in BELT]))
        for i,code in enumerate(BATCH):
            product=list(parts['tray'])
            bearing='bearing_open' if code=='B002' else 'bearing_sealed'
            product.extend((col,[(x,y,z+BEARING_ON_TRAY[2]) for x,y,z in verts])
                           for col,verts in parts[bearing])
            shape(r,code,product,queue,transl(QUEUE[i],POSITIONS['Infeed'][1],DECK))
        refs=frame(r,'Taught locations',robot.Parent(),eye(4))
        for label in POSITIONS:
            for suff,lift in [(' above',195),(' contact',0)]:
                t=r.AddTarget(label+suff,refs,robot)
                t.setAsCartesianTarget();t.setPose(tcp_at(label,lift));t.setVisible(False)
        for f in r.ItemList(rl.ITEM_TYPE_FRAME): f.setVisible(False)
        for x in [robot,tool,conveyor]:x.setVisible(True,False)
        for o in [robot.Parent(), conveyor.Parent(), gauge, queue, refs]:
            o.setParam('Tree','collapse')
        macro=HERE/'Start_Cell.py'
        if macro.is_file():r.AddFile(str(macro),s)
        robot.setPoseFrame(eye(4));robot.setPoseTool(tool)
        r.setParam('CELL_SCHEMA','bearing-qc-v1')
    finally:r.Render(True)
    overview(r)
    return s

def overview(r):
    # ViewPose is the inverse OpenGL camera pose. Target the working end of the line.
    from robodk.robomath import normalize3, cross, eye
    center=(-230,-80,620); camera=(2050,2180,2200)
    z=normalize3([a-b for a,b in zip(camera,center)])
    x=normalize3(cross([0,0,1],z));y=cross(z,x)
    p=eye(4);p.setVX(x);p.setVY(y);p.setVZ(z);p.setPos(camera)
    r.setViewPose(p.inv())

