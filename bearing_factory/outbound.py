"""S2 low-profile pallet shuttle, turntable wrapper and shipping berth, in mm."""

from math import ceil, cos, degrees, dist, isfinite, pi, radians
from time import sleep

from robodk import robolink as rl
from robodk.robomath import Mat, eye, pose_angle, rotz, transl

from bearing_cell.geometry import Mesh, rgba


# The supplied pallet's origin is a corner. Its 1200 x 800 footprint is
# centered at (1470,2290) in the original robot cell, with its deck at z=190.
ORIGIN = (1470, 2290, 0)
PALLET_OFFSET = transl(600, -400, 190) * rotz(pi/2)
WRAP = 3040
DISPATCH = 6060
TREAD = 46.15
LIFT = 16.0
REVOLUTIONS = 2
HEAD_HOME = 115
STEEL, DARK, ZINC = rgba(91,111,122), rgba(45,60,71), rgba(164,184,192)
TEAL, YELLOW, GREEN = rgba(40,124,128), rgba(238,168,52), rgba(75,190,125)


def _direct(parent, name):
    return next((child for child in parent.Childs() if child.Name() == name), None)


def _frame(r, parent, name, pose):
    item = _direct(parent, name)
    if item is None:
        item = r.AddFrame(name, parent)
        item.setPose(pose)
        item.setVisible(False)
    return item


def _shape(r, parent, name, build, revision=None):
    item = _direct(parent, name)
    if item is not None and revision and item.getParam("S2_GEOMETRY_REV") != revision:
        # Only these two generated mesh leaves can differ between draft builds.
        if item.Type() != rl.ITEM_TYPE_OBJECT or item.Childs():
            raise RuntimeError(f"Unexpected content attached to {name}")
        item.Delete()
        item = None
    if item is None:
        mesh = build()
        packets = []
        for color, points in mesh.faces.items():
            packets.extend([Mat([list(xyz) for xyz in points]).tr(), list(color)])
        item = r.AddShape(packets)
        item.setName(name)
        item.setParent(parent)
        item.setPose(eye(4))
        item.setVisible(True, False)
        if revision:
            item.setParam("S2_GEOMETRY_REV",revision)
    return item


def _tracks():
    mesh = Mesh()
    for side in (-1, 1):
        x = side*430
        mesh.box(STEEL, (x-30, -408, 26), (x+30, DISPATCH+412, 31))
        mesh.box(ZINC, (x-13, -408, 31), (x+13, DISPATCH+412, 35))
        # The guide returns around the outside of the power track. Leave the
        # rotary sweep free of raised guards and entrance/exit sensors.
        x = side*645
        for y1,y2 in ((-410,WRAP-820),(WRAP+820,DISPATCH+420)):
            mesh.box(TEAL, (x-15,y1,26), (x+15,y2,67))
            mesh.box(YELLOW, (x-18,y1,67), (x+18,y2,74))
    for y in range(-300,DISPATCH+360,180):
        mesh.box(DARK, (-385,y-15,26), (385,y+15,30))
        mesh.rod(ZINC, (-380,y,32.7), (380,y,32.7), 2, 8)
    for y in (790,1540,2200,3920,4580,5260):
        mesh.box(STEEL, (-749,y-62,26), (-657,y+62,83))
        mesh.rod(TEAL,(-744,y,86),(-666,y,86),29,12)
    return mesh


def _berth(terminal):
    mesh = Mesh()
    for x in (-535,535):
        for y in (-310,0,310):
            mesh.box(DARK,(x-64,y-22,26),(x+64,y+22,33))
            mesh.rod(ZINC,(x-61,y,TREAD-7),(x+61,y,TREAD-7),7,12)
    if terminal:
        for x in (-505,505):
            mesh.box(TEAL,(x-55,435,26),(x+55,465,161))
            mesh.box(YELLOW,(x-52,420,71),(x+52,435,149))
        for x in (-700,700):
            mesh.box(STEEL,(x-35,358,26),(x+35,428,38))
            mesh.rod(YELLOW,(x,393,38),(x,393,470),20,12)
            mesh.rod(DARK,(x,393,470),(x,393,533),19,12)
    return mesh


def _shuttle():
    mesh = Mesh()
    for x in (-430,430):
        mesh.box(DARK,(x-32,-290,35.45),(x+32,290,40))
        for y in (-226,226):
            mesh.box(TEAL,(x-42,y-48,40),(x+42,y+48,42))
    for y in (-176,176):
        mesh.box(STEEL,(-390,y-19,35.5),(390,y+19,38.0))
    return mesh


def _platen():
    mesh = Mesh()
    mesh.rod(TEAL,(0,0,39.3),(0,0,TREAD),283,40)
    for x in (-320,320):
        for y in (-311,311):
            mesh.rod(DARK,(0,0,42),(x,y,42),3,8)
            mesh.box(ZINC,(x-59,y-35,40.6),(x+59,y+35,TREAD))
    return mesh


def _wrapper():
    mesh = Mesh()
    # The mast and electric cabinet are outside the 722 mm pallet corner arc.
    mesh.box(TEAL,(875,-260,26),(1215,260,104))
    for x in (955,1048):
        mesh.box(STEEL,(x-23,-50,104),(x+23,50,1600))
    mesh.box(TEAL,(905,-106,1590),(1110,106,1660))
    mesh.box(DARK,(1100,-215,104),(1250,140,720))
    mesh.box(ZINC,(1098,-222,390),(1247,-215,676))
    for x, color in ((1131,GREEN),(1171,YELLOW),(1211,rgba(177,60,47))):
        mesh.rod(color,(x,-224,520),(x,-231,520),12,12)
    # Tall protective corner posts delineate the wrapper work area.
    for y in (-760,760):
        mesh.box(STEEL,(948,y-45,26),(1038,y+45,40))
        mesh.rod(YELLOW,(993,y,40),(993,y,645),27,12)
        mesh.rod(DARK,(993,y,645),(993,y,719),26,12)
    return mesh


def _film_head():
    mesh = Mesh()
    mesh.box(TEAL,(826,-80,0),(925,80,58))
    mesh.rod(ZINC,(856,0,56),(856,0,254),17,16)
    mesh.rod(rgba(197,220,219),(856,0,65),(856,0,239),49,24)
    mesh.rod(DARK,(829,-77,51),(829,-77,232),12,12)
    return mesh


def _film():
    mesh = Mesh()
    # Thin outer plies bind the side faces of the pallet and tray. The top
    # stays open, leaving the inspected bearing and its blue seal visible.
    for z in (-111,-69,-27,8):
        color = (0.62,0.85,0.87,0.19)
        high = z+32 if z<0 else 25
        for x in (-411,411):
            mesh.box(color,(x-0.65,-637,z),(x+0.65,637,high))
        for y in (-637,637):
            mesh.box(color,(-411,y-0.65,z),(411,y+0.65,high))
    return mesh


def _error(actual, expected):
    delta = expected.inv()*actual
    return dist(delta.Pos(), (0,0,0)), degrees(pose_angle(delta))


class Outbound:
    """Transport one accepted physical B001 from the original buffer to dispatch."""

    def __init__(self, r, station):
        self.r, self.station = r, station
        self._simulator()
        self.pallet = self._original("Pallet", rl.ITEM_TYPE_OBJECT)
        self.seat = _direct(self.pallet, "B001 datum pallet")
        if self.seat is None:
            raise RuntimeError("Missing B001 seat on original pallet")
        self.original_parent = self._original("Object Base", rl.ITEM_TYPE_FRAME)
        self.root = _frame(r,station,"S2 outbound line",transl(*ORIGIN))
        self.buffer = _frame(r,self.root,"S2 loading berth",eye(4))
        self.wrapper = _frame(r,self.root,"S2 stretch wrapper",transl(0,WRAP,0))
        self.dock = _frame(r,self.root,"S2 shipping dock",transl(0,DISPATCH,0))
        self.shuttle = _frame(r,self.root,"S2 shuttle axis",eye(4))
        self.turn = _frame(r,self.shuttle,"S2 rotary axis",eye(4))
        self.head = _frame(r,self.wrapper,"S2 wrap carriage axis",transl(0,0,HEAD_HOME))
        self.track = _shape(r,self.root,"S2 twin-chain track",_tracks,b"2")
        self.buffer_rollers = _shape(r,self.buffer,"S2 buffer rollers",lambda:_berth(False))
        self.dock_rollers = _shape(r,self.dock,"S2 dispatch rollers",lambda:_berth(True))
        self.car = _shape(r,self.shuttle,"S2 powered shuttle",_shuttle,b"2")
        self.platen = _shape(r,self.turn,"S2 rotary lift platen",_platen)
        self.mast = _shape(r,self.wrapper,"S2 wrapper mast and controls",_wrapper)
        self.roll = _shape(r,self.head,"S2 film dispenser",_film_head)
        self.film = _direct(self.pallet,"S2 applied stretch film")
        if self.film is None:
            self.film = _shape(r,self.wrapper,"S2 applied stretch film",_film)
            self._store_film()
        self.intended_contacts = {
            frozenset(("Pallet",item.Name())) for item in
            (self.buffer_rollers,self.platen,self.dock_rollers)
        }
        self.intended_contacts.add(frozenset(("B001","Pallet")))
        # With the load released, the lowered platen rests on the shuttle.
        self.intended_contacts.add(frozenset((self.platen.Name(),self.car.Name())))
        self.phase = "dispatched" if self.pallet.Parent() == self.dock else "buffer"
        self.moving = False
        self.metrics = {}

    def _simulator(self):
        if self.r.RunMode() != rl.RUNMODE_SIMULATE or self.r.ActiveStation() != self.station:
            raise RuntimeError("S2 requires its active RoboDK simulation station")

    def _original(self, name, kind):
        item = self.r.Item(name,kind)
        if not item.Valid() or item.Name() != name:
            raise RuntimeError(f"Missing original S2 interface item {name}")
        parent = item
        while parent.Valid() and parent != self.station:
            parent = parent.Parent()
        if parent != self.station:
            raise RuntimeError(f"{name} belongs to a different station")
        return item

    def _store_film(self):
        self.film.setVisible(False)
        self.film.setParent(self.wrapper)
        self.film.setPose(transl(0,0,2200))

    def reset(self):
        self._simulator()
        if self.moving:
            raise RuntimeError("Cannot reset an S2 movement in progress")
        self._store_film()
        self.pallet.setParent(self.original_parent)
        self.pallet.setPose(self.original_parent.PoseAbs().inv()*self.buffer.PoseAbs()*PALLET_OFFSET)
        self.shuttle.setPose(eye(4))
        self.turn.setPose(eye(4))
        self.head.setPose(transl(0,0,HEAD_HOME))
        self.phase, self.metrics = "buffer", {}

    def _placed(self, part):
        if (part.Name() != "B001" or part.Parent() != self.seat or
                self.seat.Parent() != self.pallet):
            raise RuntimeError("S2 requires accepted B001 physically seated on original Pallet")
        self._verify(part.PoseAbs(),self.seat.PoseAbs(),"product seating")

    def _verify(self, actual, expected, label):
        mm, deg = _error(actual,expected)
        if mm > 0.45 or deg > 0.16:
            raise RuntimeError(f"S2 {label}: {mm:.2f} mm / {deg:.3f} degree mismatch")
        return mm,deg

    def verify_dispatched(self, part):
        self._simulator()
        if self.moving or self.phase != "dispatched" or self.pallet.Parent() != self.dock:
            raise RuntimeError("S2 has not released the stopped pallet at dispatch")
        self._placed(part)
        if self.film.Parent() != self.pallet or not self.film.Visible():
            raise RuntimeError("Missing wrap on dispatched pallet")
        self._verify(self.film.Pose(),transl(400,600,0),"film location")
        mm,deg = self._verify(self.pallet.PoseAbs(),self.dock.PoseAbs()*PALLET_OFFSET,"dispatch berth")
        self._verify(self.shuttle.Pose(),transl(0,DISPATCH-520,0),"retracted transfer shuttle")
        self._verify(self.turn.Pose(),transl(0,0,-1),"lowered transfer platen")
        if not self.r.Collision(self.pallet,self.dock_rollers):
            raise RuntimeError("Dispatched pallet is not resting on its berth rollers")
        return {"stopped":True,"wrapped":True,"dock":self.dock.Name(),"pallet":self.pallet.Name(),
                "product":part.Name(),"pallet_world_xyz_mm":[round(v,3) for v in self.pallet.PoseAbs().Pos()],
                "product_world_xyz_mm":[round(v,3) for v in part.PoseAbs().Pos()],
                "dock_error_mm":round(mm,5),"dock_error_deg":round(deg,5)}

    def deliver(self, part, checkpoint, speed=1.0):
        self._simulator()
        self._placed(part)
        if self.moving or self.phase != "buffer" or self.pallet.Parent() != self.original_parent:
            raise RuntimeError("S2 loading berth is unavailable; reset before a new lot")
        self._verify(self.pallet.PoseAbs(),self.buffer.PoseAbs()*PALLET_OFFSET,"loading berth")
        part_offset = self.pallet.PoseAbs().inv()*part.PoseAbs()
        blockers = [self._original(n,t) for n,t in (
            ("AGV1",rl.ITEM_TYPE_ROBOT),("RB3",rl.ITEM_TYPE_ROBOT),("RB3_Tool",rl.ITEM_TYPE_TOOL),
            ("CON2",rl.ITEM_TYPE_ROBOT),("Panels",rl.ITEM_TYPE_OBJECT))]
        blockers += [self.track,self.mast,self.roll]
        self.metrics = {"samples":0,"collision_pair_tests":0,"checkpoints":[],
                        "max_pallet_follow_mm":0.0,"max_product_follow_mm":0.0,
                        "max_orientation_error_deg":0.0,"loaded_distance_mm":DISPATCH,
                        "wrap_degrees":0,"retract_mm":520}
        record = self.metrics

        def enter(name):
            self.phase = name
            checkpoint(name)
            record["checkpoints"].append({"phase":name,"pallet_world_xyz_mm":
                [round(v,3) for v in self.pallet.PoseAbs().Pos()],"product_world_xyz_mm":
                [round(v,3) for v in part.PoseAbs().Pos()]})

        def sample(y, height, angle=0.0, head=HEAD_HOME, deposited=False):
            checkpoint(self.phase)
            self._simulator()
            self.shuttle.setPose(transl(0,y,0))
            self.turn.setPose(transl(0,0,height)*rotz(radians(angle)))
            self.head.setPose(transl(0,0,head))
            # Compare native world feedback with the commanded pose, including
            # every intermediate rotation of the off-axis B001.
            support = self.dock.PoseAbs() if deposited else (
                self.root.PoseAbs()*transl(0,y,height)*rotz(radians(angle)))
            pallet_expected = support*PALLET_OFFSET
            a,b = self._verify(self.pallet.PoseAbs(),pallet_expected,"pallet following")
            c,d = self._verify(part.PoseAbs(),pallet_expected*part_offset,"B001 following")
            if part.Parent() != self.seat or self.pallet.Parent() != (self.dock if deposited else self.turn):
                raise RuntimeError("S2 load attachment changed in transit")
            for actor in (self.car, self.platen, self.pallet, part):
                for obstacle in blockers:
                    record["collision_pair_tests"] += 1
                    if self.r.Collision(actor,obstacle):
                        raise RuntimeError(f"S2 {self.phase}: {actor.Name()} contacts {obstacle.Name()}")
            record["samples"] += 1
            record["max_pallet_follow_mm"] = max(record["max_pallet_follow_mm"],a)
            record["max_product_follow_mm"] = max(record["max_product_follow_mm"],c)
            record["max_orientation_error_deg"] = max(record["max_orientation_error_deg"],b,d)
            multiplier = float(speed() if callable(speed) else speed)
            if not isfinite(multiplier) or multiplier <= 0:
                raise ValueError("S2 animation speed must be positive")
            sleep(0.035 / max(0.1,multiplier))

        def travel(start,end,height,deposited=False):
            count = ceil(abs(end-start)/60)
            for i in range(1,count+1):
                sample(start+(end-start)*i/count,height,deposited=deposited)

        self.moving = True
        try:
            enter("buffer")
            self.pallet.setParentStatic(self.turn)
            for z in (0,4,8,12,LIFT):
                sample(0,z)
            enter("to_wrapper")
            travel(0,WRAP,LIFT)
            enter("wrapping")
            for angle in range(0,360*REVOLUTIONS+1,6):
                head = HEAD_HOME + 110*(1-cos(radians(angle/REVOLUTIONS)))/2
                sample(WRAP,LIFT,angle,head)
            record["wrap_degrees"] = 360*REVOLUTIONS
            self.film.setParent(self.pallet)
            self.film.setPose(transl(400,600,0))
            self.film.setVisible(True,False)
            enter("to_dispatch")
            travel(WRAP,DISPATCH,LIFT)
            for z in (12,8,4,0):
                sample(DISPATCH,z)
            self.pallet.setParentStatic(self.dock)
            sample(DISPATCH,-1,deposited=True)
            travel(DISPATCH,DISPATCH-520,-1,deposited=True)
        finally:
            self.moving = False
        enter("dispatched")
        record["receipt"] = self.verify_dispatched(part)
        return record
