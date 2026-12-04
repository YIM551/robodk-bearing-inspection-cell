"""Shared stock, kitting, traffic markings and wayfinding for the two-cell factory."""

import os
from itertools import product
from math import radians, tan
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont
from robodk import robolink as rl
from robodk.robomath import Mat, cross, dot, eye, normalize3

from bearing_cell.geometry import Mesh, rgba


CAMPUS = "Factory | stock and shared services"
FLOOR = rgba(53, 64, 71)
PAINT = rgba(164, 180, 178)
TEAL = rgba(44, 156, 152)
AMBER = rgba(226, 158, 61)
STEEL = rgba(100, 120, 127)
FRAME = rgba(47, 78, 97)
WHITE = rgba(235, 239, 224)
INK = rgba(32, 47, 55)
Z = 25.0


def _add(r, parent, name, mesh):
    data = []
    for color, vertices in mesh.faces.items():
        data.extend([Mat([list(p) for p in vertices]).tr(), list(color)])
    obj = r.AddShape(data)
    obj.setParent(parent)
    obj.setPose(eye(4))
    obj.setName(name)
    obj.setVisible(True, False)
    return obj


def _paint(m, color, rect):
    x, y, X, Y = rect
    h = Z + 4
    m.quad(color, (x,y,h), (X,y,h), (X,Y,h), (x,Y,h))


def _label(mesh, text, at, width, height, color=WHITE, wall=False):
    """Place filled glyph contours on the floor or on a sign facing +X."""
    fonts = Path(os.environ.get("WINDIR", "C:/Windows")) / "Fonts"
    try:
        font = ImageFont.truetype(str(fonts / "segoeuib.ttf"), 44)
    except OSError:
        font = ImageFont.truetype("DejaVuSans-Bold.ttf", 44)
    left, top, right, bottom = font.getbbox(text)
    mask = Image.new("1", (right-left, bottom-top))
    ImageDraw.Draw(mask).text((-left,-top), text, font=font, fill=1)
    scale = min(width/mask.width, height/mask.height)
    x, y, z = at

    def point(u,v):
        return (x,y+u,z+v) if wall else (x-v,y+u,z)

    # Merge each raster span through adjacent rows before making its two
    # triangles. The signs stay vector geometry when the RDK is reopened.
    spans = {}
    for row in range(mask.height + 1):
        current = set()
        col = 0
        while row < mask.height and col < mask.width:
            if not mask.getpixel((col,row)):
                col += 1
                continue
            start = col
            while col < mask.width and mask.getpixel((col,row)):
                col += 1
            current.add((start,col))
        for span in list(spans):
            if span not in current:
                u, U = (a*scale for a in span)
                v, V = (mask.height-row)*scale, (mask.height-spans.pop(span))*scale
                mesh.quad(color, point(u,v), point(U,v), point(U,V), point(u,V))
        for span in current:
            spans.setdefault(span,row)


def _box(m, x, y, z, depth, width, height, shade):
    """One sealed carton including kraft tape, shipping slip and barcode."""
    X, Y, H = x+depth, y+width, z+height
    m.box(shade, (x,y,z), (X,Y,H))
    m.box(rgba(210, 180, 126), (x+depth*.47,y-.4,H-.4), (x+depth*.57,Y+.4,H+1.4))
    m.box(WHITE, (X,y+width*.12,z+height*.38), (X+1.4,y+width*.42,z+height*.72))
    pos = y+width*.16
    for bar in (3, 7, 3, 5):
        m.box(INK, (X+1.4,pos,z+height*.44), (X+2.0,pos+bar,z+height*.63))
        pos += bar + 4


def _tote(m, x, y, z, length=320, width=265):
    color, lip = rgba(38, 117, 130), rgba(90, 158, 161)
    m.box(color,(x,y,z),(x+width,y+length,z+14))
    for side in (y,y+length-13):
        m.box(color,(x,side,z+14),(x+width,side+13,z+164))
        m.box(lip,(x-3,side-2,z+156),(x+width+3,side+15,z+168))
    m.box(color,(x,y,z+14),(x+13,y+length,z+168))
    m.box(color,(x+width-13,y,z+14),(x+width,y+length,z+100))
    m.box(lip,(x+width-15,y-2,z+96),(x+width+3,y+length+2,z+110))


def _rack(m, x, y, bay_type):
    depth, length = 680, 1750
    for dx in (0, depth-48):
        for dy in (0, length-48):
            m.box(STEEL,(x+dx-18,y+dy-18,Z),(x+dx+67,y+dy+67,Z+13))
            m.box(FRAME,(x+dx,y+dy,Z+13),(x+dx+48,y+dy+48,1510))
    for dy in (22,length-22):
        for base in (220,820):
            m.rod(STEEL,(x+33,y+dy,base),(x+depth-33,y+dy,base+550),12,6)
            m.rod(STEEL,(x+depth-33,y+dy,base),(x+33,y+dy,base+550),12,6)
    oak, kraft = rgba(170, 129, 88), rgba(181, 145, 99)
    for level, surface in enumerate((225,825,1425)):
        m.box(STEEL,(x+21,y+19,surface-23),(x+depth-21,y+length-19,surface))
        for dx in (8,depth-32):
            m.box(AMBER,(x+dx,y+45,surface-66),(x+dx+24,y+length-45,surface))
        for i in range(4):
            if (i + level + bay_type) % 7 == 4:
                continue
            y0 = y + 80 + i*405
            if (bay_type+level) % 3 == 0:
                _tote(m, x+240, y0, surface)
            else:
                h = (215,300,250)[(i+bay_type)%3]
                _box(m,x+190,y0,surface,365,305,h,(oak,kraft)[i%2])
                if i == 1 and level < 2:
                    _box(m,x+195,y0+10,surface+h+1.4,340,288,171,kraft)


def _bench(m, x, y, supplied):
    # Stand-up kitting bench, lower tote shelf and an anodized work surface.
    for dx in (15,475):
        for dy in (15,1195):
            m.box(STEEL,(x+dx,y+dy,Z),(x+dx+40,y+dy+40,840))
    m.box(FRAME,(x+12,y+12,235),(x+524,y+1240,263))
    m.box(STEEL,(x,y,840),(x+540,y+1250,880))
    m.box(rgba(159,179,172),(x,y,880),(x+540,y+1250,890))
    _tote(m,x+80,y+150,263)
    if supplied:
        for i in range(3):
            for j in range(2):
                px, py = x+165+i*94, y+225+j*108
                m.ring(rgba(190,201,197),(px,py),17,32,890,915,segments=16)
        _tote(m,x+110,y+690,890)
    else:
        _box(m,x+75,y+125,890,355,412,250,rgba(186,148,97))
        _box(m,x+115,y+695,890,290,285,184,rgba(170,130,80))


def _sign(m, x, y, head, title, line, accent):
    # Clear sight lines over the original transparent safety enclosure.
    for dy in (110,2190):
        m.box(STEEL,(x-52,y+dy-56,Z),(x+52,y+dy+56,Z+17))
        m.box(FRAME,(x-28,y+dy-31,Z+17),(x+28,y+dy+31,2220))
    m.box(INK,(x-45,y,1740),(x+52,y+2310,2320))
    m.box(accent,(x+55,y,1745),(x+63,y+590,2315))
    _label(m, head,(x+74,y+45,1870),505,300,WHITE,True)
    _label(m, title,(x+64,y+660,2005),1585,245,WHITE,True)
    _label(m, line,(x+64,y+665,1815),1520,95,rgba(163,186,187),True)


def _markings():
    m = Mesh()
    # Equipment envelope and shared lane edges. No marking spans the AGV's
    # path at either the cross-aisle or the original docking positions.
    for x in (-4740,4740):
        _paint(m, PAINT,(x,-4650,x+23,9300))
    for y in (-4640,9300):
        _paint(m, PAINT,(-4740,y,4763,y+23))
    _paint(m, AMBER,(3820,-2850,3850,2630))
    _paint(m, AMBER,(580,2840,610,9000))
    _paint(m, AMBER,(3110,2970,3140,9000))
    for y in range(3240,8900,730):
        _paint(m, PAINT,(-460,y,-440,y+390))
    for i in range(6):
        y = 3040+i*120
        _paint(m, PAINT,(-400,y,360,y+52))
    # Visible floor locations for inbound totes and dispatch materials.
    for x,y,w,h in ((-1940,3860,800,1640),(-1940,6320,800,1640),
                    (3650,5410,820,1540),(3650,7420,820,1540)):
        for a in (x,x+w):
            _paint(m,TEAL,(a,y,a+20,y+h))
        for b in (y,y+h):
            _paint(m,TEAL,(x,b,x+w+20,b+20))
    _label(m,"INFEED",(-590,-4410,30),1370,245,PAINT)
    _label(m,"STOCK",(-3060,4050,30),1310,230,PAINT)
    _label(m,"PACK",(4250,3430,30),1220,270,PAINT)
    return m


def _factory_items():
    storage, benches, signs = Mesh(), Mesh(), Mesh()
    for bay, (x,y) in enumerate(((-4540,-3110),(-4540,-860),
                                 (-3880,3230),(-3880,5490),(-3880,7660))):
        _rack(storage, x, y, bay)
    _bench(benches,-1800,4010,True)
    _bench(benches,-1800,6480,True)
    _bench(benches,3800,5550,False)
    _bench(benches,3800,7540,False)
    _sign(signs,-3680,-3400,"S1","INSPECTION","VISION  /  GAUGE",TEAL)
    _sign(signs,-4330,6010,"S2","DISPATCH","WRAP  /  OUTBOUND",rgba(179,119,46))
    return storage, benches, signs


def build_campus(r, station):
    """Add campus assets to a simulation copy; leave both process frames intact."""
    if r.RunMode() != rl.RUNMODE_SIMULATE or station != r.ActiveStation():
        raise RuntimeError("Factory scenery requires the active simulation station")
    room = r.Item("Room",rl.ITEM_TYPE_OBJECT)
    if not room.Valid() or room.Name() != "Room":
        raise RuntimeError("Factory layout requires the supplied Room floor")
    existing = next((a for a in station.Childs() if a.Name() == CAMPUS), None)
    if existing is not None:
        return existing
    group = r.AddFrame(CAMPUS,station)
    group.setPose(eye(4))
    group.setVisible(False)
    try:
        room.setColor(list(FLOOR))
        # Geometry stays visible while axes and item-name overlays are hidden.
        for frame in r.ItemList(rl.ITEM_TYPE_FRAME):
            frame.setVisible(False)
        for kind in (rl.ITEM_TYPE_ROBOT,rl.ITEM_TYPE_TOOL):
            for item in r.ItemList(kind):
                item.setVisible(True,False)
        extension = Mesh()
        extension.box(FLOOR,(-5000,5000.2,0),(5000,9580,Z))
        _add(r,group,"North hall floor",extension)
        _add(r,group,"Factory floor markings",_markings())
        storage, benches, signs = _factory_items()
        _add(r,group,"Stock racks | components and cartons",storage)
        _add(r,group,"Kitting and packing benches",benches)
        _add(r,group,"S1 and S2 wayfinding",signs)
        group.setParam("Tree","collapse")
    except Exception:
        group.Delete()
        raise
    return group


def overview(r):
    """Fit every physical corner into the current perspective viewport."""
    r.Command("ViewPerspective","1")
    width, height = (int(n) for n in r.Command("Size3D").lower().split("x"))
    z = normalize3((16200,-6800,15500))
    x = normalize3(cross([0,0,1],z))
    y = cross(z,x)
    points = []
    for kind in (rl.ITEM_TYPE_OBJECT,rl.ITEM_TYPE_ROBOT,rl.ITEM_TYPE_TOOL):
        for obj in r.ItemList(kind):
            if not obj.Visible():
                continue
            bounds = obj.setParam("BoundingBox")
            if isinstance(bounds,dict) and "min" in bounds and "max" in bounds:
                for point in product(*zip(bounds["min"],bounds["max"])):
                    points.append((dot(x,point),dot(y,point),dot(z,point)))
    if not points:
        raise RuntimeError("No visible factory geometry to frame")

    # RoboDK's perspective viewport has a 30-degree vertical field of view.
    # Intersect the allowed eye positions for every corner of every bounding
    # box, retaining a 4% border on all four sides independent of aspect ratio.
    half_y = tan(radians(15)) * .92
    half_x = half_y * width/max(1,height)
    centers, distances = [], []
    for axis, half in ((0,half_x),(1,half_y)):
        low = min(p[axis] - p[2]*half for p in points)
        high = max(p[axis] + p[2]*half for p in points)
        centers.append((low+high)/2)
        distances.append((high-low)/(2*half))
    distance = max(distances)
    camera = eye(4)
    camera.setVX(x)
    camera.setVY(y)
    camera.setVZ(z)
    camera.setPos([centers[0]*x[i]+centers[1]*y[i]+distance*z[i] for i in range(3)])
    r.setViewPose(camera.inv())
    r.Render(True)
    r.Update()
