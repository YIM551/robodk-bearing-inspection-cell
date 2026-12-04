"""Small, millimetre-scale station meshes for the sealed-bearing inspection cell.

build_parts() returns colour/vertex pairs for RoboDK's coloured AddShape API.
Every three consecutive XYZ vertices form one outward-wound triangular face.
generate_assets() exports the same geometry as plain STL for CAD interchange.
"""

from math import cos, pi, radians, sin, sqrt
from pathlib import Path
from struct import pack


def rgba(red, green, blue):
    return (red / 255, green / 255, blue / 255, 1.0)


FRAME = rgba(66, 79, 81)
TRAY = rgba(91, 103, 102)
BODY = rgba(174, 181, 177)
DARK = rgba(38, 45, 46)
STEEL = rgba(177, 184, 187)
POLISHED = rgba(221, 224, 220)
RACE = rgba(112, 121, 123)
SEAL_BLUE = rgba(25, 85, 210)
SEAL_RIB = rgba(32, 92, 212)
CAGE = rgba(184, 151, 82)
AMBER = rgba(247, 169, 59)
LENS = rgba(84, 124, 108)

# Pose conventions. All XYZ dimensions and displacements below are millimetres.
PICK_TAB = (98, 0, 9)
BEARING_ON_TRAY = (0, 0, 8)
SPINDLE_TRAVEL = (0, 0, 22)
PROBE_TRAVEL = (0, 24, 0)
CLAMP_TRAVEL = (8, 0, 0)


def minus(a, b):
    return tuple(x - y for x, y in zip(a, b))


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def unit(v):
    length = sqrt(sum(x * x for x in v))
    return tuple(x / length for x in v)


class Mesh:
    def __init__(self):
        self.faces = {}

    def triangle(self, color, a, b, c):
        self.faces.setdefault(color, []).extend((a, b, c))

    def quad(self, color, a, b, c, d):
        self.triangle(color, a, b, c)
        self.triangle(color, a, c, d)

    def box(self, color, low, high):
        x, y, z = low
        X, Y, Z = high
        vertices = [(x, y, z), (X, y, z), (X, Y, z), (x, Y, z),
                    (x, y, Z), (X, y, Z), (X, Y, Z), (x, Y, Z)]
        for face in [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4),
                     (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]:
            self.quad(color, *(vertices[i] for i in face))

    def ring(self, color, center_xy, r_in, r_out, z_low, z_high,
             start=0, sweep=360, segments=64):
        """An annular extrusion about +Z, optionally with radial end faces."""
        x, y = center_xy
        count = max(2, round(segments * sweep / 360))

        def column(angle):
            a = radians(angle)
            dx, dy = cos(a), sin(a)
            return [(x + r * dx, y + r * dy, z) for r, z in
                    [(r_in, z_low), (r_out, z_low), (r_out, z_high), (r_in, z_high)]]

        first = prev = column(start)
        for i in range(1, count + 1):
            nxt = column(start + sweep * i / count)
            for j in range(4):
                k = (j + 1) % 4
                self.quad(color, prev[j], nxt[j], nxt[k], prev[k])
            prev = nxt
        if sweep < 360:
            self.quad(color, *first)
            self.quad(color, *reversed(prev))

    def rod(self, color, start, end, radius, sides=24):
        axis = unit(minus(end, start))
        other = (1, 0, 0) if abs(axis[0]) < 0.8 else (0, 1, 0)
        u = unit(cross(axis, other))
        v = cross(axis, u)
        ends = []
        for origin in [start, end]:
            rim = []
            for i in range(sides):
                a = 2 * pi * i / sides
                rim.append(tuple(origin[j] + radius * (cos(a) * u[j] + sin(a) * v[j])
                                 for j in range(3)))
            ends.append(rim)
        low, high = ends
        for i in range(sides):
            k = (i + 1) % sides
            self.quad(color, low[i], low[k], high[k], high[i])
            self.triangle(color, start, low[k], low[i])
            self.triangle(color, end, high[i], high[k])

    def ball(self, color, center, radius, sides=14, layers=8):
        x, y, z = center
        rings = []
        for j in range(1, layers):
            lat = -pi / 2 + pi * j / layers
            rings.append([(x + radius * cos(lat) * cos(2 * pi * i / sides),
                           y + radius * cos(lat) * sin(2 * pi * i / sides),
                           z + radius * sin(lat)) for i in range(sides)])
        for i in range(sides):
            k = (i + 1) % sides
            self.triangle(color, (x, y, z - radius), rings[0][k], rings[0][i])
            for lo, hi in zip(rings, rings[1:]):
                self.quad(color, lo[i], lo[k], hi[k], hi[i])
            self.triangle(color, (x, y, z + radius), rings[-1][i], rings[-1][k])


def bearing(sealed):
    m = Mesh()
    m.ring(STEEL, (0, 0), 12.5, 18.8, 0, 14)
    m.ring(STEEL, (0, 0), 25.3, 30, 0, 14)
    m.ring(POLISHED, (0, 0), 12.8, 13.7, 14, 14.12)
    m.ring(POLISHED, (0, 0), 27.9, 29.4, 14, 14.12)
    if sealed:
        m.ring(SEAL_BLUE, (0, 0), 18.7, 25.4, 11.9, 13.15)
        for r in [19.9, 23.8]:
            m.ring(SEAL_RIB, (0, 0), r, r + 0.45, 13.15, 13.42)
    else:
        m.ring(CAGE, (0, 0), 19.6, 24.6, 3.2, 4.9)
        for i in range(10):
            a = 2 * pi * i / 10
            m.ball(POLISHED, (22 * cos(a), 22 * sin(a), 8.4), 4.15)
            b = a + pi / 10
            m.rod(CAGE, (22 * cos(b), 22 * sin(b), 4.6),
                  (22 * cos(b), 22 * sin(b), 8.3), 1.35, 12)
    return m


def tray():
    m = Mesh()
    m.ring(TRAY, (0, 0), 19.7, 36, 0, 8)
    for y in [-36, 24]:
        m.box(TRAY, (-58, y, 0), (48, y + 12, 8))
    m.box(TRAY, (-58, -26, 0), (-44, 26, 8))
    m.box(TRAY, (36, -54, 0), (152, 54, 8))
    # The entire measured 100 x 100 VGC10 pad envelope is on a flat surface.
    m.box(BODY, (47, -51, 8), (149, 51, 9))
    for angle in (8, 101, 172):
        m.ring(DARK, (0, 0), 30.65, 34.5, 8, 11.8, angle, 48)
    for y in [-52.5, 52.5]:
        m.box(AMBER, (89, y - 0.7, 8), (111, y + 0.7, 8.3))
    return m


def fixture():
    m = Mesh()
    m.box(FRAME, (-80, -70, -104), (107, 68, -95))
    for x in [-70, 90]:
        for y in [-56, 51]:
            m.box(BODY, (x - 5, y - 5, -95), (x + 5, y + 5, -7))
    # Two ledges support the underside of the tray and leave the spindle clear.
    for x1, x2 in [(-54, -41), (48, 95)]:
        m.box(FRAME, (x1, -34, -10), (x2, 34, 0))
    m.box(FRAME, (-75, 50, -14), (96, 61, -6))
    for x in [-50, 68]:
        m.box(FRAME, (x, -50, -14), (x + 6, 60, -8))
    m.rod(DARK, (0, 0, -94), (0, 0, -43), 23)
    m.ring(RACE, (0, 0), 12.2, 24, -45, -41)
    m.box(DARK, (-16, -76, -38), (16, -66, -10))
    m.box(FRAME, (-86, -27, -24), (-69, 27, -6))
    return m


def spindle():
    m = Mesh()
    m.rod(RACE, (0, 0, -75), (0, 0, -23), 11.5)
    m.rod(STEEL, (0, 0, -23), (0, 0, -4), 10.6)
    m.box(DARK, (2, -0.8, -4), (8, 0.8, -3.9))
    return m


def probe():
    m = Mesh()
    m.box(DARK, (-9, -101, 8), (9, -78, 22))
    m.rod(STEEL, (0, -78, 15), (0, -58, 15), 3.4)
    m.rod(RACE, (0, -58, 15), (0, -54.7, 15), 1.6)
    m.ball(POLISHED, (0, -54.7, 15), 0.7, 10, 6)
    return m


def clamp():
    m = Mesh()
    m.box(BODY, (-82, -23, -6), (-71, 23, 10))
    m.box(AMBER, (-71, -22, 1), (-66, 22, 7.5))
    return m


def camera():
    m = Mesh()
    m.box(FRAME, (-132, 42, -98), (-107, 66, -87))
    m.box(BODY, (-126, 48, -87), (-114, 60, 156))
    m.box(FRAME, (-126, 47, 147), (-84, 60, 157))
    m.box(DARK, (-97, 21, 127), (-74, 57, 151))
    # Off-axis placement keeps the overhead pick approach unobstructed.
    m.rod(DARK, (-88, 33, 130), (-79, 29, 117), 10.5)
    m.rod(LENS, (-79, 29, 117), (-78.3, 28.7, 116), 7.1)
    m.box(AMBER, (-95, 22, 143), (-90, 23, 147))
    return m


def stop_sensor():
    m = Mesh()
    m.box(FRAME, (-15, -13, 0), (15, 13, 5))
    m.box(BODY, (-7, -5, 5), (7, 5, 36))
    m.box(DARK, (-11, -10, 33), (11, 10, 53))
    m.rod(AMBER, (11, 0, 44), (12.2, 0, 44), 4.5)
    return m


def output_table():
    m = Mesh()
    m.box(FRAME, (-65, -61, -11), (159, 61, -4))
    m.box(BODY, (-65, -61, -4), (159, 61, 0))
    for x in [-56, 148]:
        for y in [-51, 50]:
            m.box(FRAME, (x - 4, y - 4, -90), (x + 4, y + 4, -11))
    for y in [-58, 55]:
        m.box(DARK, (-57, y, 0), (150, y + 2.5, 2))
    return m


def build_parts():
    shapes = {'tray': tray(), 'bearing_sealed': bearing(True),
              'bearing_open': bearing(False), 'fixture': fixture(),
              'spindle': spindle(), 'probe': probe(), 'clamp': clamp(),
              'camera': camera(), 'stop_sensor': stop_sensor(),
              'output_table': output_table()}
    return {name: list(mesh.faces.items()) for name, mesh in shapes.items()}


def generate_assets(directory):
    """Write one binary STL per asset; build_parts() also preserves face colours."""
    out = Path(directory)
    out.mkdir(parents=True, exist_ok=True)
    result = {}
    for asset, parts in build_parts().items():
        path = out / (asset + '.stl')
        result[asset] = path
        triangle_count = sum(len(verts) // 3 for _, verts in parts)
        with path.open('wb') as target:
            target.write(b'Bearing final inspection cell'.ljust(80, b'\0'))
            target.write(pack('<I', triangle_count))
            for _, verts in parts:
                for i in range(0, len(verts), 3):
                    a, b, c = verts[i:i + 3]
                    normal = unit(cross(minus(b, a), minus(c, a)))
                    target.write(pack('<12fH', *normal, *a, *b, *c, 0))
    return result
