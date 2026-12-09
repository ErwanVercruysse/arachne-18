"""ARACHNE-18 control board (rev 5): parts, placement, wiring, routing and all output files.

Remake of the CNC-milled Rev4 board: same 80 x 100 mm outline, mounting holes and module
placement, with an ESP32-S3 SuperMini, an ADXL345 (GY-291) and an LM2596 buck module.

Made for milling: through-hole only, wide tracks and gaps, everything routed on the bottom
(solder) side where possible. Where a track has to cross another, it hops to the top side
through two "pin vias" (a short header pin soldered on both sides). No silkscreen.

    python3 cad/pcb/build_board.py

writes, next to this file:
    control_board.kicad_pcb / .kicad_sch / .kicad_pro, control_board.pretty/, fp-lib-table
    fab/  Gerbers + drill files for the Makera, and preview pictures
"""
import heapq, json, math, uuid
from pathlib import Path
import numpy as np
from scipy import ndimage

HERE = Path(__file__).resolve().parent
NAME = 'control_board'
W, H = 80.0, 100.0                 # board size, mm (x right, y down, origin top-left)
CORNER = 3.0
OFF = (100.0, 50.0)                # where the board sits on the KiCad page

CLR = 0.5                          # copper-copper gap, mm (room for the V-bit)
EDGE_CLR = 0.6
VIA_PAD, VIA_DRILL = 2.0, 1.0      # pin via: a 0.64 mm header pin through a 1.0 mm hole
TRACK = {'GND': 2.0, '+12V': 2.0, '+5V': 1.5}
SIGNAL = 0.8
TOP_FACTOR, VIA_COST, TURN_COST = 4.0, 60.0, 0.25

# ---------------------------------------------------------------- footprints
def hdr(n, pitch=2.54, pad=1.8, drill=1.0, horizontal=False, names=None):
    pads = []
    for i in range(n):
        x, y = (i * pitch, 0) if horizontal else (0, i * pitch)
        pads.append(dict(num=str(i + 1), name=(names[i] if names else str(i + 1)), x=x, y=y,
                         size=pad, drill=drill, shape='rect' if i == 0 else 'circle'))
    return pads

def two(dx, dy, pad, drill, first_square=False):
    return [dict(num='1', name='1', x=0, y=0, size=pad, drill=drill, shape='rect' if first_square else 'circle'),
            dict(num='2', name='2', x=dx, y=dy, size=pad, drill=drill, shape='circle')]

ESP_LEFT = ['IO8', 'IO9', 'IO10', 'IO11', 'IO12', 'IO13', '3V3', 'GND', '5V']     # top -> bottom (USB end)
ESP_RIGHT = ['IO7', 'IO6', 'IO5', 'IO4', 'IO3', 'IO2', 'IO1', 'RX', 'TX']
ADXL_PINS = ['GND', 'VCC', 'CS', 'INT1', 'INT2', 'SDO', 'SDA', 'SCL']             # left -> right; body towards the top edge

FOOTPRINTS = {
    'PowerIn_P7.2mm': dict(pads=two(7.2, 0, 4.6, 2.7, True), outline=(-3.0, -3.0, 10.2, 3.0),
                           descr='12 V input: XT60PW pins or two thick wires, 7.2 mm apart'),
    'LM2596_Module': dict(pads=[dict(num=n, name=n, x=x, y=y, size=2.4, drill=1.3, shape='circle')
                                for n, x, y in [('IN-', 0, 0), ('IN+', 18.0, 0), ('OUT-', 0, 40.1), ('OUT+', 18.0, 40.1)]],
                          outline=(-1.7, -1.7, 19.7, 41.8), descr='LM2596 step-down module, 43 x 21 mm'),
    'GY-291_ADXL345': dict(pads=hdr(8, horizontal=True, names=ADXL_PINS), outline=(-1.2, -14.4, 19.2, 1.1),
                           descr='GY-291 ADXL345 breakout, pin row at the bottom, board body above it'),
    'ESP32-S3_SuperMini': dict(pads=[dict(num=str(i + 1), name=n, x=0, y=i * 2.54, size=1.8, drill=1.0,
                                          shape='rect' if i == 0 else 'circle') for i, n in enumerate(ESP_LEFT)] +
                               [dict(num=str(i + 10), name=n, x=15.24, y=i * 2.54, size=1.8, drill=1.0, shape='circle')
                                for i, n in enumerate(ESP_RIGHT)],
                               outline=(-1.38, -1.6, 16.62, 21.92), descr='ESP32-S3 SuperMini on 2x9 header pins, USB-C end down'),
    'Servo_Left': dict(pads=[dict(num='3', name='DATA', x=0, y=0, size=1.8, drill=1.0, shape='circle'),
                             dict(num='2', name='+12V', x=2.54, y=0, size=1.8, drill=1.0, shape='circle'),
                             dict(num='1', name='GND', x=5.08, y=0, size=1.8, drill=1.0, shape='rect')],
                       outline=(-1.4, -1.4, 6.5, 1.4), descr='STS3215 servo port, lying along the left edge: data outside, GND inside'),
    'Servo_Right': dict(pads=[dict(num='1', name='GND', x=0, y=0, size=1.8, drill=1.0, shape='rect'),
                              dict(num='2', name='+12V', x=2.54, y=0, size=1.8, drill=1.0, shape='circle'),
                              dict(num='3', name='DATA', x=5.08, y=0, size=1.8, drill=1.0, shape='circle')],
                        outline=(-1.4, -1.4, 6.5, 1.4), descr='STS3215 servo port, lying along the right edge: data outside, GND inside'),
    'Header_1x3_H': dict(pads=hdr(3, names=['GND', '3V3', 'SIG'], horizontal=True), outline=(-1.4, -1.27, 6.48, 1.27),
                         descr='sensor port: GND, 3.3 V, signal (three of them stacked make a 3x3 block)'),
    'Header_1x6': dict(pads=hdr(6, names=['GND', '5V', 'IO4', 'IO5', 'IO6', 'IO7']), outline=(-1.4, -1.4, 1.4, 14.1),
                       descr='spare GPIO header with 5 V'),
    'R_Axial_P10.16mm': dict(pads=two(10.16, 0, 1.8, 0.9), outline=(1.5, -1.3, 8.66, 1.3), descr='1/4 W resistor'),
    'R_Axial_P10.16mm_Vertical': dict(pads=two(0, 10.16, 1.8, 0.9), outline=(-1.3, 1.5, 1.3, 8.66), descr='1/4 W resistor, along y'),
    'CP_Radial_P5.00mm': dict(pads=two(0, 5.0, 2.0, 1.0, True), outline=(-4.0, -1.5, 4.0, 6.5), descr='electrolytic, 8 mm'),
    'Terminal_1x2_P5.08mm': dict(pads=two(5.08, 0, 2.6, 1.3, True), outline=(-2.5, -3.5, 7.6, 3.5), descr='screw terminal'),
}

# ---------------------------------------------------------------- parts: ref, footprint, (x, y) of pad 1, value, pin->net
SL = {'GND': 'GND', '+12V': '+12V', 'DATA': 'BUS'}
PARTS = [
    ('J1', 'PowerIn_P7.2mm', (37.4, 9.6), '12 V in', {'1': 'GND', '2': '+12V'}),
    ('U1', 'LM2596_Module', (38.2, 20.2), 'LM2596 set to 5.1 V', {'IN-': 'GND', 'IN+': '+12V', 'OUT+': '+5V'}),
    ('U2', 'GY-291_ADXL345', (17.1, 33.8), 'ADXL345', {'GND': 'GND', 'VCC': '+3V3', 'CS': '+3V3', 'INT1': 'ADXL_INT',
                                                          'SDO': 'GND', 'SDA': 'SDA', 'SCL': 'SCL'}),
    ('U3', 'ESP32-S3_SuperMini', (42.2, 77.68), 'ESP32-S3 SuperMini',
     {'IO8': 'SCL', 'IO9': 'SDA', 'IO10': 'ADXL_INT', 'IO11': 'SENS1', 'IO12': 'SENS2', 'IO13': 'SENS3', '3V3': '+3V3',
      'GND': 'GND', 'IO7': 'IO7', 'IO6': 'IO6', 'IO5': 'IO5', 'IO4': 'IO4', 'IO2': 'VBAT', 'IO1': 'BUS_IO'}),
    ('J2', 'Servo_Left', (4.0, 30.5), 'servo L1', SL), ('J3', 'Servo_Left', (4.0, 50.5), 'servo L2', SL),
    ('J4', 'Servo_Left', (4.0, 70.5), 'servo L3', SL), ('J5', 'Servo_Right', (70.92, 30.5), 'servo R1', SL),
    ('J6', 'Servo_Right', (70.92, 50.5), 'servo R2', SL), ('J7', 'Servo_Right', (70.92, 70.5), 'servo R3', SL),
    ('R1', 'R_Axial_P10.16mm', (64.0, 88.5), '560', {'1': 'BUS_IO', '2': 'BUS'}),
    ('R2', 'R_Axial_P10.16mm_Vertical', (73.46, 74.0), '100k', {'1': '+12V', '2': 'VBAT'}),
    ('R3', 'R_Axial_P10.16mm_Vertical', (70.92, 74.0), '22k', {'1': 'GND', '2': 'VBAT'}),
    ('C1', 'CP_Radial_P5.00mm', (6.54, 76.0), '470 uF 25 V', {'1': '+12V', '2': 'GND'}),
    ('J8', 'Terminal_1x2_P5.08mm', (60.5, 52.0), '5 V to Pi', {'1': '+5V', '2': 'GND'}),
    ('J9', 'Header_1x6', (62.5, 60.0), 'spare GPIO', {'GND': 'GND', '5V': '+5V', 'IO4': 'IO4', 'IO5': 'IO5',
                                                        'IO6': 'IO6', 'IO7': 'IO7'}),
    ('S1', 'Header_1x3_H', (26.0, 85.3), 'sensor 1', {'GND': 'GND', '3V3': '+3V3', 'SIG': 'SENS1'}),
    ('S2', 'Header_1x3_H', (26.0, 87.84), 'sensor 2', {'GND': 'GND', '3V3': '+3V3', 'SIG': 'SENS2'}),
    ('S3', 'Header_1x3_H', (26.0, 90.38), 'sensor 3', {'GND': 'GND', '3V3': '+3V3', 'SIG': 'SENS3'}),
]
# The main power and servo-bus tracks, laid by hand (bottom side). Servo ports carry data outside,
# +12 V in the middle and GND inside, so these three run as nested rings without ever crossing.
TRUNKS = [
    ('BUS', [(4.0, 70.5), (4.0, 12.0), (14.0, 2.0), (66.0, 2.0), (76.0, 12.0), (76.0, 86.6), (74.16, 88.5)]),
    ('+12V', [(6.54, 70.5), (6.54, 12.46), (14.6, 4.4), (65.4, 4.4), (73.46, 12.46), (73.46, 74.0)]),
    ('+12V', [(44.6, 4.4), (44.6, 9.6)]), ('+12V', [(56.2, 4.4), (56.2, 20.2)]), ('+12V', [(6.54, 70.5), (6.54, 76.0)]),
    ('GND', [(9.08, 30.5), (9.08, 70.5)]), ('GND', [(70.92, 30.5), (70.92, 74.0)]),
    # sensor block: signal rows run straight across to ESP IO11..IO13, 3.3 V and GND run down their columns
    ('SENS1', [(31.08, 85.3), (42.2, 85.3)]), ('SENS2', [(31.08, 87.84), (42.2, 87.84)]), ('SENS3', [(31.08, 90.38), (42.2, 90.38)]),
    ('+3V3', [(28.54, 85.3), (28.54, 92.92), (42.2, 92.92)]), ('GND', [(26.0, 85.3), (26.0, 90.38)]),
    # ADXL345: SDO (address 0x53) gets its GND from above the pin row, so nothing below has to cross it
    ('GND', [(29.8, 33.8), (29.8, 31.0), (17.1, 31.0), (17.1, 33.8)]),
    # upper GND: J1 -> buck IN- -> across the top of the ADXL row to the left GND track, and under the buck to the right one
    ('GND', [(37.4, 9.6), (38.2, 20.2), (38.2, 22.6), (29.8, 31.0)]), ('GND', [(17.1, 31.0), (11.58, 31.0), (9.08, 30.5)]),
    ('GND', [(38.2, 22.6), (40.1, 24.5), (63.0, 24.5), (69.0, 30.5), (70.92, 30.5)]),
]
MOUNT = [(5, 5), (75, 5), (5, 95), (75, 95)]
MOUNT_DRILL, MOUNT_KEEPOUT = 3.2, 3.0          # M3; keep copper 3 mm from the hole centre... plus clearance
SLOT = (44.6, 72.4, 55.0, 75.9)                # window under the ESP antenna end (x0, y0, x1, y1)
TOP_KEEPOUT = ['U1', 'U2', 'U3']               # no top-side copper under the modules

# ---------------------------------------------------------------- build pad list
pads = []                                      # dict(ref, num, name, x, y, size, drill, shape, net)
for ref, fp, (px, py), val, pinmap in PARTS:
    for p in FOOTPRINTS[fp]['pads']:
        net = pinmap.get(p['name'], pinmap.get(p['num']))
        pads.append(dict(ref=ref, num=p['num'], name=p['name'], x=px + p['x'], y=py + p['y'], size=p['size'],
                         drill=p['drill'], shape=p['shape'], net=net))
NETS = sorted({p['net'] for p in pads if p['net']}, key=lambda n: (n not in ('GND', '+12V', '+5V', '+3V3'), n))
NET_ID = {n: i + 1 for i, n in enumerate(NETS)}

def width(net): return TRACK.get(net, SIGNAL)

# ---------------------------------------------------------------- raster world
RES = 0.25
NX, NY = int(W / RES), int(H / RES)
XS = (np.arange(NX) + .5) * RES
YS = (np.arange(NY) + .5) * RES
EMPTY, BLOCK = -1, -2

def outside_mask():
    X, Y = np.meshgrid(XS, YS)
    m = (X < 0) | (X > W) | (Y < 0) | (Y > H)
    for cx, cy in [(CORNER, CORNER), (W - CORNER, CORNER), (CORNER, H - CORNER), (W - CORNER, H - CORNER)]:
        inx = (X < CORNER) if cx == CORNER else (X > W - CORNER)
        iny = (Y < CORNER) if cy == CORNER else (Y > H - CORNER)
        m |= inx & iny & ((X - cx) ** 2 + (Y - cy) ** 2 > CORNER ** 2)
    edge = m | (X < .01) | (X > W - .01) | (Y < .01) | (Y > H - .01)
    x0, y0, x1, y1 = SLOT
    edge |= (X > x0) & (X < x1) & (Y > y0) & (Y < y1)
    return edge

def disk(arr, x, y, r, val, only_empty=False):
    j0, j1 = max(int((x - r) / RES) - 1, 0), min(int((x + r) / RES) + 2, NX)
    i0, i1 = max(int((y - r) / RES) - 1, 0), min(int((y + r) / RES) + 2, NY)
    X, Y = np.meshgrid(XS[j0:j1], YS[i0:i1])
    m = (X - x) ** 2 + (Y - y) ** 2 <= r * r
    sub = arr[i0:i1, j0:j1]
    if only_empty: m &= sub == EMPTY
    sub[m] = val

def square(arr, x, y, half, val):
    j0, j1 = max(int((x - half) / RES), 0), min(int((x + half) / RES) + 1, NX)
    i0, i1 = max(int((y - half) / RES), 0), min(int((y + half) / RES) + 1, NY)
    X, Y = np.meshgrid(XS[j0:j1], YS[i0:i1])
    arr[i0:i1, j0:j1][(abs(X - x) <= half) & (abs(Y - y) <= half)] = val

def seg(arr, a, b, r, val):
    (ax, ay), (bx, by) = a, b
    j0, j1 = max(int((min(ax, bx) - r) / RES) - 1, 0), min(int((max(ax, bx) + r) / RES) + 2, NX)
    i0, i1 = max(int((min(ay, by) - r) / RES) - 1, 0), min(int((max(ay, by) + r) / RES) + 2, NY)
    X, Y = np.meshgrid(XS[j0:j1], YS[i0:i1])
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy or 1e-9
    t = np.clip(((X - ax) * dx + (Y - ay) * dy) / L2, 0, 1)
    m = (X - ax - t * dx) ** 2 + (Y - ay - t * dy) ** 2 <= r * r
    arr[i0:i1, j0:j1][m] = val

def paint_pad(arr, p, val):
    if p['shape'] == 'rect': square(arr, p['x'], p['y'], p['size'] / 2, val)
    else: disk(arr, p['x'], p['y'], p['size'] / 2, val)

def base_layers():
    """owner[0] = top (F.Cu), owner[1] = bottom (B.Cu)."""
    out = outside_mask()
    owner = [np.full((NY, NX), EMPTY, np.int16) for _ in range(2)]
    for L in (0, 1):
        owner[L][out] = BLOCK
        for mx, my in MOUNT: disk(owner[L], mx, my, MOUNT_KEEPOUT, BLOCK)
    for p in pads:                        # bottom: pad belongs to its net; top: nothing may touch it
        paint_pad(owner[1], p, NET_ID[p['net']] if p['net'] else BLOCK)
        paint_pad(owner[0], p, BLOCK)
    for ref, fp, (px, py), *_ in PARTS:
        if ref in TOP_KEEPOUT:
            x0, y0, x1, y1 = FOOTPRINTS[fp]['outline']
            j0, j1, i0, i1 = int((px + x0) / RES), int((px + x1) / RES) + 1, int((py + y0) / RES), int((py + y1) / RES) + 1
            sub = owner[0][max(i0, 0):i1, max(j0, 0):j1]
            sub[sub == EMPTY] = BLOCK
    return owner

# ---------------------------------------------------------------- router
STEP = 0.5
GX, GY = int(W / STEP) + 1, int(H / STEP) + 1
DIRS = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)]

def node_xy(ix, iy): return ix * STEP, iy * STEP
def raster_ij(x, y): return min(max(int(y / RES), 0), NY - 1), min(max(int(x / RES), 0), NX - 1)
GI = np.array([min(max(int(iy * STEP / RES), 0), NY - 1) for iy in range(GY)])
GJ = np.array([min(max(int(ix * STEP / RES), 0), NX - 1) for ix in range(GX)])

def free_map(owner, net, r):
    """True where a disk of radius r around the node touches nothing but empty board or this net."""
    other = (owner != EMPTY) & (owner != net)
    dist = ndimage.distance_transform_edt(~other) * RES
    return (dist[np.ix_(GI, GJ)] > r + .5 * RES)

class Router:
    def __init__(self):
        self.owner = base_layers()
        self.tracks, self.vias = [], []            # (layer, (x,y), (x,y), width, net) / ((x,y), net)

    def own_mask(self, net):
        return [self.owner[L] == net for L in (0, 1)]

    def components(self, net):
        """Label connected copper of a net over both layers (vias join them)."""
        nid = NET_ID[net]
        lab, offset = [], 0
        for L in (0, 1):
            l, n = ndimage.label(self.owner[L] == nid)
            l[l > 0] += offset; lab.append(l); offset += n
        parent = list(range(offset + 1))
        def find(a):
            while parent[a] != a: parent[a] = parent[parent[a]]; a = parent[a]
            return a
        for (x, y), vnet in self.vias:
            if vnet != nid: continue
            i, j = raster_ij(x, y)
            a, b = lab[0][i, j], lab[1][i, j]
            if a and b: parent[find(a)] = find(b)
        root = np.array([find(v) for v in range(offset + 1)], np.int32)
        return [root[l] for l in lab]

    def route(self, net, src_pad, tree_lab, tree_id, w):
        r = w / 2 + CLR
        free = [free_map(self.owner[L], NET_ID[net], r) for L in (0, 1)]
        vfree = free_map(self.owner[0], NET_ID[net], VIA_PAD / 2 + CLR) & free_map(self.owner[1], NET_ID[net], VIA_PAD / 2 + CLR)
        goal = [(tree_lab[L] == tree_id)[np.ix_(GI, GJ)] for L in (0, 1)]
        # heuristic: straight-line distance to the nearest goal node
        gd = ndimage.distance_transform_edt(~(goal[0] | goal[1])) * STEP
        start = []
        R = src_pad['size'] / 2 - .05
        for iy in range(max(int((src_pad['y'] - R) / STEP), 0), min(int((src_pad['y'] + R) / STEP) + 2, GY)):
            for ix in range(max(int((src_pad['x'] - R) / STEP), 0), min(int((src_pad['x'] + R) / STEP) + 2, GX)):
                x, y = node_xy(ix, iy)
                inside = (max(abs(x - src_pad['x']), abs(y - src_pad['y'])) <= R if src_pad['shape'] == 'rect'
                          else math.hypot(x - src_pad['x'], y - src_pad['y']) <= R)
                if inside and free[1][iy, ix]: start.append((1, iy, ix))
        if not start: return None
        best, prev, heap = {}, {}, []
        for s in start:
            best[s + (8,)] = 0.0
            heapq.heappush(heap, (gd[s[1], s[2]], 0.0, s + (8,)))
        end = None
        while heap:
            f, g, st = heapq.heappop(heap)
            if g > best.get(st, 1e18) + 1e-9: continue
            L, iy, ix, d = st
            if goal[L][iy, ix]: end = st; break
            fac = TOP_FACTOR if L == 0 else 1.0
            for k, (dx, dy) in enumerate(DIRS):
                nx, ny = ix + dx, iy + dy
                if not (0 <= nx < GX and 0 <= ny < GY) or not free[L][ny, nx]: continue
                if dx and dy and not (free[L][iy, nx] or free[L][ny, ix]): continue
                c = (1.4142 if dx and dy else 1.0) * STEP * fac
                if d != 8 and d != k: c += TURN_COST * (1 if (k - d) % 8 in (1, 7) else 3)
                ns, ng = (L, ny, nx, k), g + c
                if ng < best.get(ns, 1e18):
                    best[ns] = ng; prev[ns] = st
                    heapq.heappush(heap, (ng + gd[ny, nx], ng, ns))
            if vfree[iy, ix]:
                ns, ng = (1 - L, iy, ix, 8), g + VIA_COST
                if ng < best.get(ns, 1e18):
                    best[ns] = ng; prev[ns] = st
                    heapq.heappush(heap, (ng + gd[iy, ix], ng, ns))
        if end is None: return None
        path = [end]
        while path[-1] in prev: path.append(prev[path[-1]])
        return [(L, ix, iy) for L, iy, ix, _ in reversed(path)]

    def commit(self, net, path, w, src_pad):
        nid = NET_ID[net]
        pts = [(L, node_xy(ix, iy)) for L, ix, iy in path]
        # pad centre to first node, so the track visibly starts at the pad
        pts.insert(0, (1, (src_pad['x'], src_pad['y'])))
        runs, cur = [], [pts[0]]
        for a in pts[1:]:
            if a[0] != cur[-1][0]:
                runs.append(cur); self.vias.append((a[1], nid)); cur = [a]
            else: cur.append(a)
        runs.append(cur)
        for run in runs:
            L = run[0][0]
            xy = [p[1] for p in run]
            simple = [xy[0]]
            for i in range(1, len(xy) - 1):
                d1 = (xy[i][0] - simple[-1][0], xy[i][1] - simple[-1][1])
                d2 = (xy[i + 1][0] - xy[i][0], xy[i + 1][1] - xy[i][1])
                if abs(d1[0] * d2[1] - d1[1] * d2[0]) > 1e-9: simple.append(xy[i])
            simple.append(xy[-1])
            for a, b in zip(simple, simple[1:]):
                if math.dist(a, b) < 1e-6: continue
                self.tracks.append((L, a, b, w, nid)); seg(self.owner[L], a, b, w / 2, nid)
        for (x, y), vn in self.vias:
            if vn == nid:
                for L in (0, 1): disk(self.owner[L], x, y, VIA_PAD / 2, nid)

    def route_net(self, net):
        nid, w = NET_ID[net], width(net)
        npads = [p for p in pads if p['net'] == net]
        for _ in range(len(npads) * 2):
            lab = self.components(net)
            ids = [lab[1][raster_ij(p['x'], p['y'])] for p in npads]
            groups = sorted(set(ids))
            if len(groups) <= 1: return True
            # the biggest group is the tree; connect the nearest outside pad to it
            tree = max(groups, key=lambda g: ids.count(g))
            tree_pads = [p for p, i in zip(npads, ids) if i == tree]
            cands = sorted(((min(math.dist((p['x'], p['y']), (q['x'], q['y'])) for q in tree_pads), k)
                            for k, (p, i) in enumerate(zip(npads, ids)) if i != tree))
            done = False
            for _, k in cands[:3]:
                for ww in (w, max(SIGNAL, w * .6)):
                    path = self.route(net, npads[k], lab, tree, ww)
                    if path:
                        self.commit(net, path, ww, npads[k]); done = True; break
                if done: break
            if not done: return False
        return False

def route_all(order):
    r = Router()
    for net, pts in TRUNKS:
        w = width(net)
        for a, b in zip(pts, pts[1:]):
            r.tracks.append((1, a, b, w, NET_ID[net])); seg(r.owner[1], a, b, w / 2, NET_ID[net])
    failed = [n for n in order if not r.route_net(n)]
    return r, failed

# ---------------------------------------------------------------- checks
def nm(i):
    i = int(i)
    if i >= 200: p = pads[i - 200]; return f"{p['ref']}.{p['name']} (no net)"
    return NETS[i - 1]

def drc(router):
    """Clearance between nets on each layer (pads without a net count as their own net)."""
    fine = 0.1
    nx, ny = int(W / fine), int(H / fine)
    X, Y = np.meshgrid((np.arange(nx) + .5) * fine, (np.arange(ny) + .5) * fine)
    problems = []
    for L in (0, 1):
        layer = np.zeros((ny, nx), np.int16)
        def put(m, nid):
            clash = m & (layer > 0) & (layer != nid)
            if clash.any(): problems.append(f'L{L}: {nm(nid)} overlaps {nm(layer[clash][0])}')
            layer[m] = nid
        for k, p in enumerate(pads):
            pid = NET_ID[p['net']] if p['net'] else 200 + k
            if p['shape'] == 'rect': m = (abs(X - p['x']) <= p['size'] / 2) & (abs(Y - p['y']) <= p['size'] / 2)
            else: m = (X - p['x']) ** 2 + (Y - p['y']) ** 2 <= (p['size'] / 2) ** 2
            put(m, pid)
        for (x, y), nid in router.vias:
            put((X - x) ** 2 + (Y - y) ** 2 <= (VIA_PAD / 2) ** 2, nid)
        for tl, a, b, w, nid in router.tracks:
            if tl != L: continue
            dx, dy = b[0] - a[0], b[1] - a[1]; L2 = dx * dx + dy * dy
            t = np.clip(((X - a[0]) * dx + (Y - a[1]) * dy) / L2, 0, 1)
            put((X - a[0] - t * dx) ** 2 + (Y - a[1] - t * dy) ** 2 <= (w / 2) ** 2, nid)
        for nid in list(range(1, len(NETS) + 1)) + [200 + k for k, p in enumerate(pads) if not p['net']]:
            m = layer == nid
            if not m.any(): continue
            d = ndimage.distance_transform_edt(~m) * fine
            close = (layer > 0) & (layer != nid) & (d < CLR - 2 * fine)
            if close.any():
                yx = np.argwhere(close)[0]
                problems.append(f'L{"FB"[L]}: {nm(nid)} within {d[close].min():.2f} mm of {nm(layer[tuple(yx)])} near ({yx[1]*fine:.1f}, {yx[0]*fine:.1f})')
    return problems

# ---------------------------------------------------------------- KiCad writers
def uid(): return str(uuid.uuid4())
def q(s): return '"' + str(s).replace('"', '\\"') + '"'
def K(x, y): return f'{x + OFF[0]:.4f} {y + OFF[1]:.4f}'

def fp_text(ref, fp, val, at=None, absolute=True):
    """Footprint s-expression. absolute=False gives a library .kicad_mod."""
    d = FOOTPRINTS[fp]; x0, y0, x1, y1 = d['outline']
    out = [f'(footprint {q(("" if not absolute else NAME + ":") + fp)}']
    if absolute: out += ['  (layer "F.Cu")', f'  (uuid {q(uid())})', f'  (at {K(*at)})']
    else: out += ['  (version 20240108)', '  (generator "pcbnew")', '  (generator_version "8.0")', '  (layer "F.Cu")']
    out += [f'  (descr {q(d["descr"])})',
            f'  (property "Reference" {q(ref)} (at {(x0+x1)/2:.3f} {y0 - 1.2:.3f} 0) (layer "F.Fab") (uuid {q(uid())}) (effects (font (size 1 1) (thickness 0.15))))',
            f'  (property "Value" {q(val)} (at {(x0+x1)/2:.3f} {y1 + 1.2:.3f} 0) (layer "F.Fab") (uuid {q(uid())}) (effects (font (size 1 1) (thickness 0.15))))',
            '  (attr through_hole)',
            f'  (fp_rect (start {x0} {y0}) (end {x1} {y1}) (stroke (width 0.1) (type solid)) (fill none) (layer "F.Fab") (uuid {q(uid())}))',
            f'  (fp_rect (start {x0 - .25} {y0 - .25}) (end {x1 + .25} {y1 + .25}) (stroke (width 0.05) (type solid)) (fill none) (layer "F.CrtYd") (uuid {q(uid())}))']
    for p in d['pads']:
        netpart = ''
        if absolute:
            net = next(pp['net'] for pp in pads if pp['ref'] == ref and pp['num'] == p['num'])
            if net: netpart = f' (net {NET_ID[net]} {q(net)})'
        out.append(f'  (pad {q(p["num"])} thru_hole {p["shape"]} (at {p["x"]:.4f} {p["y"]:.4f}) (size {p["size"]} {p["size"]}) '
                   f'(drill {p["drill"]}) (layers "*.Cu" "*.Mask") (remove_unused_layers no){netpart} '
                   f'(pinfunction {q(p["name"])}) (pintype "passive") (uuid {q(uid())}))')
    out.append(')')
    return '\n'.join(out)

def write_pcb(router, path):
    L = ['(kicad_pcb', '(version 20240108)', '(generator "pcbnew")', '(generator_version "8.0")',
         '(general (thickness 1.6) (legacy_teardrops no))', '(paper "A4")',
         '(layers (0 "F.Cu" signal) (31 "B.Cu" signal) (34 "B.Paste" user) (35 "F.Paste" user) (36 "B.SilkS" user "B.Silkscreen") '
         '(37 "F.SilkS" user "F.Silkscreen") (38 "B.Mask" user) (39 "F.Mask" user) (40 "Dwgs.User" user "User.Drawings") '
         '(41 "Cmts.User" user "User.Comments") (44 "Edge.Cuts" user) (45 "Margin" user) (46 "B.CrtYd" user "B.Courtyard") '
         '(47 "F.CrtYd" user "F.Courtyard") (48 "B.Fab" user) (49 "F.Fab" user))',
         f'(setup (pad_to_mask_clearance 0) (allow_soldermask_bridges_in_footprints no) (aux_axis_origin {K(0, H)}) (grid_origin {K(0, 0)}))',
         '(net 0 "")'] + [f'(net {i} {q(n)})' for n, i in NET_ID.items()]
    for ref, fp, at, val, _ in PARTS: L.append(fp_text(ref, fp, val, at))
    for mx, my in MOUNT:
        L.append(f'(footprint "{NAME}:MountingHole_M3" (layer "F.Cu") (uuid {q(uid())}) (at {K(mx, my)}) '
                 f'(property "Reference" "H" (at 0 -3.5 0) (layer "F.Fab") (uuid {q(uid())}) (effects (font (size 1 1) (thickness 0.15)) hide)) '
                 f'(property "Value" "M3" (at 0 3.5 0) (layer "F.Fab") (uuid {q(uid())}) (effects (font (size 1 1) (thickness 0.15)) hide)) '
                 f'(attr exclude_from_pos_files exclude_from_bom) '
                 f'(pad "" np_thru_hole circle (at 0 0) (size {MOUNT_DRILL} {MOUNT_DRILL}) (drill {MOUNT_DRILL}) (layers "*.Cu" "*.Mask") (uuid {q(uid())})))')
    # outline with rounded corners, and the antenna window
    c = CORNER
    lines = [((c, 0), (W - c, 0)), ((W, c), (W, H - c)), ((W - c, H), (c, H)), ((0, H - c), (0, c))]
    for a, b in lines:
        L.append(f'(gr_line (start {K(*a)}) (end {K(*b)}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid {q(uid())}))')
    s = c * (1 - 1 / math.sqrt(2))
    for st, mid, en in [((0, c), (s, s), (c, 0)), ((W - c, 0), (W - s, s), (W, c)), ((W, H - c), (W - s, H - s), (W - c, H)), ((c, H), (s, H - s), (0, H - c))]:
        L.append(f'(gr_arc (start {K(*st)}) (mid {K(*mid)}) (end {K(*en)}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid {q(uid())}))')
    x0, y0, x1, y1 = SLOT
    L.append(f'(gr_rect (start {K(x0, y0)}) (end {K(x1, y1)}) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts") (uuid {q(uid())}))')
    for tl, a, b, w, nid in router.tracks:
        L.append(f'(segment (start {K(*a)}) (end {K(*b)}) (width {w}) (layer {q("F.Cu" if tl == 0 else "B.Cu")}) (net {nid}) (uuid {q(uid())}))')
    for (x, y), nid in router.vias:
        L.append(f'(via (at {K(x, y)}) (size {VIA_PAD}) (drill {VIA_DRILL}) (layers "F.Cu" "B.Cu") (net {nid}) (uuid {q(uid())}))')
    L.append(')')
    path.write_text('\n'.join(L) + '\n')

def write_library(folder):
    folder.mkdir(exist_ok=True)
    for old in folder.glob('*.kicad_mod'): old.unlink()
    for fp in FOOTPRINTS:
        (folder / f'{fp}.kicad_mod').write_text(fp_text('REF**', fp, fp, absolute=False) + '\n')
    (folder / 'MountingHole_M3.kicad_mod').write_text(
        f'(footprint "MountingHole_M3" (version 20240108) (generator "pcbnew") (generator_version "8.0") (layer "F.Cu") '
        f'(property "Reference" "H**" (at 0 -3.5 0) (layer "F.Fab") (uuid {q(uid())}) (effects (font (size 1 1) (thickness 0.15)))) '
        f'(property "Value" "M3" (at 0 3.5 0) (layer "F.Fab") (uuid {q(uid())}) (effects (font (size 1 1) (thickness 0.15)))) '
        f'(attr exclude_from_pos_files exclude_from_bom) '
        f'(pad "" np_thru_hole circle (at 0 0) (size {MOUNT_DRILL} {MOUNT_DRILL}) (drill {MOUNT_DRILL}) (layers "*.Cu" "*.Mask") (uuid {q(uid())})))\n')

def write_schematic(path):
    """One box per part, pins down the left side, a net label on each pin end."""
    sch_uuid = uid()
    F = '(effects (font (size 1.27 1.27)))'
    Fh = '(effects (font (size 1.27 1.27)) hide)'
    libs, body = [], []
    placed = {}
    col_x, y_cur, col = [40.0, 115.0, 190.0, 265.0], 30.0, 0
    for ref, fp, at, val, pinmap in PARTS:
        pl = FOOTPRINTS[fp]['pads']
        n = len(pl); hgt = (n + 1) * 2.54
        if y_cur + hgt > 185: col += 1; y_cur = 30.0
        placed[ref] = (col_x[col], y_cur, n)
        y_cur += hgt + 10.16
    for ref, fp, at, val, pinmap in PARTS:
        pl = FOOTPRINTS[fp]['pads']; n = len(pl)
        sym = f'{NAME}:{fp}'
        if not any(s.startswith(f'(symbol {q(sym)}') for s in libs):
            top = 2.54; bot = -n * 2.54
            pins = '\n'.join(f'      (pin passive line (at -7.62 {-(i + 1) * 2.54:.2f} 0) (length 2.54) (name {q(p["name"])} {F}) (number {q(p["num"])} {F}))'
                             for i, p in enumerate(pl))
            libs.append(f'  (symbol {q(sym)} (pin_names (offset 1.016)) (exclude_from_sim no) (in_bom yes) (on_board yes)\n'
                        f'    (property "Reference" "U" (at 0 {top + 1.27:.2f} 0) {F})\n'
                        f'    (property "Value" {q(fp)} (at 0 {bot - 1.27:.2f} 0) {F})\n'
                        f'    (property "Footprint" "" (at 0 0 0) {Fh})\n    (property "Datasheet" "" (at 0 0 0) {Fh})\n'
                        f'    (property "Description" {q(FOOTPRINTS[fp]["descr"])} (at 0 0 0) {Fh})\n'
                        f'    (symbol {q(fp + "_0_1")} (rectangle (start -5.08 {top:.2f}) (end 7.62 {bot:.2f}) (stroke (width 0.254) (type default)) (fill (type background))))\n'
                        f'    (symbol {q(fp + "_1_1")}\n{pins}\n    )\n  )')
        X, Y, _ = placed[ref]
        props = (f'    (property "Reference" {q(ref)} (at {X:.2f} {Y - 3.81:.2f} 0) {F})\n'
                 f'    (property "Value" {q(val)} (at {X + 1.27:.2f} {Y + (n + 1) * 2.54 + 1.27:.2f} 0) {F})\n'
                 f'    (property "Footprint" {q(NAME + ":" + fp)} (at {X:.2f} {Y:.2f} 0) {Fh})\n'
                 f'    (property "Datasheet" "" (at {X:.2f} {Y:.2f} 0) {Fh})\n')
        pinu = '\n'.join(f'    (pin {q(p["num"])} (uuid {q(uid())}))' for p in pl)
        body.append(f'  (symbol (lib_id {q(sym)}) (at {X:.2f} {Y:.2f} 0) (unit 1) (exclude_from_sim no) (in_bom yes) (on_board yes) (dnp no) (uuid {q(uid())})\n'
                    f'{props}{pinu}\n    (instances (project {q(NAME)} (path {q("/" + sch_uuid)} (reference {q(ref)}) (unit 1))))\n  )')
        for i, p in enumerate(pl):
            px, py = X - 7.62, Y + (i + 1) * 2.54
            net = pinmap.get(p['name'], pinmap.get(p['num']))
            if net:
                body.append(f'  (label {q(net)} (at {px:.2f} {py:.2f} 180) (fields_autoplaced yes) (effects (font (size 1.27 1.27)) (justify right bottom)) (uuid {q(uid())}))')
            else:
                body.append(f'  (no_connect (at {px:.2f} {py:.2f}) (uuid {q(uid())}))')
    notes = ('ARACHNE-18 control board rev 5. ESP32-S3 SuperMini is powered over USB from the Pi; its 5V pin is not connected. '
             'Servo bus: IO2 through R1 (560 ohm) to all six ports (one-wire, 1 Mbaud). ADXL345 on I2C (SDA IO8, SCL IO9, address 0x53), INT1 on IO10. '
             'Battery voltage on IO1 through R2/R3 (12 V -> about 2.2 V). Set the LM2596 to 5.1 V before connecting the Pi.')
    text = (f'(kicad_sch (version 20231120) (generator "eeschema") (generator_version "8.0")\n  (uuid {q(sch_uuid)})\n  (paper "A3")\n'
            f'  (title_block (title "ARACHNE-18 control board") (rev "5"))\n  (lib_symbols\n' + '\n'.join(libs) + '\n  )\n'
            f'  (text {q(notes)} (exclude_from_sim no) (at 40 15 0) (effects (font (size 1.5 1.5)) (justify left bottom)) (uuid {q(uid())}))\n'
            + '\n'.join(body) + '\n  (sheet_instances (path "/" (page "1")))\n)\n')
    path.write_text(text)

def write_project(folder):
    (folder / f'{NAME}.kicad_pro').write_text(json.dumps({
        'meta': {'filename': f'{NAME}.kicad_pro', 'version': 1},
        'board': {'design_settings': {'rules': {'min_clearance': CLR, 'min_track_width': SIGNAL, 'min_copper_edge_clearance': EDGE_CLR}}},
    }, indent=2) + '\n')
    (folder / 'fp-lib-table').write_text(f'(fp_lib_table\n  (version 7)\n  (lib (name "{NAME}")(type "KiCad")(uri "${{KIPRJMOD}}/{NAME}.pretty")(options "")(descr "Footprints for this board"))\n)\n')

# ---------------------------------------------------------------- Gerber + drill (for the Makera)
def gerber(path, layer, router):
    ap, lines = {}, []
    def aperture(kind, size):
        key = (kind, round(size, 3))
        if key not in ap: ap[key] = 10 + len(ap)
        return ap[key]
    def c(v): return f'{int(round(v * 1e6))}'
    ops = []
    if layer in (0, 1):
        for p in pads:
            ops.append(('flash', aperture('R' if p['shape'] == 'rect' else 'C', p['size']), p['x'], p['y']))
        for (x, y), _ in router.vias: ops.append(('flash', aperture('C', VIA_PAD), x, y))
        for tl, a, b, w, _ in router.tracks:
            if tl == layer: ops.append(('line', aperture('C', w), a, b))
    else:                                            # Edge.Cuts
        a0 = aperture('C', 0.1)
        cc = CORNER
        ops.append(('outline', a0))
    out = ['%TF.GenerationSoftware,ARACHNE-18,build_board.py,1*%',
           f'%TF.FileFunction,{"Copper,L1,Top" if layer == 0 else "Copper,L2,Bot" if layer == 1 else "Profile,NP"}*%',
           '%FSLAX46Y46*%', '%MOMM*%', '%LPD*%']
    for (kind, size), d in sorted(ap.items(), key=lambda kv: kv[1]):
        out.append(f'%ADD{d}{"R" if kind == "R" else "C"},{size:.4f}{"X" + format(size, ".4f") if kind == "R" else ""}*%')
    cur = None
    for op in ops:
        if op[0] == 'outline':
            out.append(f'D{op[1]}*'); cc = CORNER
            # Gerber Y goes up: flip y
            def P(x, y): return f'X{c(x)}Y{c(H - y)}'
            out += ['G75*', f'{P(cc, 0)}D02*', f'G01*', f'{P(W - cc, 0)}D01*',
                    f'G02*', f'{P(W, cc)}I0J{c(-cc)}D01*', 'G01*', f'{P(W, H - cc)}D01*',
                    'G02*', f'{P(W - cc, H)}I{c(-cc)}J0D01*', 'G01*', f'{P(cc, H)}D01*',
                    'G02*', f'{P(0, H - cc)}I0J{c(cc)}D01*', 'G01*', f'{P(0, cc)}D01*',
                    'G02*', f'{P(cc, 0)}I{c(cc)}J0D01*', 'G01*']
            x0, y0, x1, y1 = SLOT
            out += [f'{P(x0, y0)}D02*', f'{P(x1, y0)}D01*', f'{P(x1, y1)}D01*', f'{P(x0, y1)}D01*', f'{P(x0, y0)}D01*']
            continue
        if op[1] != cur: out.append(f'D{op[1]}*'); cur = op[1]
        if op[0] == 'flash': out.append(f'X{c(op[2])}Y{c(H - op[3])}D03*')
        else:
            (ax, ay), (bx, by) = op[2], op[3]
            out += [f'X{c(ax)}Y{c(H - ay)}D02*', f'X{c(bx)}Y{c(H - by)}D01*']
    out.append('M02*')
    path.write_text('\n'.join(out) + '\n')

def drill(path, holes, plated):
    tools = sorted({d for d, *_ in holes})
    out = ['M48', '; ARACHNE-18 control board, ' + ('plated/copper holes and pin vias' if plated else 'mounting holes (no copper)'),
           f'; FILE_FORMAT=4:3', 'METRIC,TZ', 'FMAT,2']
    out += [f'T{i + 1}C{d:.3f}' for i, d in enumerate(tools)] + ['%', 'G90', 'G05']
    for i, d in enumerate(tools):
        out.append(f'T{i + 1}')
        out += [f'X{x:.3f}Y{H - y:.3f}' for dd, x, y in holes if dd == d]
    out.append('M30')
    path.write_text('\n'.join(out) + '\n')

def preview(router, path, title):
    import matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle, FancyBboxPatch
    fig, axes = plt.subplots(1, 2, figsize=(13, 8.6))
    for ax, L, name in [(axes[0], 0, 'Top (component side): jumpers only'), (axes[1], 1, 'Bottom (solder side), seen from the top')]:
        ax.add_patch(FancyBboxPatch((0, 0), W, H, boxstyle=f'round,pad=0,rounding_size={CORNER}', fc='#c98a5a', ec='k', lw=1))
        x0, y0, x1, y1 = SLOT; ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc='white', ec='k', lw=.6))
        for ref, fp, (px, py), val, _ in PARTS:
            ox0, oy0, ox1, oy1 = FOOTPRINTS[fp]['outline']
            ax.add_patch(Rectangle((px + ox0, py + oy0), ox1 - ox0, oy1 - oy0, fill=False, ec='#3355aa' if L == 0 else '#00000033', lw=.8, ls='--'))
            if L == 0: ax.text(px + (ox0 + ox1) / 2, py + oy0 - .8, f'{ref} {val}', ha='center', va='bottom', fontsize=6, color='#223')
        for tl, a, b, w, nid in router.tracks:
            if tl == L: ax.plot([a[0], b[0]], [a[1], b[1]], color='#e8b04a' if L else '#d9534f', lw=w * 2.9, solid_capstyle='round', zorder=3)
        for p in pads:
            sh = (Rectangle((p['x'] - p['size'] / 2, p['y'] - p['size'] / 2), p['size'], p['size']) if p['shape'] == 'rect'
                  else Circle((p['x'], p['y']), p['size'] / 2))
            sh.set(fc='#e8b04a', ec='#8a5a2a', lw=.5, zorder=4); ax.add_patch(sh)
            ax.add_patch(Circle((p['x'], p['y']), p['drill'] / 2, fc='white', zorder=5))
        for (x, y), _ in router.vias:
            ax.add_patch(Circle((x, y), VIA_PAD / 2, fc='#d9534f', ec='k', lw=.5, zorder=4)); ax.add_patch(Circle((x, y), VIA_DRILL / 2, fc='white', zorder=5))
        for mx, my in MOUNT: ax.add_patch(Circle((mx, my), MOUNT_DRILL / 2, fc='white', ec='k', zorder=5))
        ax.set_xlim(-2, W + 2); ax.set_ylim(H + 6, -3); ax.set_aspect('equal'); ax.set_title(name, fontsize=10); ax.axis('off')
    fig.suptitle(title, fontsize=12)
    fig.tight_layout(); fig.savefig(path, dpi=130); plt.close(fig)

# ---------------------------------------------------------------- main
def main():
    import itertools, random
    base = ['GND', '+12V', 'BUS', '+5V', 'VBAT', 'BUS_IO', 'IO7', 'IO6', 'IO5', 'IO4', 'SCL', 'SDA', 'ADXL_INT', 'SENS1', 'SENS2', 'SENS3', '+3V3']
    assert set(base) == set(NETS), set(NETS) ^ set(base)
    best = None
    rng = random.Random(1)
    order = base[:]
    for attempt in range(12):
        r, failed = route_all(order)
        score = (len(failed), len(r.vias), sum(math.dist(a, b) for *_, a, b, w, n in [(t[0], t[1], t[2], t[3], t[4]) for t in r.tracks]))
        print(f'attempt {attempt}: failed {failed}, vias {len(r.vias)}')
        if best is None or score < best[0]: best = (score, r, failed)
        if not failed and not r.vias: break
        order = [n for n in order if n not in failed] + failed if attempt % 2 == 0 else [n for n in failed] + [n for n in order if n not in failed]
    _, r, failed = best
    problems = drc(r)
    print('DRC:', 'clean' if not problems else problems[:10])
    if failed: print('UNROUTED:', failed)
    fab = HERE / 'fab'; fab.mkdir(exist_ok=True)
    write_pcb(r, HERE / f'{NAME}.kicad_pcb')
    write_schematic(HERE / f'{NAME}.kicad_sch')
    write_project(HERE)
    for old in fab.glob('route_report.json'): old.unlink()
    write_library(HERE / f'{NAME}.pretty')
    gerber(fab / f'{NAME}-F_Cu.gbr', 0, r)
    gerber(fab / f'{NAME}-B_Cu.gbr', 1, r)
    gerber(fab / f'{NAME}-Edge_Cuts.gbr', 2, r)
    holes = [(p['drill'], p['x'], p['y']) for p in pads] + [(VIA_DRILL, x, y) for (x, y), _ in r.vias]
    drill(fab / f'{NAME}-PTH.drl', holes, True)
    drill(fab / f'{NAME}-NPTH.drl', [(MOUNT_DRILL, x, y) for x, y in MOUNT], False)
    preview(r, fab / f'{NAME}-preview.png', f'ARACHNE-18 control board rev 5: {len(r.vias)} pin vias, {sum(1 for t in r.tracks if t[0] == 0)} top-side segments')
    return r, failed, problems

if __name__ == '__main__':
    main()
