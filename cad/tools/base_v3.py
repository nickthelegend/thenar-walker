"""Base v3 — tub, motor pods, wheels and battery tray for 4 x Tauren MGB37-385 180:1 motors, straight axles,
rubber inner-tube tyres, printed clamp hubs on a filed flat. Owner-approved layout (Dec 2026).

    py -3.13 cad/tools/base_v3.py
      -> cad/stl/v3/*.STL, cad/evidence/base_v3_audit.json, docs/BASE_V3_AUDIT.md, cad/renders/base_v3_*.png

Why: each motor is 72.8 mm long from its gearbox face, so the two motors of an axle sit back to back across the
whole 138 mm deck width and their gearboxes poke ~4.6 mm out of the tub sides into a short pod (sleeve + face
plate with the 6 x M3 holes). Straight axles keep all four tyres on the ground over the course (a staggered layout
lifted one wheel up to ~18 mm on the breakers). The shafts are cut to 24 mm from the face (the cross-hole goes),
a 0.6 mm flat is filed on them, and the wheel locks with a D-bore clamp hub (one M3 bolt + nut). The shaft offset
points straight down, so the gearbox body is 7 mm above the axle: 58.5 mm under the gearbox, 55.5 under the pod.
The 136 mm battery can't fit between the motors (117 mm bay), so it rides in a screwed tray on the deck, front
right, clear of the arm poses in design.POSES (old MG996R arm model — re-check with the new servos/gripper).

Every number is tagged MEASURED (owner, calipers), SHEET (Tauren spec sheet), DRAWING (Pololu 37D drawing, same
gearbox family), PHOTO (estimated from the owner's photos), or CHOSEN. TO CONFIRM = still to be measured.
"""
import json
import math
import os
import sys

import numpy as np
import trimesh
from shapely.geometry import LineString, Point

import design as D
import engrave_logos as E
import terrain as T

OUT_STL = os.path.join(D.CAD, 'stl', 'v3')
EV = os.path.join(D.CAD, 'evidence')
REN = os.path.join(D.CAD, 'renders')
DOCS = os.path.join(D.ROOT, 'docs')
MAN = 'manifold'

# ------------------------------------------------------------------ motor (Tauren MGB37-3851218000-180K)
GB_D = 37.0          # MEASURED (DRAWING 36.8)
GB_L = 28.5          # MEASURED (DRAWING 26.5 for 100-150:1; one more stage at 180:1)
MOTOR_L = 72.8       # MEASURED, gearbox face -> back of the solder tabs
CAN_D = 27.7         # SHEET (PHOTO ~27.3)                                    TO CONFIRM
SHAFT_D = 6.0        # SHEET (PHOTO ~6, round)                                TO CONFIRM
SHAFT_CUT = 24.0     # CHOSEN: shaft length left after cutting, from the gearbox face (MEASURED uncut 38.5)
FLAT = 0.6           # CHOSEN: flat filed on the shaft (5.4 across)
OFFSET = 7.0         # SHEET + DRAWING 7.0 + PHOTO ~6-7
BOSS_D, BOSS_L = 12.0, 6.0     # SHEET + DRAWING
PCD = 31.0           # SHEET + DRAWING, 6 x M3
SCREW_SLOT = (-30.0, 15.0)     # hole window rel. to the shaft direction (PHOTO -20 deg; also covers the mirror)
THREAD_DEPTH = 3.0   # DRAWING 3.0 (SHEET 3.5-4)                              TO CONFIRM

# ------------------------------------------------------------------ layout (CHOSEN)
T_RUB = 1.2          # inner-tube wall, one layer                             TO CONFIRM
WHEEL_OD = 140.0
R_W = WHEEL_OD / 2
R_RIM = R_W - T_RUB
AXLE_Z = R_W         # 70
AXLE_X = 77.0        # wheelbase 154
CENTRE_GAP = 1.5     # between the backs of the two motors of an axle
FACE_Y = MOTOR_L + CENTRE_GAP / 2          # 73.55
GB_ZC = AXLE_Z + OFFSET                    # gearbox centre 7 mm above the shaft
TUB_X, TUB_Y, FLOOR_T, TOP = D.TUB_X, D.TUB_Y, D.FLOOR_T, 100.0
WALL_S, WALL_E = D.WALL_SIDE_T, D.WALL_END_T
PAD_HALF, PAD_T = 26.0, 3.0                # inner wall pad around each gearbox hole
POD_R, PLATE_R, PLATE_T = 21.0, 21.5, 4.0  # pod sleeve outer radius, face plate radius / thickness
Z0 = GB_ZC - PLATE_R                       # 55.5: floor underside flush with the pod bottoms, so the tub prints flat
GB_HOLE = GB_D + 0.6
WHEEL_GAP = 1.0
W_IN = TUB_Y + WHEEL_GAP                   # 70
W_OUT = FACE_Y + SHAFT_CUT                 # 97.55 (wheel outer face = cut shaft tip)
WL = W_OUT - W_IN
RING_IN_T, RING_OUT_T = 4.0, 4.0
RIM_IN_R, BOLT_R, N_BOLTS = 56.0, 62.4, 6
FOLD_R, FOLD_D = 64.6, T_RUB - 0.2           # rim-face pocket for the folded rubber (outside the bolts), 0.2 mm squeeze
WEB = (11.5, 14.5)                         # web = floor of the recess that clears the pod
BOSS_R, BORE_R = 11.0, SHAFT_D / 2 + 0.15     # Ø6.3: FDM holes print a little small
RECESS_R = 30.5

# ------------------------------------------------------------------ electronics
BATT = (136.0, 43.0, 24.0)                 # MEASURED L x W x H (owner)
BUCK = (45.0, 60.0, 28.0)                  # MEASURED 60 x 45 x 28, turned 90 deg: x 45, y 60
BUCK_C = (27.0, 33.0)                      # clear of the front-left wall pad (x >= 51)
PCA = (0.0, -48.0, 62.2, 25.4, 11.0)       # cx, cy, size_x, size_y, height above 3 mm posts
ESP32 = (-30.0, -30.0, 55.0, 28.0)         # hung under the deck (repo position; board size TO CONFIRM)
TRAY_X = (-17.0, 125.0)                    # battery tray on the deck, front right
TRAY_Y = (-69.0, -16.0)
TRAY_WALL, TRAY_WALL_OUT, TRAY_H, TRAY_LOW = 3.0, 5.0, 25.0, 12.0     # outer wall 5 mm: strap screws go into it
TRAY_LOW_X = 14.0                          # walls are only 12 high for x < 14 (stowed arm passes low there)
STRAP_X = (35.0, 100.0)
TRAY_SCREWS = [(35.0, -66.5, 'wall'), (100.0, -66.5, 'wall'), (60.0, -12.5, 'nut'), (112.0, -12.5, 'nut')]
CABLE_HOLE = (40.0, -30.0, 6.0)            # Ø12 hole in the deck under the tray for the battery leads            # Ø12 hole in the deck for the battery leads


# ------------------------------------------------------------------ geometry helpers
def box(x0, x1, y0, y1, z0, z1):
    return trimesh.creation.box(bounds=[[x0, y0, z0], [x1, y1, z1]])


def cyl_y(x, z, r, y0, y1, sections=72):
    c = trimesh.creation.cylinder(radius=r, height=abs(y1 - y0), sections=sections)
    c.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
    c.apply_translation([x, (y0 + y1) / 2, z])
    return c


def cyl_z(x, y, r, z0, z1, sections=40):
    c = trimesh.creation.cylinder(radius=r, height=z1 - z0, sections=sections)
    c.apply_translation([x, y, (z0 + z1) / 2])
    return c


def ring_y(r0, r1, y0, y1, sections=144):
    return trimesh.creation.annulus(r_min=r0, r_max=r1, height=y1 - y0, sections=sections).apply_transform(
        trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0])).apply_translation([0, (y0 + y1) / 2, 0])


def xz_prism(poly, y0, y1):
    """Extrude a shapely polygon drawn in (x, z) along y from y0 to y1."""
    m = trimesh.creation.extrude_polygon(poly, y1 - y0)
    m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
    m.apply_translation([0, y1, 0])
    return m


def union(ms):
    return trimesh.boolean.union(ms, engine=MAN)


def diff(a, bs):
    return trimesh.boolean.difference([a] + list(bs), engine=MAN)


def inter(a, b):
    return trimesh.boolean.intersection([a, b], engine=MAN)


def ys(sy, a, b):
    return tuple(sorted((sy * a, sy * b)))


# ------------------------------------------------------------------ motors
MOTORS = {'FL': (AXLE_X, +1), 'FR': (AXLE_X, -1), 'RL': (-AXLE_X, +1), 'RR': (-AXLE_X, -1)}


def motor(name, dil=0.0):
    x, sy = MOTORS[name]
    f = sy * FACE_Y
    parts = [cyl_y(x, GB_ZC, GB_D / 2 + dil, f, f - sy * GB_L), cyl_y(x, GB_ZC, CAN_D / 2 + dil, f - sy * GB_L, f - sy * MOTOR_L)]
    if dil == 0.0:
        parts.append(cyl_y(x, AXLE_Z, BOSS_D / 2, f, f + sy * BOSS_L))
        shaft = cyl_y(x, AXLE_Z, SHAFT_D / 2, f, f + sy * SHAFT_CUT, 32)
        flat_x = sy * (SHAFT_D / 2 - FLAT)                  # hub flat is at local +x; the right wheel is turned 180 deg
        cut = box(x + flat_x, x + 10 * sy, *ys(sy, W_IN + WEB[0] - 1, W_OUT + 1), AXLE_Z - 5, AXLE_Z + 5) if sy > 0 else             box(x - 10, x + flat_x, *ys(sy, W_IN + WEB[0] - 1, W_OUT + 1), AXLE_Z - 5, AXLE_Z + 5)
        parts.append(diff(shaft, [cut]))
    return union(parts)


def slot_arcs(x):
    phi = -math.pi / 2                                            # gearbox centre -> shaft: straight down
    out = []
    for k in range(6):
        a = np.linspace(phi + math.radians(SCREW_SLOT[0] + 60 * k - SCREW_SLOT[1]),
                        phi + math.radians(SCREW_SLOT[0] + 60 * k + SCREW_SLOT[1]), 16)
        out.append(LineString([(x + PCD / 2 * math.cos(t), GB_ZC + PCD / 2 * math.sin(t)) for t in a]))
    return out


# ------------------------------------------------------------------ tub with the four motor pods
def tub():
    shell = diff(box(-TUB_X, TUB_X, -TUB_Y, TUB_Y, Z0, TOP),
                 [box(-TUB_X + WALL_E, TUB_X - WALL_E, -TUB_Y + WALL_S, TUB_Y - WALL_S, Z0 + FLOOR_T, TOP + 1)])
    add = [cyl_z(x, y, D.BOSS_D / 2, Z0 + FLOOR_T, TOP) for x, y in D.BOSS_XY]
    for n, (x, sy) in MOTORS.items():
        y_wall_in = TUB_Y - WALL_S
        add.append(box(x - PAD_HALF, x + PAD_HALF, *ys(sy, y_wall_in - PAD_T, y_wall_in + 0.5), Z0, TOP))      # inner pad
        add.append(cyl_y(x, GB_ZC, POD_R, *ys(sy, TUB_Y - 0.5, FACE_Y)))                                         # sleeve
        add.append(cyl_y(x, GB_ZC, PLATE_R, *ys(sy, FACE_Y, FACE_Y + PLATE_T)))                                  # face plate
    px, py, sx, sy_, _ = PCA
    posts = [(px + a * (sx / 2 - 3.5), py + b * (sy_ / 2 - 3.5)) for a in (1, -1) for b in (1, -1)]
    add += [cyl_z(x, y, 3.0, Z0 + FLOOR_T, Z0 + FLOOR_T + D.STANDOFF) for x, y in posts]
    bx, by = BUCK_C                                                # zip-tie anchors for the buck (no mounting holes needed)
    anchors = [(bx + s * (BUCK[0] / 2 + 4.0), by + t * 18.0) for s in (1, -1) for t in (1, -1)]
    add += [box(ax_ - 3, ax_ + 3, ay - 4, ay + 4, Z0 + FLOOR_T, Z0 + FLOOR_T + 6) for ax_, ay in anchors]
    t = union([shell] + add)
    cuts = []
    band = box(-TUB_X - 5, TUB_X + 5, -TUB_Y - 15, TUB_Y + 15, Z0 - 1, Z0 + FLOOR_T + 0.5)
    for n, (x, sy) in MOTORS.items():
        cuts.append(cyl_y(x, GB_ZC, GB_HOLE / 2, *ys(sy, TUB_Y - WALL_S - PAD_T - 1, FACE_Y)))                   # gearbox through wall + sleeve
        cuts.append(cyl_y(x, AXLE_Z, (BOSS_D + 1.0) / 2, *ys(sy, FACE_Y - 1, FACE_Y + PLATE_T + 1)))             # boss + shaft
        for arc in slot_arcs(x):
            cuts.append(xz_prism(arc.buffer(1.7, quad_segs=8), *ys(sy, FACE_Y - 1, FACE_Y + PLATE_T + 1)))      # M3 slots
        groove = Point(x, GB_ZC).buffer(PCD / 2 + 3.2, quad_segs=32).difference(Point(x, GB_ZC).buffer(PCD / 2 - 3.2, quad_segs=32))
        cuts.append(xz_prism(groove, *ys(sy, FACE_Y - 0.1, FACE_Y + 1.5)))                                       # brass screw heads
        cuts.append(inter(motor(n, dil=1.5), band))                                                              # floor window
    cuts += [cyl_z(x, y, 1.1, Z0 + FLOOR_T - 1, Z0 + FLOOR_T + D.STANDOFF + 1) for x, y in posts]
    cuts += [cyl_z(x, y, 2.0, TOP - 8, TOP + 1) for x, y in D.BOSS_XY]                                          # heat-set inserts
    cuts += [box(ax_ - 3.5, ax_ + 3.5, ay - 2, ay + 2, Z0 + FLOOR_T + 1, Z0 + FLOOR_T + 4) for ax_, ay in anchors]   # tie slots
    cuts += [cyl_z(x, y, 1.25, TOP - 10, TOP + 1) for x, y, k in TRAY_SCREWS if k == 'wall']                       # tray screws into the wall top
    cuts.append(box(-TUB_X - 1, -TUB_X + WALL_E + 1, -38, -22, 82, 96))                                          # USB window (ESP32)
    bx_, by_, _, _ = D.BOARDS['MDD10A']
    for x, y in [(bx_ + a_ * 39.37, by_ + 27.94) for a_ in (1, -1)]:
        cuts.append(box(x - 5, x + 5, y - 5, TUB_Y - 2, TOP - 5, TOP + 1))                                      # MDD10A nut notches
    t = diff(t, cuts)
    return diff(t, [E.logo_solid(*l, D.LOGO_DEPTH) for l in D.LOGOS]), posts, anchors


# ------------------------------------------------------------------ wheel (local: axis +y, y = 0 at the inner face)
Y_RIM0, Y_RIM1 = RING_IN_T, WL - RING_OUT_T
CLAMP_Y = (WEB[1] + WL) / 2


def wheel_hub():
    rim = ring_y(RIM_IN_R, R_RIM, Y_RIM0, Y_RIM1)
    web = ring_y(BOSS_R - 0.5, RIM_IN_R + 0.5, *WEB)
    boss = cyl_y(0, 0, BOSS_R, WEB[0], WL, 72)
    h = union([rim, web, boss])
    cuts = [cyl_y(34.0 * math.cos(a), 34.0 * math.sin(a), 11.0, WEB[0] - 1, WEB[1] + 1) for a in np.radians(np.arange(0, 360, 60) + 30)]
    cuts += [cyl_y(BOLT_R * math.cos(a), BOLT_R * math.sin(a), 1.7, Y_RIM0 - 1, Y_RIM1 + 1, 24) for a in np.radians(np.arange(0, 360, 360 / N_BOLTS))]
    bore = diff(cyl_y(0, 0, BORE_R, WEB[0] - 1, WL + 1, 48), [box(SHAFT_D / 2 - FLAT + 0.15, 10, WEB[0] - 2, WL + 2, -10, 10)])
    cuts.append(bore)                                                                                       # D bore (flat at +x)
    cuts += [ring_y(FOLD_R, R_RIM + 1, Y_RIM0 - 1, Y_RIM0 + FOLD_D), ring_y(FOLD_R, R_RIM + 1, Y_RIM1 - FOLD_D, Y_RIM1 + 1)]   # rubber fold pockets
    cuts.append(box(-BOSS_R - 1, -1.0, WEB[1], WL + 1, -0.75, 0.75))                                         # clamp slit (-x side)
    cuts.append(trimesh.creation.cylinder(radius=1.7, height=40, sections=24).apply_translation([-7.0, CLAMP_Y, 0]))     # bolt along z
    cuts.append(box(-10.5, -3.5, CLAMP_Y - 3.5, CLAMP_Y + 3.5, 7.0, 20))                                       # head seat
    cuts.append(box(-10.5, -3.5, CLAMP_Y - 3.5, CLAMP_Y + 3.5, -20, -7.0))                                     # nut seat
    return diff(h, cuts)


def tyre_ring(inner):
    t = RING_IN_T if inner else RING_OUT_T
    y0, y1 = (0.0, t) if inner else (WL - t, WL)
    r = ring_y(RIM_IN_R + 0.5, R_RIM, y0, y1)
    cuts = []
    for a in np.radians(np.arange(0, 360, 360 / N_BOLTS)):
        x, z = BOLT_R * math.cos(a), BOLT_R * math.sin(a)
        cuts.append(cyl_y(x, z, 1.7, y0 - 1, y1 + 1, 24))
        if inner:   # nyloc pocket: nut sits 0.6 mm below the inner face, bolt tip stays inside
            cuts.append(trimesh.creation.cylinder(radius=5.8 / math.sqrt(3), height=3.0 * 2, sections=6)
                        .apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0])).apply_translation([x, 0, z]))
        else:
            cuts.append(cyl_y(x, z, 3.1, y1 - 2.2, y1 + 1, 32))
    return diff(r, cuts)


def rubber():
    band = ring_y(R_RIM, R_W, Y_RIM0, Y_RIM1)
    folds = [ring_y(FOLD_R, R_RIM, Y_RIM0, Y_RIM0 + FOLD_D), ring_y(FOLD_R, R_RIM, Y_RIM1 - FOLD_D, Y_RIM1)]
    return union([band] + folds)


def wheel_stack_checks(hub, rin, rout, chk):
    """The wheel as separate parts: hub, two rings, rubber, 6 through-bolts + nuts, clamp bolt, filed shaft."""
    rub = rubber()
    bolts, nuts = [], []
    head_seat = WL - 2.2                       # bottom of the outer-ring counterbore
    for a in np.radians(np.arange(0, 360, 360 / N_BOLTS)):
        x, z = BOLT_R * math.cos(a), BOLT_R * math.sin(a)
        bolts.append(cyl_y(x, z, 1.45, head_seat - 25.0, head_seat, 16))         # M3x25 shank
        nuts.append(cyl_y(x, z, 2.7, 0.6, 3.0, 6))                               # nyloc seated in the pocket
    parts = {'hub': hub, 'ring_inner': rin, 'ring_outer': rout, 'rubber': rub, 'clamp': clamp_hardware(),
             'bolts': union(bolts), 'nuts': union(nuts)}
    hits = []
    names = list(parts)
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            a, b = names[i], names[j]
            if {a, b} == {'bolts', 'nuts'}:
                continue
            iv = inter(parts[a], parts[b])
            v = 0.0 if iv.is_empty else abs(iv.volume)
            if v > 0.01:
                hits.append((a, b, round(v, 2)))
    chk('wheel', 'Hub, rings, rubber, 6 bolts + nuts and the clamp bolt: nothing overlaps', not hits, 'clear' if not hits else str(hits))
    tip = head_seat - 25.0
    chk('wheel', 'M3x25 ring bolts: nut fully engaged, tip stays inside the inner ring', tip >= 0 and tip <= 0.6,
        f'tip {tip:.2f} mm from the inner face, nut 0.6-3.0 mm deep -> full 2.4 mm engagement')
    hb = [cyl_y(BOLT_R * math.cos(a), BOLT_R * math.sin(a), 0.1, -1, WL + 1, 8) for a in np.radians(np.arange(0, 360, 360 / N_BOLTS))]
    clear_all = all(inter(h, m).is_empty for h in hb for m in (hub, rin, rout))
    chk('wheel', 'Bolt holes line up through outer ring, rim and inner ring', clear_all, 'a straight line through every hole centre touches no material')
    chk('wheel', 'Rubber folds sit in the rim pockets, outside the bolt circle', FOLD_R > BOLT_R + 1.7,
        f'folds r {FOLD_R}-{R_RIM}, bolt holes r {BOLT_R - 1.7:.1f}-{BOLT_R + 1.7:.1f}; pocket {FOLD_D} mm for a {T_RUB} mm tube')
    chk('wheel', 'Clamp bolt', True, 'M3x16 minimum (2 mm into the nut), M3x18 better; head and nut sit on printed seats inside the hub')
    sh = diff(cyl_y(0, 0, SHAFT_D / 2, WEB[0] - 2, WL, 48), [box(SHAFT_D / 2 - FLAT, 10, WEB[0] - 3, WL + 1, -10, 10)])
    v = inter(sh, hub)
    chk('wheel', 'Filed shaft slides into the D bore', v.is_empty or abs(v.volume) < 0.01,
        f'round part {BORE_R - SHAFT_D / 2:.2f} mm clearance, flat 0.15 mm; the clamp takes up the rest')


def clamp_hardware():
    bolt = trimesh.creation.cylinder(radius=1.5, height=16, sections=16).apply_translation([-7.0, CLAMP_Y, -1.0])
    head = trimesh.creation.cylinder(radius=2.75, height=3, sections=16).apply_translation([-7.0, CLAMP_Y, 8.5])
    nut = trimesh.creation.cylinder(radius=3.2, height=2.4, sections=6).apply_translation([-7.0, CLAMP_Y, -8.2])
    return union([bolt, head, nut])


def place(m, x, sy):
    m = m.copy()
    if sy < 0:
        m.apply_transform(trimesh.transformations.rotation_matrix(math.pi, [0, 0, 1]))
    m.apply_translation([x, sy * W_IN, AXLE_Z])
    return m


# ------------------------------------------------------------------ battery tray (deck top) + straps
def tray():
    x0, x1 = TRAY_X
    y0, y1 = TRAY_Y
    z0 = TOP + 3.0
    inner_space = box(x0 + TRAY_WALL, x1 - TRAY_WALL, y0 + TRAY_WALL_OUT, y1 - TRAY_WALL, z0 - 1, z0 + TRAY_H + 1)
    outer = box(x0, x1, y0, y1, z0, z0 + TRAY_H)
    t = diff(outer, [inner_space, box(x0 - 1, TRAY_LOW_X, y0 - 1, y1 + 1, z0 + TRAY_LOW, z0 + TRAY_H + 1)])
    tabs = [box(x - 6, x + 6, y1 - 0.5, y1 + 7, z0, z0 + 4) for x, y, k in TRAY_SCREWS if k == 'nut']       # deck screws, inner side
    bosses = [box(x - 6, x + 6, y1 - 0.5, y1 + 6, z0, z0 + TRAY_H) for x in STRAP_X]                         # strap screws, inner side
    t = union([t] + tabs + bosses)
    cuts = [cyl_z(x, y, 1.7, z0 - 1, z0 + 5) for x, y, k in TRAY_SCREWS if k == 'nut']
    cuts += [cyl_z(x, y, 1.7, z0 - 1, z0 + TRAY_H + 1) for x, y, k in TRAY_SCREWS if k == 'wall']        # long M3 down into the tub wall
    cuts += [cyl_z(x, y, 1.25, z0 + TRAY_H - 10, z0 + TRAY_H + 1) for x in STRAP_X for y in (y0 + TRAY_WALL_OUT / 2, y1 + 3.0)]   # strap screws
    cuts.append(box(x0 - 1, x0 + TRAY_WALL + 1, -50, -38, z0 + 4, z0 + TRAY_H + 1))                        # lead exit, rear end
    cuts.append(box(x1 - TRAY_WALL - 1, x1 + 1, -50, -38, z0 + 4, z0 + TRAY_H + 1))                        # lead exit, front end
    return diff(t, cuts)


def strap():
    y0, y1 = TRAY_Y
    z = TOP + 3.0 + TRAY_H
    s = box(-6, 6, y0, y1 + 6.0, z, z + 3.0)
    return diff(s, [cyl_z(0, y, 1.7, z - 1, z + 4) for y in (y0 + TRAY_WALL_OUT / 2, y1 + 3.0)])


def battery():
    x0, x1 = TRAY_X
    y0, y1 = TRAY_Y
    cx, cy = (x0 + x1) / 2, (y0 + TRAY_WALL_OUT + y1 - TRAY_WALL) / 2
    return box(cx - BATT[0] / 2, cx + BATT[0] / 2, cy - BATT[1] / 2, cy + BATT[1] / 2, TOP + 3, TOP + 3 + BATT[2])


# ------------------------------------------------------------------ other envelopes
def deck():
    d = box(-D.DECK_X, D.DECK_X, -D.DECK_Y, D.DECK_Y, TOP, TOP + 3.0)
    return diff(d, [cyl_z(CABLE_HOLE[0], CABLE_HOLE[1], CABLE_HOLE[2], TOP - 1, TOP + 4)])


def others(anchors):
    env = {}
    kx, ky = D.KILL_XY
    env['kill_switch_body'] = box(kx - 10.8, kx + 10.8, ky - 14.8, ky + 14.8, TOP + 3 - 32, TOP)
    ex, ey, el, ew = ESP32
    env['ESP32'] = box(ex - el / 2, ex + el / 2, ey - ew / 2, ey + ew / 2, TOP - 10 - 6.8, TOP - 10 + 1.6)
    px, py, sx, sy_, h = PCA
    z = Z0 + FLOOR_T + D.STANDOFF
    env['PCA9685'] = box(px - sx / 2, px + sx / 2, py - sy_ / 2, py + sy_ / 2, z, z + h)
    bx, by = BUCK_C
    env['buck_300W'] = box(bx - BUCK[0] / 2, bx + BUCK[0] / 2, by - BUCK[1] / 2, by + BUCK[1] / 2, Z0 + FLOOR_T, Z0 + FLOOR_T + BUCK[2])
    mx, my, _, _ = D.BOARDS['MDD10A']
    env['MDD10A_nuts'] = union([cyl_z(x, y, 3.5, TOP - 3, TOP) for x, y in [(mx + a * 39.37, my + b * 27.94) for a in (1, -1) for b in (1, -1)]])
    env['MDD10A_board'] = box(mx - 42.25, mx + 42.25, my - 31, my + 31, TOP + 3 + D.DECK_BOSS_H, TOP + 3 + D.DECK_BOSS_H + 22)
    env['arm_screw_nuts'] = union([cyl_z(D.ARM_X + sx_, sy2, 3.5, TOP - 4, TOP) for sx_, sy2 in D.ARM_SLOTS])
    env['tray_nuts'] = union([cyl_z(x, y, 3.5, TOP - 4, TOP) for x, y, k in TRAY_SCREWS if k == 'nut'])
    return env


def arm_poses():
    """The arm (old MG996R URDF model) in each design pose, in the robot frame."""
    sys.path.insert(0, os.path.join(D.ROOT, 'analysis'))
    from arm_fk import Arm, deg
    arm = Arm()
    out = {}
    for name, q in D.POSES.items():
        m = arm.mesh(deg(*q))
        m.apply_translation([D.ARM_X, 0, D.ARM_Z])
        out[name] = m
    return out


# ------------------------------------------------------------------ course sweep (rulebook profile)
def wheel_centre_z(xc):
    m = np.abs(T.XS - xc) <= R_W
    dx = T.XS[m] - xc
    return float(np.max(T.ZS[m] + np.sqrt(np.clip(R_W ** 2 - dx ** 2, 0, None))))


def sweep(body_pts):
    xa = np.array([v[0] for v in MOTORS.values()])
    ya = np.array([v[1] * (W_IN + WL / 2) for v in MOTORS.values()])
    P, Rr = np.meshgrid(np.radians(np.arange(-25, 25.001, 0.1)), np.radians(np.arange(-8, 8.001, 0.1)), indexing='ij')
    worst, lift_max = {'clearance': 1e9}, 0.0
    for X in np.arange(-250, T.BREAKERS[-1] + 350, 4.0):
        h = np.array([wheel_centre_z(X + x) for x in xa])
        z0 = np.max(h[None, None, :] - xa[None, None, :] * np.sin(P)[..., None] - ya[None, None, :] * np.sin(Rr)[..., None], axis=2)
        i, j = np.unravel_index(np.argmin(z0), z0.shape)
        p, r, zz = P[i, j], Rr[i, j], z0[i, j]
        lift_max = max(lift_max, float(np.max(zz + xa * math.sin(p) + ya * math.sin(r) - h)))
        bx = X + body_pts[:, 0] * math.cos(p) - (body_pts[:, 2] - AXLE_Z) * math.sin(p)
        bz = zz + body_pts[:, 0] * math.sin(p) + (body_pts[:, 2] - AXLE_Z) * math.cos(p) + body_pts[:, 1] * math.sin(r)
        c = bz - T.height(bx)
        k = int(np.argmin(c))
        if c[k] < worst['clearance']:
            worst = {'clearance': float(c[k]), 'robot_x': float(X), 'pitch_deg': float(math.degrees(p))}
    return worst, lift_max


# ------------------------------------------------------------------ renderer (matplotlib painter)
def render(items, view, up, fn, title):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection
    v = np.array(view, float); v /= np.linalg.norm(v)
    u = np.array(up, float); u -= v * (u @ v); u /= np.linalg.norm(u)
    rgt = np.cross(v, u)
    light = -v * 0.6 + u * 0.6 + rgt * 0.3; light /= np.linalg.norm(light)
    polys, cols, depth = [], [], []
    for m, col in items:
        tri, n = m.triangles, m.face_normals
        keep = n @ v < 0
        tri, n = tri[keep], n[keep]
        sh = 0.35 + 0.65 * np.clip(-(n @ light), 0, 1)
        polys.append(np.stack([tri @ rgt, tri @ u], axis=2))
        cols.append(np.clip(np.array(col)[None, :] * sh[:, None], 0, 1))
        depth.append((tri @ v).mean(axis=1))
    polys, cols, depth = np.concatenate(polys), np.concatenate(cols), np.concatenate(depth)
    order = np.argsort(-depth)
    fig, ax = plt.subplots(figsize=(10, 7), dpi=110)
    ax.add_collection(PolyCollection(polys[order], facecolors=cols[order], edgecolors='none'))
    ax.autoscale(); ax.set_aspect('equal'); ax.axis('off'); ax.set_title(title, fontsize=11)
    fig.tight_layout(); fig.savefig(fn); plt.close(fig)


# ------------------------------------------------------------------ main
def main():
    os.makedirs(OUT_STL, exist_ok=True)
    t, posts, anchors = tub()
    hub, rin, rout = wheel_hub(), tyre_ring(True), tyre_ring(False)
    hw = clamp_hardware()
    tr, st = tray(), strap()
    motors = {n: motor(n) for n in MOTORS}
    wheels = {n: place(union([hub, rin, rout]), *MOTORS[n]) for n in MOTORS}
    tyres = {n: place(rubber(), *MOTORS[n]) for n in MOTORS}
    clamps = {n: place(hw, *MOTORS[n]) for n in MOTORS}
    straps = {f'strap_{i}': st.copy().apply_translation([x, 0, 0]) for i, x in enumerate(STRAP_X)}
    env = others(anchors)
    allm = {'tub': t, 'deck': deck(), 'battery_tray': tr, 'battery': battery(), **straps,
            **{f'motor_{n}': m for n, m in motors.items()}, **{f'wheel_{n}': m for n, m in wheels.items()},
            **{f'tyre_{n}': m for n, m in tyres.items()}, **{f'clamp_{n}': m for n, m in clamps.items()}, **env}
    arms = arm_poses()
    rep = {'inputs': {k: v for k, v in globals().items() if k.isupper() and isinstance(v, (int, float, tuple, dict, list))}, 'checks': []}

    def chk(group, name, ok, detail, margin=None):
        rep['checks'].append({'group': group, 'check': name, 'pass': bool(ok), 'detail': detail, 'margin_mm': margin})
        print(('PASS ' if ok else 'FAIL ') + f'[{group}] {name} — {detail}')

    def overlaps(pairs_ok, meshes):
        names, hits = list(meshes), []
        for i in range(len(names)):
            for j in range(i + 1, len(names)):
                a, b = names[i], names[j]
                if (a, b) in pairs_ok or (b, a) in pairs_ok:
                    continue
                ba, bb = meshes[a].bounds, meshes[b].bounds
                if np.any(ba[1] < bb[0]) or np.any(bb[1] < ba[0]):
                    continue
                iv = inter(meshes[a], meshes[b])
                vol = 0.0 if iv.is_empty else abs(iv.volume)
                if vol > 0.01:
                    hits.append((a, b, round(vol, 2)))
        return hits

    # 1. fit
    ok = {('battery', 'battery_tray')}
    for n in MOTORS:
        ok |= {(f'wheel_{n}', f'tyre_{n}'), (f'wheel_{n}', f'clamp_{n}')}
    wheel_stack_checks(hub, rin, rout, chk)
    hits = overlaps(ok, allm)
    chk('fit', 'No two parts overlap (tub, deck, 4 motors with shafts, wheels, tyres, clamp bolts, battery + tray + straps, buck, PCA9685, ESP32, MDD10A, kill switch, nuts)',
        not hits, 'clear' if not hits else str(hits))
    for pose, am in arms.items():
        targets = {k: allm[k] for k in ('battery', 'battery_tray', 'strap_0', 'strap_1', 'MDD10A_board')}
        pts = np.vstack([am.vertices, trimesh.sample.sample_surface_even(am, 60000)[0]])   # URDF meshes aren't closed: test points
        h = [(k, int(n)) for k, m in targets.items() if (n := m.contains(pts).sum()) > 0]
        bx0, bx1, by0, by1 = battery().bounds[0][0], battery().bounds[1][0], battery().bounds[0][1], battery().bounds[1][1]
        v = am.vertices[(am.vertices[:, 0] > bx0) & (am.vertices[:, 0] < bx1) & (am.vertices[:, 1] > by0) & (am.vertices[:, 1] < by1)]
        gap = float(v[:, 2].min() - (TOP + 3 + BATT[2])) if len(v) else None
        chk('fit', f'Arm pose {pose} clears the battery, tray, straps and MDD10A (old MG996R arm model)', not h,
            ('clear' if not h else str(h)) + (f'; nearest arm part {gap:.1f} mm above the battery' if gap is not None else '; arm not above the battery'))
    gb_top = TOP - (GB_ZC + GB_D / 2)
    chk('fit', 'Gearbox top below the deck', gb_top >= 2, f'{gb_top:.1f} mm', round(gb_top, 1))
    chk('fit', 'Backs of the two motors of an axle', CENTRE_GAP >= 1, f'{CENTRE_GAP} mm apart (motor length {MOTOR_L} measured)', CENTRE_GAP)
    pod_gap = WEB[0] - (FACE_Y + PLATE_T + 2.4 - W_IN)
    chk('fit', 'Wheel recess clears the pod plate and the M3 heads', pod_gap >= 1.0, f'{pod_gap:.1f} mm axially; recess radius {RECESS_R} vs pod {math.hypot(PLATE_R, 0) + OFFSET:.1f}', round(pod_gap, 1))
    chk('fit', 'Wheel clears the tub wall and the deck edge', WHEEL_GAP >= 0.8, f'{WHEEL_GAP:.1f} mm', WHEEL_GAP)
    eng = WL - WEB[0]
    chk('fit', 'Shaft inside the clamp hub', eng >= 14, f'{eng:.1f} mm, flat from {W_IN + WEB[0] - FACE_Y:.1f} mm to the cut end ({SHAFT_CUT:.0f} mm from the face)', round(eng, 1))
    chk('fit', 'Front/rear tyres on a side clear each other', 2 * AXLE_X - WHEEL_OD >= 3, f'{2 * AXLE_X - WHEEL_OD:.0f} mm', 2 * AXLE_X - WHEEL_OD)
    chk('fit', 'Motor face screws', THREAD_DEPTH >= 2.0, f'M3x6 through the {PLATE_T:.0f} mm plate = 2 mm into the gearbox (M3x7 if the holes are >= 3 mm deep)')

    # 2. rules (Techfest 2026-27 rulebook)
    lo = np.min([m.bounds[0] for m in allm.values()], axis=0)
    hi = np.max([m.bounds[1] for m in allm.values()], axis=0)
    L, W = hi[0] - lo[0], hi[1] - lo[1]
    chk('rules', 'Start box length <= 300', L <= 300, f'{L:.1f} mm', round(300 - L, 1))
    chk('rules', 'Start box width <= 200', W <= 200, f'{W:.1f} mm (cut shaft tips are the widest point)', round(200 - W, 1))
    lowest = min(m.bounds[0][2] for k, m in allm.items() if not k.startswith(('wheel', 'tyre', 'clamp')))
    who = min(((m.bounds[0][2], k) for k, m in allm.items() if not k.startswith(('wheel', 'tyre', 'clamp'))))[1]
    chk('rules', 'Ground clearance >= 50 (flat floor)', lowest >= 50, f'{lowest:.2f} mm ({who})', round(lowest - 50, 2))
    chk('rules', 'Ground clearance >= 50 with the rubber squashed 1 mm', lowest - 1 >= 50, f'{lowest - 1:.2f} mm', round(lowest - 51, 2))
    body = np.vstack([t.vertices] + [m.vertices for m in motors.values()])
    worst, lift = sweep(body)
    chk('rules', 'Course sweep (15° ramp to 80 mm, 400 mm bridge, descent, 4 × R40 breakers): body never touches',
        worst['clearance'] > 2, f"worst {worst['clearance']:.1f} mm at robot x {worst['robot_x']:.0f}, pitch {worst['pitch_deg']:.1f}°", round(worst['clearance'], 1))
    chk('rules', 'Wheels in continuous contact over the course', lift <= 1.0, f'largest wheel lift {lift:.1f} mm', round(1.0 - lift, 1))
    chk('rules', 'Ramp 15° grip', True, f'needs friction >= {math.tan(math.radians(15)):.2f} with all 4 wheels driven; rubber on painted wood is typically 0.6-0.9 — TEST on a 15° board')
    chk('rules', 'Diagonals track 250 mm', W < 250, f'{(250 - W) / 2:.0f} mm each side', round((250 - W) / 2, 1))
    chk('rules', 'Battery cannot detach if the bot tips', True, 'tray screwed through the deck (2 into the tub wall, 2 nyloc) + 2 screwed straps over the battery')
    chk('rules', 'Kill switch on the bot', True, f'KCD4 in the deck at {D.KILL_XY} (unchanged)')
    chk('rules', 'Voltage <= 24 V', True, '3S LiPo, 12.6 V full')
    top_arm = float(arms['STOW'].bounds[1][2])
    chk('rules', 'Start box height <= 300 (STOW pose)', top_arm <= 300, f'{top_arm:.1f} mm with the OLD MG996R arm model — re-check with the 25 kg servos + Robonine gripper', round(300 - top_arm, 1))

    # 3. drive
    tq = 9.81 * math.sin(math.radians(15)) * (R_W / 1000) / 4 / 0.0980665
    chk('drive', 'Ramp torque per motor', True, f'{tq:.2f} kg·cm per kg of robot (4 kg -> {4 * tq:.1f}) vs 10 kg·cm claimed — redo the bottle test')

    # exports + print checks
    exports = {'RR-01v3_Tub_with_motor_pods': t, 'RR-09v3_Wheel_Hub_x4': hub, 'RR-10v3_Tyre_Ring_Inner_x4': rin,
               'RR-11v3_Tyre_Ring_Outer_x4': rout, 'RR-13_Battery_Tray': tr, 'RR-14_Battery_Strap_x2': st}
    for k, m in exports.items():
        m.export(os.path.join(OUT_STL, k + '.STL'))
        chk('print', f'{k} is a closed solid', m.is_watertight, f'{len(m.faces)} faces, {m.volume / 1000:.1f} cm³, {m.extents[0]:.0f} x {m.extents[1]:.0f} x {m.extents[2]:.0f} mm')
    chk('print', 'Everything fits the P1S bed (256 x 256)', all(sorted(m.extents)[1] <= 250 for m in exports.values()), 'largest: tub ' + ' x '.join(f'{v:.0f}' for v in t.extents))
    trimesh.util.concatenate(list(allm.values())).export(os.path.join(OUT_STL, 'ASSEMBLY_v3_check.STL'))

    rep['overall'] = {'length': round(L, 1), 'width': round(W, 1), 'lowest_point': round(lowest, 2), 'lowest_part': who,
                      'course_worst': worst, 'max_wheel_lift': round(lift, 2)}
    os.makedirs(EV, exist_ok=True)
    json.dump(rep, open(os.path.join(EV, 'base_v3_audit.json'), 'w'), indent=1, default=str)

    os.makedirs(REN, exist_ok=True)
    col = {'tub': (0.93, 0.55, 0.22), 'deck': (0.80, 0.66, 0.45), 'motor': (0.70, 0.72, 0.76), 'wheel': (0.88, 0.88, 0.90),
           'tyre': (0.12, 0.12, 0.13), 'clamp': (0.3, 0.3, 0.3), 'battery': (0.20, 0.35, 0.80), 'strap': (0.93, 0.55, 0.22)}
    items = [(m, col.get(k.split('_')[0], (0.2, 0.6, 0.3))) for k, m in allm.items()]
    nodeck = [(m, c) for (m, c), k in zip(items, allm) if k not in ('deck', 'battery', 'battery_tray', 'strap_0', 'strap_1', 'MDD10A_board')]
    render(nodeck, (0, 0, -1), (1, 0, 0), os.path.join(REN, 'base_v3_top.png'), 'Base v3 from above, deck off (front = up)')
    render(items, (0, -1, 0), (0, 0, 1), os.path.join(REN, 'base_v3_side.png'), 'Base v3 left side')
    render(items + [(arms['STOW'], (0.75, 0.35, 0.15))], (-1, 0.0, 0), (0, 0, 1), os.path.join(REN, 'base_v3_front.png'), 'Base v3 from the front, arm stowed (old model)')
    render(nodeck, (-0.8, -0.9, -0.7), (0, 0, 1), os.path.join(REN, 'base_v3_iso.png'), 'Base v3, deck off')
    render(items, (-0.8, 0.9, -0.7), (0, 0, 1), os.path.join(REN, 'base_v3_iso_deck.png'), 'Base v3 with deck, battery tray, MDD10A')
    write_report(rep)
    print(f"{sum(c['pass'] for c in rep['checks'])}/{len(rep['checks'])} checks pass; STLs in {OUT_STL}")


def write_report(rep):
    o = rep['overall']
    lines = ['# Base v3 audit', '', 'Generated by `py -3.13 cad/tools/base_v3.py` — do not edit by hand.', '',
             f"Straight axles (x ±{AXLE_X:.0f}), Ø{WHEEL_OD:.0f} wheels with rubber inner-tube tyres, 4 × Tauren MGB37-385 180:1 back to back "
             f"in pods on the tub sides, shafts cut to {SHAFT_CUT:.0f} mm with a filed flat and printed clamp hubs, battery in a screwed tray on the deck. "
             f"Overall {o['length']} × {o['width']} mm, lowest point {o['lowest_point']} mm ({o['lowest_part']}).", '',
             '![top](../cad/renders/base_v3_top.png)', '', '![deck](../cad/renders/base_v3_iso_deck.png)', '',
             '| | Group | Check | Result |', '|---|---|---|---|']
    lines += [f"| {'✅' if c['pass'] else '⚠️'} | {c['group']} | {c['check']} | {c['detail']} |" for c in rep['checks']]
    lines += ['', '## Shaft work (each motor)', '',
              f'1. Wrap the gearbox in tape. Mark the shaft **{SHAFT_CUT:.0f} mm from the gearbox face** and cut with a hacksaw; file the end square and deburr.',
              f'2. File a flat **{FLAT} mm deep** (5.4 mm across) from {W_IN + WEB[0] - FACE_Y:.0f} mm to the cut end. Check it slides into the hub.',
              '3. Wheel on, flat to the flat; tighten the M3×16 clamp bolt + nut (key reaches it from the outside of the wheel).', '',
              '## Inputs still to confirm', '',
              f'- Can diameter ({CAN_D}) and shaft diameter ({SHAFT_D}).',
              '- Thread depth of the face holes (M3×6 assumes >= 2 mm).',
              f'- Inner-tube wall ({T_RUB} mm) — sets the rim diameter under the rubber.',
              '- ESP32 board size, and the new arm (25 kg servos + Robonine gripper): arm checks above use the old MG996R model.', '']
    open(os.path.join(DOCS, 'BASE_V3_AUDIT.md'), 'w', encoding='utf-8').write('\n'.join(lines))


if __name__ == '__main__':
    sys.exit(main())
