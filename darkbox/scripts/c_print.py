"""Variant C, print preparation (12-20).  Every printed part of the dark box + drive box as ONE solid with real fits,
exported as an STL in its printing position (flat side on the bed, centred), plus the same parts in their assembled place for the
page and for the clearance check.  Frame = LS as in c_box.py (tank roof z = 12, reel axis along x at (RY, RZ), motor side = +x).
  python scripts/c_print.py           -> print/c1/*.stl, print/c1/parts.json, web/c/print.json
  python scripts/c_print.py check     -> clearance check of the assembled parts
Bought parts are only dummies here (three Feetech SCS0009, magnets, two 3 mm balls, one M3 x 25 screw, a single-edge razor blade)."""
import os, sys, math, json, struct
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import machine_v3 as M3, labbox as LB
from labkit import Kit, P, bx, box, cylx, cyly, cylz, roty

ROOT = os.path.dirname(HERE)
OUT = os.path.join(ROOT, "print", "c1"); os.makedirs(OUT, exist_ok=True)
WEB = os.path.join(ROOT, "web", "c")
K = Kit(OUT, M3.C)
YS = M3.YS; RY, RZ = M3.REEL_LS
B_M = (LB.R_OUT - LB.R0) / (LB.PITCH / (2 * math.pi))
RP = f" | rot(0, {-math.degrees(math.pi / 2 - B_M):.2f}, 0) | move{P(LB.REEL[0], 0, LB.REEL[1])}{M3.LBPOST}"      # reel-local (axis y, front = -y) -> its place in the tank
GAP, FL_T, FL_R, RIB = LB.GAP, LB.FL_T, LB.FL_R, LB.RIB
CY, CZ = YS + 10.8, 42.5                       # cassette axis
FIT = 0.2                                      # clearance of a sliding / drop-in fit on a home printer
PORT_Y = -105.0
XD = 33.1                                      # drive box face (0.1 off the tank wall)
MAGS = [(RY - 19.0, RZ - 19.0), (RY - 19.0, RZ + 19.0), (RY + 19.0, RZ - 19.0), (RY + 19.0, RZ + 19.0)]
KS = dict(y=-82.8, z=18.1, top=9.5)            # knife servo: output axis along x, body top face at x = top, shaft toward -x
PS = dict(x=-13.5, z=18.1, top=-85.2)          # pin servo: output axis along y, body top face at y = top, shaft toward +y
RS = dict(top=39.0)                            # reel servo in the drive box: output axis = reel axis, shaft toward -x
KN_STROKE, KN_R, KN_A = 12.0, 7.5, 53.0        # knife: stroke, crank radius, crank half angle
PIN_R, PIN_UP = 7.0, 7.0 * math.sin(math.radians(75.0))      # holding pin: crank radius, lift (crank 0 -> 75 deg)
A_PIN = LB.MOUTH_DEG + 90.0                    # reel-local angle that points straight up when the mouth is at the film line

def U(*es): return "union([" + ", ".join(es) + "])"
def C(e, *cs): return e + "".join(f" | cut({c})" for c in cs)

# ---------------------------------------------------------------------------------------------------------------- tank
def tub():
    body = U(bx(-33, 33, -130, -11, -104, 9), bx(-31.5, 31.5, -128.5, -12.5, 8.5, 10.5))                  # + tongue on the inner half of the rim
    s = U(C(body, bx(-30, 30, -127, -14, -101, 11)),
          bx(-30.2, -20.7, RY - 9, RY + 9, -101.2, RZ + 4),                                               # back saddle column
          bx(20.6, 22.9, RY - 8, RY + 8, -101.2, RZ + 4), bx(20.6, 30.2, RY - 1.5, RY + 1.5, -101.2, RZ - 21),   # front pillar + its foot rib
          cylx(4, 12.5, (-39, PORT_Y, -98)))                                                              # hose nipple, 8 mm
    cuts = [cylx(5.3, 9.8, (-25.4, RY, RZ)), bx(-30.3, -20.5, RY - 5.3, RY + 5.3, RZ, RZ + 6),            # open-top bearing of the back stub
            cylx(5.3, 3.0, (21.75, RY, RZ)), bx(20.2, 23.3, RY - 5.3, RY + 5.3, RZ, RZ + 6),              # open-top bearing of the front journal
            cylx(20.5, 1.5, (32.35, RY, RZ)),                                                             # thin wall (1.6 left) between the two magnet discs
            cylx(2.5, 17.0, (-38, PORT_Y, -98))]
    cuts += [cylx(4.1, 1.7, (32.25, y, z)) for y, z in MAGS]                                              # lock magnets 8 x 2, stand 0.4 proud
    return C(s, *cuts)

def top():
    I = [bx(-33, 33, -130, -3, 9, 12)]
    for s in (-1, 1):
        x0, x1 = sorted((s * 21.0, s * 30.8)); a0, a1 = sorted((s * 20.9, s * 23.0))
        I.append(C(bx(x0, x1, -66, -9, 11.8, 28.8), bx(a0, a1, -66.1, -8.9, 26.4, 29)))                    # side wall with the ledge the knife carrier rides on
        for y in (-60.0, -14.0): I.append(cylz(1.9, 2.0, (s * 27.0, y, 29.7)))                             # pegs for the cradle cap
    I += [bx(-21.2, 21.2, -28.6, -26.4, 11.8, 26.4),                                                      # anvil wall: the film slides down its face and is cut on its top edge
          bx(-21.2, 21.2, -66, -64.4, 11.8, 16), bx(-6, 6.5, -66, -64.4, 11.8, 26.3),                      # front light fence + rest under the knife bar
          bx(-30.8, 30.8, -6.6, -5.2, 11.8, 16),                                                          # back light fence
          cylz(3.6, 2.2, (-19, -74, 13.0))]                                                               # guide boss of the holding pin
    kx = KS["top"] + 6.8                                                                                  # knife servo: ear plane
    for y0, y1 in ((-76.8, -72.0), (-104.8, -100.4)):
        for xa in (kx - 1.8, kx + 1.6 + FIT): I.append(bx(xa, xa + 1.6, y0, y1, 11.8, 24))
    I += [bx(20, 32, -76.8, -75.4, 11.8, 16), bx(20, 32, -101.8, -100.4, 11.8, 16)]
    py = PS["top"] - 6.8                                                                                  # pin servo: ear plane (ears from py - 1.6 to py)
    for ya in (py + FIT, py - 1.6 - FIT - 1.6): I.append(bx(-7.5, -2.9, ya, ya + 1.6, 11.8, 24))
    I += [bx(-33, -31.1, -110, -97, 11.8, 16), bx(-7.5, -6.1, -110, -97, 11.8, 16)]
    groove = C(bx(-31.7, 31.7, -128.7, -12.3, 8.9, 10.7), bx(-29.8, 29.8, -126.8, -14.2, 8, 11))
    return C(U(*I), groove, bx(-19, 19, -31.4, -28.6, 8, 13), cylz(1.7, 8, (-19, -74, 12)), cylz(1.5, 5, (0, -18, 10.5)))

def cap():
    I = [bx(-30.8, 30.8, -66, -9, 28.8, 30.3)]
    for s in (-1, 1):
        x0, x1 = sorted((s * 25.5, s * 30.3)); I.append(bx(x0, x1, CY - 13, CY + 9.5, 30.2, CZ + 2))
    cuts = [bx(-19, 19, -32.4, -28.6, 28, 31), bx(-24, 24, -32.4, -28.6, 29.6, 31), cylx(12.9, 47.6, (0, CY, CZ)), cylx(6.5, 70, (0, CY, CZ)), bx(-35, 35, CY - 6.5, CY + 6.5, CZ, CZ + 5)]
    cuts += [cylz(1.9 + FIT, 2.6, (s * 27.0, y, 29.5)) for s in (-1, 1) for y in (-60.0, -14.0)]
    return C(U(*I), *cuts)

def slit_block():
    I = [bx(-21.5, 21.5, -37, -26.2, -13.5, 9)]
    for s in (-1, 1):
        x0, x1 = sorted((s * 13.5, s * 17.2))
        for ya, yb in ((-32.4, -31.4), (-28.6, -27.6)): I.append(bx(x0, x1, ya, yb, -21, -13.3))            # edge rails toward the reel mouth
    return C(U(*I), bx(-19, 19, -31.4, -28.6, -30, 10))

def hood():
    return C(bx(-33, 33, -69, -3, 12, 62), bx(-31, 31, -67, -5, 11, 60), bx(-3.3, 3.8, -70, -66, 11, 29.3))

def carrier(dy=0.0):
    I = [bx(-22.8, 22.8, -62, -40, 27.0, 28.6), bx(-2.5, 3.0, -92.5, -61.8, 26.5, 28.6), bx(0.5, 3.5, -92.5, -85.1, 19.4, 26.6)]
    for s in (-1, 1):
        x0, x1 = sorted((s * 21.2, s * 22.8)); I.append(bx(x0, x1, -62, -40, 26.5, 27.1))
    yp = KS["y"] - KN_R * math.sin(math.radians(KN_A))
    spine = f"box(39.6, 3.6, 1.2, at=(0, 0, 27.0)) | rot(0, 0, {SKEW:.2f}) | move(0, -54.3, 0)"                # the blade's metal back sits in this slanted groove: that sets the skew
    return C(U(*I), bx(0, 4, yp - 1.65, yp + 1.65, 20.9, 27.25), spine) + (f" | move{P(0, dy, 0)}" if dy else "")
SKEW = 5.6                                     # the cut runs across the film instead of hitting the whole width at once
def blade(dy=0.0):
    """bought: single-edge razor blade 38 x 19 x 0.23 mm with a folded metal back (about 3 x 1 mm)"""
    e = U("box(38.1, 19.0, 0.23, at=(0, 9.5, 26.885))", "box(38.1, 3.0, 1.0, at=(0, 1.5, 26.9))") + f" | rot(0, 0, {SKEW:.2f}) | move(0, -55.8, 0)"
    return e + (f" | move{P(0, dy, 0)}" if dy else "")
def crank_knife(a=-KN_A):
    ar = math.radians(a); yp, zp = KS["y"] + KN_R * math.sin(ar), KS["z"] + KN_R * math.cos(ar)
    x0 = KS["top"] - 5.2
    return U(cylx(4.5, 2.0, (x0 + 1.0, KS["y"], KS["z"])), f"box(1.8, 5, {KN_R}, at=(0, 0, {KN_R / 2})) | rot({-a:.2f}, 0, 0) | move{P(x0 + 1.0, KS['y'], KS['z'])}",
             cylx(1.5, 4.3, (x0 - 1.95, yp, zp))) + f" | cut({cylx(1.3, 4, (x0 + 1.0, KS['y'], KS['z']))})"

def pin_head(up=0.0):
    e = C(U(bx(-22.5, -13.5, -79.3, -71.8, 14.4, 21.8), bx(-21.2, -16.8, -76.2, -71.8, 21.6, 23.9)), bx(-23, -13, -79.4, -76.0, 16.45, 19.75), cylz(1.3, 12, (-19, -74, 19)))
    return e + (f" | move{P(0, 0, up)}" if up else "")
def pin_screw(up=0.0): return U(cylz(1.5, 25, (-19, -74, 23.9 - 12.5)), cylz(2.8, 2.0, (-19, -74, 24.9))) + (f" | move{P(0, 0, up)}" if up else "")
def crank_pin(a=0.0):
    ar = math.radians(a); xp, zp = PS["x"] - PIN_R * math.cos(ar), PS["z"] + PIN_R * math.sin(ar)
    y0 = PS["top"] + 3.2
    return U(cyly(4.5, 2.0, (PS["x"], y0 + 1.0, PS["z"])), f"box({PIN_R}, 1.8, 5, at=({-PIN_R / 2}, 0, 0)) | rot(0, {a:.2f}, 0) | move{P(PS['x'], y0 + 1.0, PS['z'])}",
             cyly(1.5, 3.9, (xp, y0 + 3.85, zp))) + f" | cut({cyly(1.3, 4, (PS['x'], y0 + 1.0, PS['z']))})"

# ---------------------------------------------------------------------------------------------------------------- reel (reel-local: axis y, front = -y)
def keyed(r, y0, y1, flat):
    return f"{cyly(r, y1 - y0, (0, (y0 + y1) / 2, 0))} | intersect({box(4 * r, y1 - y0 + 1, 2 * flat, (0, (y0 + y1) / 2, 0))})"
def hub_front():
    h = GAP / 2
    s = U(cyly(LB.HUB_R, h, (0, -h / 2, 0)), keyed(8.0, -(h + FL_T), -h + 0.2, 6.5), cyly(5.0, 2.95, (0, -(h + FL_T) - 1.475, 0)),
          f"{cyly(4.0, 6.2, (0, -26.2, 0))} | intersect({box(10, 8, 7.0, (0, -26.2, -0.5))})",     # D shaft for the inner magnet disc
          cyly(1.5, 0.9, (0, -29.45, 0)))                                                                # thrust tip: the magnets pull the reel against the wall here
    return C(s, cyly(3.1, 8.2, (0, -3.9, 0)))
def hub_back():
    h = GAP / 2
    s = U(cyly(LB.HUB_R, h, (0, h / 2, 0)), cyly(8.0, FL_T + 0.2, (0, h + FL_T / 2 - 0.1, 0)), cyly(5.0, 29.4 - (h + FL_T) + 0.2, (0, (29.4 + h + FL_T) / 2 - 0.1, 0)))
    return C(s, cyly(3.1, 8.2, (0, 3.9, 0)))
def dowel(): return cyly(3.0, 15.5, (0, 0, 0))

def flange(s):
    """s = -1 front (keyed to the hub, driven), +1 back (turns freely on the hub; held by the pin while loading)"""
    yc = s * (GAP / 2 + FL_T / 2); bd = LB.MOUTH_DEG + 5.0; yi = s * GAP / 2
    y0, y1 = sorted((s * (GAP / 2 - RIB), s * (GAP / 2 + 0.3)))
    rib = "extrude2d([" + ", ".join(f"({x:.3f}, {v:.3f})" for x, v in LB.spiral_pts(LB.RIB_W)) + f"], {y0:.3f}, {y1:.3f}) | rot(-90, 0, 0)"
    tower = roty(box(4.0, 3.9, 12.0, (46.5, yi - s * 1.95 + s * 0.1, 0)), -bd)                              # ball cage on the inner face, just outside the mouth
    pad = roty(box(1.6, 2.6, 9.0, (43.0, yi - s * 1.3 + s * 0.1, 0)), -bd)                                 # the film edge is clamped between the ball and this pad
    a0, a1 = sorted((yi - s * 3.3, yi + s * 0.15))
    chan = roty(f"extrude2d([(44.3, 5.0), (47.6, 5.0), (46.5, -5.0), (44.3, -5.0)], {a0:.3f}, {a1:.3f}) | rot(-90, 0, 0)", -bd)   # wedge: wide at -z (film goes that way), narrow at +z
    b0, b1 = sorted((yi - s * 4.3, yi - s * 3.0))
    snap = roty(box(2.7, b1 - b0, 3.6, (45.95, (b0 + b1) / 2, -2.8)), -bd)                                  # the 3 mm ball is pressed in through this 2.7 mm slot
    cuts = [chan, snap, cyly(LB.HUB_R + 0.15, GAP, (0, 0, 0))] + [roty(box(15, FL_T + 2, 11, (28.5, yc, 0)), 60 * k) for k in range(6)]
    cuts.append(keyed(8.0 + FIT, yc - 2, yc + 2, 6.5 + FIT) if s < 0 else cyly(8.0 + FIT, 4, (0, yc, 0)))
    if s > 0:
        for k in range(12):
            a = A_PIN + 30 * k
            if abs((a - bd + 180) % 360 - 180) > 14: cuts.append(roty(box(3.6, FL_T + 2, 3.8, (FL_R - 0.8, yc, 0)), -a))           # rim notches for the holding pin
    return C(U(cyly(FL_R, FL_T, (0, yc, 0)), rib, tower, pad), *cuts)

def dbore(y0, y1): return f"{cyly(4.0 + FIT, y1 - y0, (0, (y0 + y1) / 2, 0))} | intersect({box(10, y1 - y0 + 1, 7.0 + FIT, (0, (y0 + y1) / 2, -0.5))})"
def rotor_in():
    cuts = [dbore(-30, -23)] + [cyly(3.05, 3.1, (13.0 * math.cos(math.radians(60 * k)), -27.65, 13.0 * math.sin(math.radians(60 * k)))) for k in range(6)]
    return C(cyly(17.0, 5.8, (0, -26.1, 0)), *cuts)                                                       # y -29.0 .. -23.2: magnet faces 1.0 from the wall
def rotor_out():
    cuts = [cyly(10.3, 2.3, (0, -36.95, 0)), cyly(3.2, 8, (0, -35, 0))] + [cyly(3.05, 3.1, (13.0 * math.cos(math.radians(60 * k)), -33.45, 13.0 * math.sin(math.radians(60 * k)))) for k in range(6)]
    return C(cyly(17.0, 6.1, (0, -34.95, 0)), *cuts)                                                      # y -38 .. -31.9: face 0.3 from the thinned wall

# ---------------------------------------------------------------------------------------------------------------- drive box
def dbox():
    I = [C(bx(XD, 74, RY - 26, RY + 26, RZ - 26, RZ + 24), bx(XD + 3, 72, RY - 24, RY + 24, RZ - 24, RZ + 25)),
         bx(48, 64, RY - 5.5, RY + 17, RZ - 24.2, RZ - 6.15)]                                             # the servo lies on this block
    ex = RS["top"] + 6.8
    for y0, y1 in ((RY - 10.9, RY - 6.0), (RY + 17.6, RY + 22.1)):
        for xa in (ex - 1.8, ex + 1.6 + FIT): I.append(bx(xa, xa + 1.6, y0, y1, RZ - 24.2, RZ + 6))         # the two ears drop into these slots
    cuts = [cylx(19, 4, (XD + 1.5, RY, RZ)), bx(71, 75, RY - 4, RY + 4, RZ + 14, RZ + 25)] + [cylx(4.1, 2.6, (XD + 1.2, y, z)) for y, z in MAGS]
    return C(U(*I), *cuts)
def dlid():
    lip = C(bx(XD + 3.2, 71.8, RY - 23.8, RY + 23.8, RZ + 21, RZ + 24.1), bx(XD + 4.7, 70.3, RY - 22.3, RY + 22.3, RZ + 20, RZ + 25))
    return U(bx(XD, 74, RY - 26, RY + 26, RZ + 24, RZ + 26), lip, bx(50, 62, RY - 3, RY + 14, RZ + 6.2, RZ + 24.1))

# ---------------------------------------------------------------------------------------------------------------- bought parts (dummies)
SERVO = U(bx(-6.05, 6.05, -14.5, 10.7, -5.8, 17.4), bx(-6.05, 6.05, -7.7, -6.1, -10.65, 21.85), cyly(2.0, 3.2, (0, -16.1, 0)))
def servo_reel(): return SERVO + f" | rot(0, 0, -90) | rot(-90, 0, 0) | move{P(RS['top'] + 14.5, RY, RZ)}"
def servo_knife(): return SERVO + f" | rot(0, 0, -90) | rot(-90, 0, 0) | rot(180, 0, 0) | move{P(KS['top'] + 14.5, KS['y'], KS['z'])}"
def servo_pin(): return SERVO + f" | rot(0, 90, 0) | rot(0, 0, 180) | move{P(PS['x'], PS['top'] - 14.5, PS['z'])}"
def cassette():
    return U(cylx(12.5, 47, (0, CY, CZ)), bx(-23.5, 23.5, CY - 12.0, CY - 9.6, CZ - 12.5, CZ), cylx(5.5, 4, (-25.5, CY, CZ)), cylx(4, 2.5, (24.7, CY, CZ)))

REEL = lambda e: e + RP                                                                                   # reel-local -> assembled
# name: (title, expression in its assembled place, rotation that lays it on the bed, colour key, number, note)
PARTS = [
    ("01_tub",          "罐子下半（药水在这里）",      tub(),                "",                 "tank3",  1, "竖着打，不用支撑；要不漏水：壁打 4 圈、100% 填充"),
    ("02_top",          "罐顶（带片盒座、舵机位）",    top(),                "",                 "cradle", 1, "底朝下打"),
    ("03_cap",          "片盒托板",                    cap(),                "",                 "frame2", 1, "平着打"),
    ("04_slit_block",   "进片缝块（粘在罐顶下面）",    slit_block(),         "rot(180, 0, 0)",   "gray",   1, "倒着打"),
    ("05_hood",         "遮光上盖",                    hood(),               "rot(180, 0, 0)",   "dark",   1, "倒着打"),
    ("06_knife_carrier", "刀架",                       carrier(),            "rot(180, 0, 0)",   "arrow",  1, "倒着打；刀片的铁背卡进下面的斜槽里粘住"),
    ("07_hub_front",    "转盘轴 前半",                 REEL(hub_front()),    None,               "hub",    1, "大头朝下"),
    ("08_hub_back",     "转盘轴 后半",                 REEL(hub_back()),     None,               "hub",    1, "大头朝下"),
    ("09_dowel",        "轴的对接销",                  REEL(dowel()),        None,               "gray",   1, "竖着打"),
    ("10_flange_front", "转盘侧板 前（跟轴一起转）",   REEL(flange(-1)),     None,               "reel",   1, "螺旋筋朝上，0.12 层高"),
    ("11_flange_back",  "转盘侧板 后（装片时被销子顶住）", REEL(flange(1)),  None,               "reel",   1, "螺旋筋朝上，0.12 层高"),
    ("12_rotor_in",     "罐内磁铁盘",                  REEL(rotor_in()),     None,               "blade",  1, "磁铁孔朝上"),
    ("13_rotor_out",    "罐外磁铁盘（装在舵机上）",    REEL(rotor_out()),    None,               "blade",  1, "磁铁孔朝上"),
    ("14_drive_box",    "舵机盒",                      dbox(),               "",                 "shell",  1, "底朝下打"),
    ("15_drive_lid",    "舵机盒盖",                    dlid(),               "rot(180, 0, 0)",   "shell",  1, "倒着打"),
    ("16_pin_head",     "销子头（拧一颗 M3×25 螺丝当销子）", pin_head(),      "rot(-90, 0, 0)",   "arrow",  1, "槽口朝上"),
    ("17_crank_knife",  "推刀摇臂",                    crank_knife(),        "rot(0, 90, 0)",    "servo",  1, "小柱朝上"),
    ("18_crank_pin",    "提销摇臂",                    crank_pin(),          "rot(90, 0, 0)",    "servo",  1, "小柱朝上"),
]
REEL_BED = {"07_hub_front": "rot(-90, 0, 0)", "08_hub_back": "rot(90, 0, 0)", "09_dowel": "rot(90, 0, 0)", "10_flange_front": "rot(90, 0, 0)",
            "11_flange_back": "rot(-90, 0, 0)", "12_rotor_in": "rot(-90, 0, 0)", "13_rotor_out": "rot(90, 0, 0)"}
LOCAL = {"07_hub_front": hub_front, "08_hub_back": hub_back, "09_dowel": dowel, "10_flange_front": lambda: flange(-1), "11_flange_back": lambda: flange(1),
         "12_rotor_in": rotor_in, "13_rotor_out": rotor_out}
BOUGHT = [("servo_reel", servo_reel(), "servo"), ("servo_knife", servo_knife(), "servo"), ("servo_pin", servo_pin(), "servo"), ("cassette", cassette(), "can"),
          ("blade", blade(), "steel"), ("pin_screw", pin_screw(), "steel")]

def read_stl(path):
    b = open(path, "rb").read(); n = struct.unpack("<I", b[80:84])[0]; assert len(b) == 84 + 50 * n, path
    return np.frombuffer(b[84:], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))["v"].astype(np.float64)

def mesh_report(tri):
    """closed? (every edge shared by exactly two triangles), volume, share of the bottom that lies on the bed"""
    q = np.round(tri.reshape(-1, 3) * 1000).astype(np.int64); _, idx = np.unique(q, axis=0, return_inverse=True); f = idx.reshape(-1, 3)
    e = np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]); e.sort(axis=1)
    _, cnt = np.unique(e, axis=0, return_counts=True)
    vol = abs(np.einsum("ij,ij->i", tri[:, 0], np.cross(tri[:, 1], tri[:, 2])).sum()) / 6.0
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); area = np.linalg.norm(n, axis=1) / 2
    zmin = tri[:, :, 2].min(); onbed = (np.abs(tri[:, :, 2] - zmin) < 1e-3).all(axis=1)
    return int((cnt != 2).sum()), vol, float(area[onbed].sum())

def export():
    parts = []; G = {}
    for name, title, expr, bed, col, n, note in PARTS:
        src = LOCAL[name]() if name in LOCAL else expr; rot = REEL_BED.get(name, bed)
        stl = os.path.join(OUT, name + ".stl")
        if os.path.exists(stl): os.remove(stl)
        K.run('units("mm")\npart = ' + src + (f" | {rot}" if rot else "") + " | align(z, min, 0) | align(x, center, 0) | align(y, center, 0)\n", name, stl, scene=False)
        tri = read_stl(stl); lo, hi = tri.reshape(-1, 3).min(0), tri.reshape(-1, 3).max(0); bad, vol, foot = mesh_report(tri)
        parts.append(dict(name=name, title=title, n=n, note=note, size=[round(float(v), 1) for v in hi - lo], tris=len(tri), open_edges=bad, cm3=round(vol / 1000, 1), bed_cm2=round(foot / 100, 1)))
        print(f"{name:18s} {parts[-1]['size']}  {len(tri):6d} tris  open edges {bad}  {parts[-1]['cm3']:6.1f} cm3  on bed {parts[-1]['bed_cm2']:5.1f} cm2", flush=True)
        G[name] = K.export_group(name + "_asm", [(expr, col)]); G[name + "@bed"] = K.export_group(name + "_bed", [(src + (f" | {rot}" if rot else "") + " | align(z, min, 0) | align(x, center, 0) | align(y, center, 0)", col)])
    for name, expr, col in BOUGHT: G["buy_" + name] = K.export_group("buy_" + name, [(expr, col)])
    mg = [(cylx(4.0, 2.0, (32.4, y, z)), "steel") for y, z in MAGS]
    G["buy_magnets"] = K.export_group("buy_magnets", mg + [(REEL(cyly(3.0, 3.0, (13.0 * math.cos(math.radians(60 * k)), yy, 13.0 * math.sin(math.radians(60 * k))))), "steel") for k in range(6) for yy in (-27.6, -33.5)])
    json.dump(parts, open(os.path.join(OUT, "parts.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    meta = dict(parts=parts, RY=RY, RZ=RZ, KN_STROKE=KN_STROKE, PIN_UP=PIN_UP, plastic_cm3=round(sum(p["cm3"] * p["n"] for p in parts), 1))
    json.dump(dict(meta=meta, groups=G), open(os.path.join(WEB, "print.json"), "w"))
    print("print.json", round(os.path.getsize(os.path.join(WEB, "print.json")) / 1e6, 2), "MB;  plastic", meta["plastic_cm3"], "cm3")

def check():
    S = {n: e for n, _, e, *_ in PARTS}; S.update({n: e for n, e, _ in BOUGHT})
    S["carrier_cut"] = carrier(KN_STROKE); S["blade_cut"] = blade(KN_STROKE); S["crank_knife_cut"] = crank_knife(KN_A)
    S["pin_head_up"] = pin_head(PIN_UP); S["pin_screw_up"] = pin_screw(PIN_UP); S["crank_pin_up"] = crank_pin(75.0)
    S["reel_turned"] = REEL(U(flange(-1), flange(1)) + " | rot(0, 100, 0)")                              # the cage passes under the slit block when the reel turns
    N = {k: "s%02d" % i for i, k in enumerate(S)}; R = {v: k for k, v in N.items()}
    pairs = """01_tub 02_top|01_tub 04_slit_block|01_tub 07_hub_front|01_tub 08_hub_back|01_tub 10_flange_front|01_tub 11_flange_back|01_tub 12_rotor_in|01_tub 13_rotor_out|01_tub 14_drive_box
02_top 03_cap|02_top 04_slit_block|02_top 05_hood|02_top 06_knife_carrier|02_top carrier_cut|02_top blade|02_top blade_cut|02_top 16_pin_head|02_top pin_head_up|02_top pin_screw|02_top pin_screw_up
02_top servo_knife|02_top servo_pin|02_top 17_crank_knife|02_top crank_knife_cut|02_top 18_crank_pin|02_top crank_pin_up|02_top cassette|02_top 10_flange_front|02_top 11_flange_back|02_top reel_turned
03_cap 06_knife_carrier|03_cap carrier_cut|03_cap blade_cut|03_cap cassette|03_cap 05_hood|05_hood 06_knife_carrier|05_hood carrier_cut|05_hood cassette|05_hood 16_pin_head|05_hood pin_head_up|05_hood servo_knife
04_slit_block 10_flange_front|04_slit_block 11_flange_back|04_slit_block reel_turned|04_slit_block 07_hub_front
06_knife_carrier 17_crank_knife|carrier_cut crank_knife_cut|06_knife_carrier servo_knife|carrier_cut servo_knife|06_knife_carrier servo_pin|carrier_cut 16_pin_head|carrier_cut pin_head_up|06_knife_carrier 16_pin_head
16_pin_head 18_crank_pin|pin_head_up crank_pin_up|16_pin_head servo_pin|pin_head_up servo_pin|pin_screw 11_flange_back|pin_screw_up 11_flange_back|pin_screw 10_flange_front|pin_screw 08_hub_back|17_crank_knife servo_knife|18_crank_pin servo_pin|17_crank_knife servo_pin|18_crank_pin servo_knife
07_hub_front 08_hub_back|07_hub_front 09_dowel|08_hub_back 09_dowel|07_hub_front 10_flange_front|08_hub_back 11_flange_back|07_hub_front 12_rotor_in|10_flange_front 12_rotor_in|10_flange_front 11_flange_back
13_rotor_out 14_drive_box|13_rotor_out servo_reel|14_drive_box servo_reel|14_drive_box 15_drive_lid|15_drive_lid servo_reel|15_drive_lid 13_rotor_out|14_drive_box 02_top|14_drive_box servo_knife|05_hood 14_drive_box"""
    pr = [tuple(p.split()) for line in pairs.splitlines() for p in line.split("|")]
    rows = K.clearances([f"{N[k]} = {e}" for k, e in S.items()], "c_print_check", [(N[a], N[b]) for a, b in pr])
    bad = 0
    for a, b, st, md in rows:
        if st != "CLEAR" or (md is not None and md < 0.15):
            bad += st == "INTERSECTING"; print(f"  {R[a]:18s} {R[b]:18s} {st:13s} {'' if md is None else round(md, 2)}")
    print(len(rows), "pairs checked;", bad, "intersecting")

if __name__ == "__main__":
    check() if len(sys.argv) > 1 and sys.argv[1] == "check" else export()
