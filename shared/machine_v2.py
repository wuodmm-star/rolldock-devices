"""RollDock V3, layout 12-16 (camera abandoned): top loading on a LOWERED DECK + automatic leader picker inside the machine.

User decisions 12-16: the canister goes in from the top, then a lid is closed; no lift rod, no long tube; the pocket the canister
goes into must match the correct posture; the canister can be taken out again; the top is lowered locally (stepped shell).
  * front-left block of the top is 200 mm lower (deck at z = 345).  Lid (cap) on that deck.
  * right under the lid stands the keyed sleeve of the carriage: bore = canister section (round body + one-sided film-mouth
    beak + thin slit for a leader that is out).  The canister goes in one way only and sticks out 11 mm for the fingers.
  * the sleeve tips over 90 deg (hinge on the carriage): canister lies with the mouth DOWN, film leaving toward the drum,
    emulsion away from the drum wall.  No lift, no shaft.
  * clamshell top jaw (cover + idler roller + knife + IR camera), bench pinch rollers, static blade stage 60 mm right of the
    hand-off position, blade under the film line
Canister dimensions follow ISO 1007 (see below), not measured.  build.py / leader_station.py are unchanged.
Frames: machine = build.py (mm, X right, Y back, Z up).  LS = (x - xc, y - DRUM_y, z - DRUM_z), xc = carriage film centre.
Run:  python machine_v2.py export | checks | key | all
"""
import os, sys, re, json, math, base64, struct, subprocess
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import build as B
sys.path.insert(0, os.path.join(B.ROOT, "实验", "自动引片器"))
import cad as K                                     # bench CAD: canister, blade, dimensions
# The bench CAD drew the film mouth as a small symmetric ridge.  ISO 1007 (table 3): body dia Z 24.9-25.3; the mouth is a
# one-sided beak whose outer wall runs on tangent from the body and ends V - Z/2 <= 12.75 mm in front of the axis; inner
# face X2 + X3 - Z/2 = 8.85 from the axis; film (emulsion side) S <= 2.4 inside the outer wall; long hub dia P <= 11.4,
# sticking out K 4.9-6.3; short hub sticking out M 2.0-3.4.  Values below = nominal inside those limits, NOT measured.
K.CAP_R = 12.65; K.STUB_R = 5.5; K.STUB_H = 5.6
K.FILM_Y = 10.8; K.BLADE_Y = K.FILM_Y + K.BLADE_T / 2 + K.TAPE_T + 0.07; K.X_LIP = -12.5
BEAK_IN = 8.85                                  # inner face of the beak, from the axis
SHORT_HUB = 2.7                                 # short hub (open end) sticks out this far
NIP_D = 14.25                                   # pinch rollers in front of the mouth

OUT = os.path.join(B.ROOT, "web", "anim3d2"); TMP = os.path.join(OUT, "sculta2"); os.makedirs(TMP, exist_ok=True)
SCULTA = ["node", os.path.join(B.ROOT, "node_modules", "sculta-3d", "bin", "sculta.mjs")]

# ------------------------------------------------------------------ parameters
DXc, DYc, DZc = B.DRUM; R = B.DR; DL = B.DL
X0 = DXc - (B.FILM_TURNS * B.PITCH + 35) / 2; XC0 = X0 + 17.5        # first film centre = carriage home
ZF = R + 3.1                                   # film line in the feed head (3.1 mm above the drum: room for the blade)
CAN_Y = 77.0                                   # lying canister axis (LS y)
CZ = ZF + K.FILM_Y                             # canister axis height: film leaves the mouth (at the bottom) on the film line
Y_LIP = CAN_Y + K.X_LIP                        # mouth
BLADE_Z = CZ - K.BLADE_Y                       # blade mid plane (0.445 under the film line)
Y_NIP = Y_LIP - NIP_D                          # pinch rollers
HINGE = (38.0, ZF + 12.0)                      # sleeve hinge (x, z) on the carriage, axis along y
UPX = HINGE[0] + (CZ - HINGE[1])               # axis of the upright sleeve, relative to xc
UPZ = HINGE[1] + HINGE[0]                      # centre height of the upright canister (LS z)
LXm, LYm = XC0 + UPX, DYc + CAN_Y              # axis of the upright sleeve in the machine, carriage at home
LEAD_IN = 2.0                                   # funnel at the sleeve mouth (mm, 45 deg)
SLV = (-12.0, 20.2)                            # sleeve length (lying x): the top 8 mm of the canister stay free
DECK = B.DZ - 200.0                            # top surface of the lowered deck
DECK_T = 4.0
XSTEP, YSTEP = -70.0, 72.0                     # the lowered block: x < XSTEP and y < YSTEP
CH_Y0 = 16.0                                   # front end of the film channel (the drum clip passes in front of it)
XS = 60.0                                      # blade station: carriage at XC0 + XS
BL = 118.0                                     # blade length
D_MAX = 50.0                                   # deepest insertion past the real mouth that the front space allows
D_WORK = 40.0                                  # insertion used in the animation
HAND = 25.0                                    # leader brought out this far before the nip takes it
D_PARK = -(Y_LIP + 2.0)                        # parked: tip 2 mm in front of the channel
JAW_H = (-24.0, ZF + 4.0)                      # jaw hinge (x, z), axis along y
CAM_C = (0.0, 28.0, ZF + 26.0)                 # IR camera centre (LS), carried by the jaw
LID_OPEN = -88.0                               # lid stands just short of the step wall
LID_O = (XC0 + 15.0, DYc + 100.0, DZc + 94.0 + 2.6)  # lid hinge axis (machine).  12-19: centred on the dish
DISH = (XC0 - 45.0, XC0 + 75.0, DYc + 62.0, DYc + 97.0)    # sunk dish round the cassette seat (machine x0, x1, y0, y1)
STEP_Y = DYc + 60.0                             # the tower top steps down behind this line (machine y)
DISH_Z = DZc + 94.0                             # top of the dish floor (machine z)

C = dict(B.C)
C.update({
    "frame2": ((0.55, 0.57, 0.62), "metallic=0.3, roughness=0.5"), "cradle": ((0.45, 0.55, 0.80), "roughness=0.5"),
    "jaw": ((0.30, 0.62, 0.45), "roughness=0.5"), "jaw_glass": ((0.55, 0.85, 0.70), "alpha=0.35"),
    "rollc": ((0.95, 0.60, 0.15), "roughness=0.4"), "tyre": ((0.15, 0.15, 0.17), "roughness=0.8"),
    "servo": ((0.10, 0.10, 0.11), "roughness=0.4"), "lc": ((0.75, 0.78, 0.82), "metallic=0.7, roughness=0.3"),
    "stage": ((0.80, 0.80, 0.84), "roughness=0.5"), "bladeblue": ((0.11, 0.44, 0.88), "metallic=0.3, roughness=0.3"),
    "tape": ((0.90, 0.15, 0.15), "roughness=0.6"), "core": ((0.25, 0.25, 0.28), "roughness=0.5"),
    "lidc": ((0.93, 0.92, 0.88), "roughness=0.45"), "deck": ((0.90, 0.90, 0.92), "alpha=0.3"), "motor": ((0.20, 0.20, 0.22), "metallic=0.5, roughness=0.4"),
})
def M(k):
    col, extra = C[k]; return f'mat("{k}", color={B.P(*col)}, {extra})'

f, P, box, cylx, cyly, cylz = B.f, B.P, B.box, B.cylx, B.cyly, B.cylz
def bx(x0, x1, y0, y1, z0, z1): return box(x1 - x0, y1 - y0, z1 - z0, ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))
def mv(e, dx, dy, dz): return f"{e} | move{P(dx, dy, dz)}"
def group_move(items, dx, dy, dz): return [(mv(e, dx, dy, dz), m) for e, m in items]
def roty_about(e, deg, px, pz): return f"{e} | move{P(-px, 0, -pz)} | rot(0, {deg:.3f}, 0) | move{P(px, 0, pz)}"
def rotx_about(e, deg, py, pz): return f"{e} | move{P(0, -py, -pz)} | rot({deg:.3f}, 0, 0) | move{P(0, py, pz)}"

# bench frame -> lying canister frame: (xb, yb, zb) -> (-(zb - 60), xb, -yb); then to LS: + (0, CAN_Y, CZ)
BENCH2LOCAL = f" | rot(0, 90, 0) | rot(90, 0, 0) | rot(0, 180, 0) | move{P(K.Z_MID, 0, 0)}"
BMAT = {"a_can": "can", "a_cap": "dark", "a_film": "film", "a_core": "core", "a_steel": "bladeblue", "a_tape": "tape"}
def bench_items(lines, extra=""):
    out = {}
    for l in lines:
        m = re.match(r'^(\w+) = (.*) \| mat\("([^"]+)".*\)$', l)
        out[m.group(1)] = (f"{m.group(2)}{BENCH2LOCAL}{extra}", BMAT[m.group(3)])
    return out

# ------------------------------------------------------------------ static machine (machine frame)
def base_bearings():
    return [(box(30, 40, 40, (DXc - DL / 2 - 37, DYc, DZc)), "dark")] + \
           [(box(16, 40, DZc - 40, (DXc + e * (DL / 2 + 14), DYc, (DZc - 10) / 2 + 20)), "gray") for e in (-1, 1)]    # drum motor + bearing blocks

def base_rails():
    return [(cylx(3, DL + 56, (DXc + 8, DYc + 106, DZc + 88)), "gray"), (cylx(2.5, DL + 56, (DXc + 8, DYc + 128, DZc + 88)), "gray")]   # carriage lead screw + guide rod

def base_static():
    I = []
    A = lambda e, m: I.append((e, m))
    S = B.Scene()
    B.trough(S, liquid=False); B.plumbing(S); B.cartridge(S)
    for l in S.lines[1:]:
        m = re.match(r'^\w+ = (.*) \| mat\("([^"]+)".*\)$', l); A(m.group(1), m.group(2))
    A(f"box({B.DX}, {B.DY}, {B.DZ}, at={P(0, 0, B.DZ / 2)}) | bevel(vertical, 14, segs=3) | shell(3, open_top=false) "
      f"| cut({bx(-B.DX / 2 - 5, XSTEP, -B.DY / 2 - 5, YSTEP, DECK, B.DZ + 5)})", "shell")                       # stepped: front-left block lowered
    A(bx(XSTEP - 3, XSTEP, -B.DY / 2 + 3, YSTEP, DECK, B.DZ), "shell"); A(bx(-B.DX / 2 + 3, XSTEP, YSTEP - 3, YSTEP, DECK, B.DZ), "shell")   # step walls
    A(cylx(3, DL + 20, (DXc, DYc - R - 36, DZc)), "gray")                                      # scanner rail
    I.extend(base_bearings()); I.extend(base_rails())
    A(box(24, 30, 30, (DXc + DL / 2 + 48, DYc + 106, DZc + 88)), "dark")
    A(box(130, 20, 60, (DXc + 48, DYc + R + 26, DZc - 20)), "heater")                           # warm-air box
    A(box(190, 85, 97, (-170, 122, 472)), "pcb"); A(box(114, 378, 109, (-6, -1, 478)), "air")
    A(box(199, 93, 160, (-168, 118, 220)), "pumps"); A(box(109, 93, 160, (-5, 118, 220)), "air"); A(box(544, 384, 115, (0, 0, 66)), "tray")
    A(f"box(100, 3, 60, at=(0, 0, 0)) | rot(-20, 0, 0) | move{P(-6, -B.DY / 2 - 6, 505)}", "screen")
    return I

KEY_C = 0.4                                     # clearance of the keyed opening round the canister section
KEY_DEPTH = 22.0                                # collar under the top plate
def beak_pts(c=0.0):
    """film-mouth beak, bench (x, y): film leaves along -x; outer wall on tangent at y = CAP_R from x = 0 to the mouth at X_LIP,
    inner face at BEAK_IN.  One-sided: this is what tells the two ends of the canister apart.  c > 0 = outline grown by c."""
    Rm, m, i = K.CAP_R, -K.X_LIP, BEAK_IN
    if c == 0: return [(1.0, 12.0), (0.0, Rm), (-m, Rm), (-m, i), (-8.6, i)]
    return [(1.5, 11.8), (0.0, Rm + c), (-(m + c), Rm + c), (-(m + c), i - c), (-8.2, i - c)]

def key_cuts(c=KEY_C, x0=-40.0, x1=40.0):
    """bore of the keyed sleeve, LS frame, lying, along x: round body, beak, slit at the mouth for film / blade / a leader that is out.
    bench (x, y) -> LS (y, z) = (CAN_Y + x, CZ - y)"""
    return [cylx(K.CAP_R + c, x1 - x0, ((x0 + x1) / 2, CAN_Y, CZ)), beak_prism(c, x0, x1), bx(x0, x1, Y_LIP - 6, Y_LIP + 0.5, ZF - 0.9, ZF + 0.6)]

def beak_prism(c, x0, x1):
    pts = list(reversed(beak_pts(c)))
    return "extrude2d([" + ", ".join(f"({f(y - CZ)}, {f(CAN_Y + x)})" for x, y in pts) + f"], {f(x0)}, {f(x1)}) | rot(0, 90, 0)"

def deck_items():
    """lowered deck with the opening over the upright sleeve (carriage at home)"""
    # 12-19 user: "the slot is too deep".  The cassette seat now sits in a wide shallow dish sunk into the deck: dish floor 7.5 mm above the cassette
    # top (was: deck 35.5 mm above it), 120 mm wide so two fingers reach the ends of the cassette
    # 12-19 user ("往上抬 2.8 厘米"): the cassette seat must be level with the surface it sits in.  The whole BACK part of the tower top (behind
    # STEP_Y) is now a low step at DISH_Z, 28 mm below the front part; the seat opening is in this low step, cassette top 9.5 mm under it
    xa, xb = -B.DX / 2 + 3, XSTEP - 3
    op2 = bx(XC0 + 0.0, XC0 + 31.0, DYc - 18, STEP_Y - 2.5, DECK - DECK_T - 1, DECK + 1)       # a leader that is out swings down through here
    seat = bx(XC0 - 17.0, XC0 + 31.0, DYc + CAN_Y - 15.0, DYc + CAN_Y + 15.0, DISH_Z - 5, DISH_Z + 1)
    return [(f"{bx(xa, xb, -B.DY / 2 + 3, STEP_Y - 2, DECK - DECK_T, DECK)} | cut({op2}) | cut({bx(XC0 - 1.8, XC0 + 1.8, DYc - 123, DYc - 2, DECK - DECK_T - 1, DECK + 1)})", "deck"),
            (f"{bx(xa, xb, STEP_Y, YSTEP - 3, DISH_Z - 2.0, DISH_Z)} | cut({seat})", "deck"),
            (bx(xa, xb, STEP_Y - 2, STEP_Y, DISH_Z - 2.0, DECK), "deck")]                    # riser between the two levels

def deck_fix():
    return [(bx(XC0 + 37, XC0 + 57, DYc + 60.2, DYc + 61.8, DZc + 94.0, DZc + 98.0), "heater")]          # lid lock

def inlet_static(): return deck_items() + deck_fix()

def stage_static():
    I = []; A = lambda e, m: I.append((e, m))
    def SX(e): return mv(e, XC0 + XS, DYc, DZc)
    A(SX(bx(-4.5, 4.5, -122, 13, 84, 90.5)), "gray")                                           # MGN rail (hangs under the beam)
    A(SX(bx(-8, 22, -124, 13, 90.5, 94.5)), "stage")                                           # beam
    A(SX(cyly(3, 130, (14, -57, 79))), "gray")                                                 # lead screw
    A(SX(bx(24, 66, -128, -88, 58, 100)), "motor")                                             # stepper beside the screw (the lowered deck is above)
    A(SX(bx(8, 46, -128, -123, 68, 90)), "stage")                                              # belt cover
    A(SX(bx(-30, 70, -132, -128, 56, 104)), "stage")                                           # bracket on the front wall
    return I

def static(): return base_static() + inlet_static() + stage_static()

LID_HZ = 2.6                                    # hinge barrel axis above the deck
def lid():
    """cap over the deck opening.  local: hinge axis = x through the origin (= barrel axis); closed it runs to -y.  machine origin LID_O"""
    z = lambda v: v - LID_HZ
    return [(bx(-63, 63, -38, 0, z(16.3), z(19.3)), "lidc"), (bx(-63, -60.5, -38, 0, z(0.3), z(16.3)), "lidc"), (bx(60.5, 63, -38, 0, z(0.3), z(16.3)), "lidc"),
            (bx(-63, 63, -38, -35.5, z(0.3), z(16.3)), "lidc"), (bx(-63, 63, -2.5, 0, z(5.5), z(16.3)), "lidc"), (bx(-10, 10, -44, -38, z(12), z(15)), "dark"),
            (cylx(2.5, 126, (0, 0, 0)), "gray")]

def drum():
    I = [(f"pipe({R}, {R - 2}, {DL}, segs=96) | rot(0, 90, 0)", "drum")]
    for e in (-1, 1):
        I.append((f"cyl({R + 4}, 4, axis=x, segs=96, at={P(e * (DL / 2 - 0.5), 0, 0)}) | cut(cyl({R - 8}, 10, axis=x, segs=64, at={P(e * (DL / 2 - 0.5), 0, 0)}))", "gray"))
        for k in range(3): I.append((f"box(4, {2 * R - 14}, 8, at={P(e * (DL / 2 - 0.5), 0, 0)}) | rot({60 * k}, 0, 0)", "gray"))
    I.append((cylx(4, DL + 34, (0, 0, 0)), "gray"))
    xh = XC0 - DXc                                                                 # head clip: two edge fingers, middle free
    for s in (-1, 1):
        I.append((bx(xh + s * 16.25 - 4.75, xh + s * 16.25 + 4.75, -12.5, -1.5, R + 0.8, R + 1.5), "gray"))
        I.append((bx(xh + s * 16.25 - 4.75, xh + s * 16.25 + 4.75, -13.4, -12.2, R - 0.3, R + 1.5), "gray"))
        for y in (-5.5, -10.25): I.append((cylz(0.6, 1.6, (xh + s * 15.5, y, R + 0.6)), "gray"))
    return I

def roller(z):
    return [(cylx(3, 40, (0, Y_NIP, z)), "rollc")] + [(cylx(6, 5.5, (s * 15.75, Y_NIP, z)), "tyre") for s in (-1, 1)]

SCREW_BLOCK = box(46, 38, 12, (0, 118, 85.9))    # 12-19: 4 mm lower on top, so the low step of the tower top clears it
def carriage():
    """LS frame.  Everything that rides on the lead screw except the sleeve, the jaw and the canister"""
    I = []; A = lambda e, m: I.append((e, m))
    A(SCREW_BLOCK, "dark")                                                          # block on the lead screw
    A(bx(-66, 50, 99, 101.5, 46.1, 88), "frame2")                                   # back plate
    A(bx(-24, 26, 44, 99, 44.1, 46.1), "frame2")                                    # tray
    A(bx(-24, -22, CH_Y0, 42, 59.8, 65.1), "frame2"); A(bx(-24, -22, 42, 99, 46.1, 65.1), "frame2")   # -x side plate
    A(bx(22.3, 24, CH_Y0, 42, 59.8, 63.1), "frame2"); A(bx(22.3, 24, 42, 58, 46.1, 63.1), "frame2"); A(bx(22.3, 24, 58, 99, 46.1, 59), "frame2")
    A(bx(-22, -11, CH_Y0, 41, 59.8, 60.8), "guide"); A(bx(11, 22.3, CH_Y0, 41, 59.8, 60.8), "guide")  # edge rails (film rests on its margins)
    A(bx(-19, 19, 42, 43.5, 57.5, 60.0), "gray"); A(bx(-22, 22.3, 42, 43.5, 46.1, 57.5), "frame2")    # cutter anvil + web
    I.extend(roller(ZF - 6))                                                        # driven roller (below, base side)
    A(bx(-17, 17, 56.5, 68.5, 46.6, 56.6), "motor"); A(bx(-21, -19, 49, 66, ZF - 13, ZF - 3), "gray") # N20 behind the roller + gear cover
    A(bx(-10, 10, 70.5, 76.5, 46.1, SLV_BOTTOM - 0.05), "sensor")                   # pad the lying sleeve comes down on
    A(box(5, 5, 2.5, (15.5, 25, 58.2)), "sensor")                                   # perforation counter, lower half
    A(bx(-62, -28, 67, 87, CZ - 13, CZ + 13), "servo")                              # spool servo (short-hub end, the usual camera key)
    A(cylx(6, 4, (-26, CAN_Y, CZ)), "gray"); A(cylx(2.6, 8, (-21, CAN_Y, CZ)), "arrow")               # hub + spring dog (pulled back while the sleeve tips)
    A(bx(-66, -24, 87, 99, 58, 62), "frame2")
    A(bx(-38, -26, 58, 66.5, ZF - 2, ZF + 10), "servo")                             # jaw servo at the hinge end
    A(bx(32, 44, 98.3, 99, HINGE[1] - 8, HINGE[1] + 8), "frame2"); A(cyly(1.5, 9, (HINGE[0], 96.5, HINGE[1])), "gray")   # sleeve hinge
    A(bx(40, 52, 101.5, 110, HINGE[1] - 6, HINGE[1] + 6), "servo")                  # tip-over servo
    return I

SLV_W = 1.5                                     # sleeve wall
SLV_BOTTOM = CZ - K.CAP_R - KEY_C - SLV_W       # underside of the lying sleeve under the beak
def cradle(c=KEY_C):
    """the keyed sleeve, LS frame, lying pose (local frame for the page = this minus the hinge (HINGE[0], 0, HINGE[1])).
    Upright = +90 deg about the hinge: that is how the user finds it under the lid"""
    x0, x1 = SLV
    cuts = "".join(f" | cut({k})" for k in key_cuts(c, x0 - 1, x1 + 1))
    body = f"union([{cylx(K.CAP_R + c + SLV_W, x1 - x0, ((x0 + x1) / 2, CAN_Y, CZ))}, {beak_prism(c + SLV_W, x0, x1)}]){cuts}"
    floor = f"{cylx(17, 2, (x1 + 1, CAN_Y, CZ))} | cut({cylx(7, 4, (x1 + 1, CAN_Y, CZ))})"          # end stop, hole for the long hub
    lug = bx(x1, HINGE[0] + 3, 92, 98, HINGE[1] - 5, HINGE[1] + 5)
    # 12-19 lead-in mouth: 2 mm funnel (45 deg, 4 steps) standing out of the mouth.  Chrono stage 1: with it a canister dropped up to 5 deg / 0.6 mm
    # off still seats; without it only 2 deg / 0.3 mm.  The key pocket is opened 2 mm wider over the funnel so the beak finds it too
    kc = "".join(f" | cut({k})" for k in key_cuts(c + LEAD_IN, x0 - LEAD_IN - 1, x0 + 0.01))
    fun = [(f"{cylx(K.CAP_R + c + SLV_W + (i + 1) * LEAD_IN / 4, LEAD_IN / 4 + 0.02, (x0 - (i + 0.5) * LEAD_IN / 4, CAN_Y, CZ))} "
            f"| cut({cylx(K.CAP_R + c + (i + 1) * LEAD_IN / 4, LEAD_IN / 4 + 1, (x0 - (i + 0.5) * LEAD_IN / 4, CAN_Y, CZ))}){kc}", "cradle") for i in range(4)]
    return [(body, "cradle"), (floor, "cradle"), (lug, "cradle")] + fun

def jaw():
    """LS frame, closed pose (local frame for the page = this minus the hinge (JAW_H[0], 0, JAW_H[1])).  Open = -100 deg"""
    I = []; A = lambda e, m: I.append((e, m))
    A(cyly(2, 53, (JAW_H[0], 29.5, JAW_H[1])), "gray"); A(bx(-21.5, -19.5, 3, 57, ZF + 1.25, ZF + 5), "jaw"); A(cyly(3.2, 9, (JAW_H[0], 7.5, JAW_H[1])), "jaw"); A(bx(-24, -19.5, 3, 12, ZF + 3, ZF + 5), "jaw")   # knuckle in front of the side plate
    A(bx(-21, -11, 3, 15, ZF + 0.45, ZF + 1.25), "jaw_glass"); A(bx(11, 21, 3, 15, ZF + 0.45, ZF + 1.25), "jaw_glass")   # cover: edge strips at the front
    A(bx(-21, 21, 15, 41, ZF + 0.45, ZF + 1.25), "jaw_glass")                                                           # full cover (camera looks through)
    A(bx(-19, 19, 41.3, 42.3, ZF + 0.5, ZF + 6.5), "blade"); A(bx(-5, 5, 37.8, 45.8, ZF + 6.5, ZF + 16.5), "heater")     # knife + its solenoid
    I.extend(roller(ZF + 6))                                                                                            # idler (above, touches the margins only)
    A(bx(20.5, 22.2, 44, 57, ZF + 0.5, ZF + 11), "jaw"); A(bx(-23, 22.2, 54.6, 57, ZF + 9, ZF + 13), "jaw")
    A(box(5, 5, 3, (15.5, 25, ZF + 2.8)), "sensor")
    A(box(6, 4, 7, (0, 20, ZF + 4.6)), "sensor")                                   # 12-19: photo-interrupter over the channel instead of the IR camera: sees a leader that is already out
    return I

def canister_items():
    d = bench_items(K.canister())
    z0, z1 = K.SEAT_Z + K.CAP_T, K.SEAT_Z + K.CAN_H - K.CAP_T; zt = K.SEAT_Z + K.CAN_H
    beak = "extrude2d([" + ", ".join(f"({f(x)}, {f(y)})" for x, y in beak_pts()) + f"], {f(z0)}, {f(z1)})"
    slot = K.bxl(K.X_LIP - 1, 1.0, K.BLADE_Y - 0.6, K.BLADE_Y + 0.35, z0 - 1, z1 + 1)                          # felt gap: film + blade
    d["can_lip"] = (f"{beak} | cut({slot}){BENCH2LOCAL}", "dark")
    d["can"] = (d["can"][0] + f" | cut({K.bxl(-9.3, 1.76, BEAK_IN + 0.05, 13.2, z0, z1)}{BENCH2LOCAL})", d["can"][1])     # round wall is open inside the beak
    hub = (f"pipe({f(K.STUB_R)}, 4.7, {f(SHORT_HUB)}, segs=48) | move{P(0, 0, zt + SHORT_HUB / 2)}{BENCH2LOCAL}", "dark")   # short hub
    return [d[k] for k in ("can", "can_lip", "can_caps")] + [hub], [d[k] for k in ("coil", "core")]

def _outline(xb, xe, with_tip=True):
    z0, z1 = K.Z_MID - K.BLADE_W / 2, K.Z_MID + K.BLADE_W / 2
    if not with_tip: return [(xb, z0), (xe, z0), (xe, z1), (xb, z1)]
    r = K.BLADE_W / 2; tip = [(xe - r + r * math.cos(math.radians(a)), K.Z_MID + r * math.sin(math.radians(a))) for a in range(-90, 91, 10)]
    return [(xb, z0)] + tip + [(xb, z1)]

ARC_R, ARC_A0 = 11.4, math.radians(98.0)       # inside the shell the blade runs between coil and shell (bench drawing)
def blade_items(d):
    """blade (+ tape) with its tip d mm past the mouth, station LS frame.  Straight through the beak, then round the coil."""
    by = K.BLADE_Y; y0, y1 = by - K.BLADE_T / 2, by + K.BLADE_T / 2
    xs, ys = ARC_R * math.cos(ARC_A0), ARC_R * math.sin(ARC_A0); lip_len = xs - K.X_LIP          # straight length inside the beak
    xb = K.X_LIP + d - BL; post = f"{BENCH2LOCAL} | move{P(0, CAN_Y, CZ)}"
    zb0, zb1 = K.Z_MID - K.BLADE_W / 2, K.Z_MID + K.BLADE_W / 2
    if d <= lip_len:
        xt = K.X_LIP + d
        tape = "union([" + ", ".join(K.bxl(xt - K.TAPE_L, xt - 3.0, y0 - K.TAPE_T, y0, a, b) for a, b in ((zb0 + 0.5, zb0 + K.TAPE_BAND), (zb1 - K.TAPE_BAND, zb1 - 0.5))) + "])"
        return [(K.prism_y(_outline(xb, xt), y0, y1) + post, "bladeblue"), (tape + post, "tape")]
    din = d - lip_len; n = max(1, int(round(din / 1.5))); dl = din / n; segs = []; tsegs = []
    for i in range(n):
        a = ARC_A0 - (i + 0.5) * dl / ARC_R
        segs.append(f"box({f(dl + 0.05)}, {f(K.BLADE_T)}, {f(K.BLADE_W)}) | rot(0, 0, {math.degrees(a) - 90:.3f}) | move{P(ARC_R * math.cos(a), ARC_R * math.sin(a), K.Z_MID)}")
        if (n - i) * dl <= K.TAPE_L:
            rt = ARC_R - K.BLADE_T / 2 - 0.15
            tsegs.append(f"box({f(dl + 0.05)}, 0.3, {f(K.BLADE_W - 2)}) | rot(0, 0, {math.degrees(a) - 90:.3f}) | move{P(rt * math.cos(a), rt * math.sin(a), K.Z_MID)}")
    ang = math.degrees(math.atan2(ys - by, 2.0)); ramp = f"box(2.1, {f(K.BLADE_T)}, {f(K.BLADE_W)}) | rot(0, 0, {ang:.3f}) | move{P(xs - 1.0, (ys + by) / 2, K.Z_MID)}"
    out = [("union([" + ", ".join([K.prism_y(_outline(xb, xs - 1.95, False), y0, y1), ramp] + segs) + "])" + post, "bladeblue")]
    if tsegs: out.append(("union([" + ", ".join(tsegs) + "])" + post, "tape"))
    return out

def bladecar(d=None):
    d = D_PARK if d is None else d; t = Y_LIP + d - BL                                  # blade tail
    return [(bx(-10, 10, t, t + 14, BLADE_Z + 0.075, BLADE_Z + 3.075), "stage"), (bx(-6.35, 6.35, t + 0.65, t + 13.35, BLADE_Z + 3.075, 74), "lc"),
            (bx(-10, 10, t - 1, t + 15, 74, 84), "gray"), (bx(10, 18, t + 2, t + 12, 75, 83), "guide")]   # arm, load cell, MGN block, nut

def scanhead(): return [(box(34, 26, 26, (0, 0, 0)), "dark"), (cyly(7, 14, (0, 18, 0)), "lensglass")]
def liquid():
    return [(f"box({DL + 4}, {2 * R + 20}, 16, at={P(DXc, DYc, DZc - R + 4)}) | intersect(cyl({R + 4.5}, {DL + 2}, axis=x, segs=96, at={P(DXc, DYc, DZc)})) "
             f"| cut(cyl({R + 0.2}, {DL + 6}, axis=x, segs=96, at={P(DXc, DYc, DZc)}))", "liquid")]

# ------------------------------------------------------------------ sculta helpers
def run(text, tag, stl=None, scene=True):
    p = os.path.join(TMP, tag + ".sculta"); open(p, "w", encoding="utf-8").write(text)
    cmd = SCULTA + ["eval"] + (["--scene"] if scene else []) + ["--unit", "mm"] + (["--out", stl] if stl else []) + [p]
    r = subprocess.run(cmd, cwd=B.ROOT, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if r.returncode != 0 or (stl and not os.path.exists(stl)): raise SystemExit(f"{tag}: {r.stdout[-1500:]} {r.stderr[-1500:]}")
    return r.stdout

def stl_b64(path):
    b = open(path, "rb").read(); n = struct.unpack("<I", b[80:84])[0]; assert len(b) == 84 + 50 * n, path
    v = np.frombuffer(b[84:], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))["v"].astype("<f4")
    return base64.b64encode(v.reshape(-1).tobytes()).decode(), n, v.reshape(-1, 3).min(0).round(2).tolist(), v.reshape(-1, 3).max(0).round(2).tolist()

def export_group(name, items):
    by = {}
    for e, m in items: by.setdefault(m, []).append(e)
    out = []
    for m, es in by.items():
        stl = os.path.join(TMP, f"{name}__{m}.stl")
        if os.path.exists(stl): os.remove(stl)
        run('units("mm")\n' + "\n".join(f"p{i:03d} = {e} | {M(m)}" for i, e in enumerate(es)) + "\n", f"{name}__{m}", stl)
        b64, n, lo, hi = stl_b64(stl); col, extra = C[m]
        a = re.search(r"alpha=([0-9.]+)", extra); me = re.search(r"metallic=([0-9.]+)", extra)
        out.append(dict(mat=m, color=col, alpha=float(a.group(1)) if a else 1.0, emissive="emissive" in extra, metal=float(me.group(1)) if me else 0.1, tris=n, lo=lo, hi=hi, b64=b64))
    print(name, len(out), "materials", sum(o["tris"] for o in out), "tris")
    return out

DSTEPS = [2.5 * k for k in range(1, int(D_MAX / 2.5) + 1)]
def export():
    G = {}
    G["static"] = export_group("static", static())
    G["lid"] = export_group("lid", lid()); G["drum"] = export_group("drum", drum())
    G["carriage"] = export_group("carriage", carriage())
    G["cradle"] = export_group("cradle", group_move(cradle(), -HINGE[0], 0, -HINGE[1]))
    G["jaw"] = export_group("jaw", group_move(jaw(), -JAW_H[0], 0, -JAW_H[1]))
    shell_, spool = canister_items()
    G["canister"] = export_group("canister", shell_); G["spool"] = export_group("spool", spool)
    G["bladecar"] = export_group("bladecar", bladecar()); G["blade_park"] = export_group("blade_park", blade_items(D_PARK))
    for d in DSTEPS: G[f"blade_{d:.1f}"] = export_group(f"blade_{d:.1f}", blade_items(d))
    G["scanhead"] = export_group("scanhead", scanhead()); G["liquid"] = export_group("liquid", liquid())
    meta = dict(DRUM=B.DRUM, R=R, DL=DL, PITCH=B.PITCH, TURNS=B.FILM_TURNS, X0=X0, XC0=XC0, ZF=ZF, CAN_Y=CAN_Y, CZ=CZ, Y_LIP=Y_LIP, Y_NIP=Y_NIP,
                FILM_Y=K.FILM_Y, XS=XS, BL=BL, D_MAX=D_MAX, D_WORK=D_WORK, HAND=HAND, MOUTH=-K.X_LIP, D_PARK=D_PARK, DSTEPS=[f"{d:.1f}" for d in DSTEPS],
                HINGE=HINGE, UPX=UPX, UPZ=UPZ, LX=LXm, LY=LYm, DECK=DECK, XSTEP=XSTEP, YSTEP=YSTEP, LID_O=LID_O, LID_OPEN=LID_OPEN, CH_Y0=CH_Y0,
                JAW_H=JAW_H, CAM_C=CAM_C, DZ=B.DZ, DX=B.DX, DY=B.DY, SCAN_Y=DYc - R - 36, BLADE_Z=BLADE_Z, CAP_R=K.CAP_R, SLV=SLV)
    p = os.path.join(OUT, "geometry.json"); json.dump(dict(meta=meta, groups=G), open(p, "w"))
    print("geometry.json", round(os.path.getsize(p) / 1e6, 2), "MB", len(G), "groups")

# ------------------------------------------------------------------ clearance checks
def solid(name, items, post=""):
    es = [e for e, m in items]
    return f"{name} = " + (es[0] if len(es) == 1 else "union([" + ", ".join(es) + "])") + post

def tip(e, deg): return roty_about(e, deg, *HINGE)

def can_solid(name, tilt=0.0, up=0.0, leader=False, flip=False, turn=0.0, xc=None):
    """canister in the sleeve.  tilt 0 = lying, 90 = upright; up = lifted that far out of the sleeve along its axis;
    flip = wrong end down; turn = rotation about its own axis.  xc None = LS frame at the origin (key test)"""
    sh, sp = canister_items(); items = sh + sp
    if leader: items = items + [(bx(-17.5, 17.5, K.X_LIP - 80, K.X_LIP, -K.FILM_Y + 0.05, -K.FILM_Y + 0.19), "film")]     # rides 0.1 over the tyres
    post = (" | rot(0, 0, 180)" if flip else "") + (f" | rot({turn:.2f}, 0, 0)" if turn else "") + f" | move{P(-up, CAN_Y, CZ)}"
    if tilt: post += f" | move{P(-HINGE[0], 0, -HINGE[1])} | rot(0, {tilt:.3f}, 0) | move{P(HINGE[0], 0, HINGE[1])}"
    if xc is not None: post += f" | move{P(xc, DYc, DZc)}"
    return solid(name, items, post)

DOG_BACK = 8.0                                  # the spring dog is pulled back this far while the sleeve is not lying
def pose(xc=XC0, tilt=0.0, jaw_deg=0.0, can=True, up=0.0, leader=False, d=None, lid_deg=0.0, drum_deg=180.0):
    """named solids of one machine state, all in the machine frame.  Parts that touch by design (hinge pins, rollers, the block
    on the lead screw, bearings) are separate small solids, so that EXPECT never has to excuse a whole assembly"""
    L = ['units("mm")']
    car = f" | move{P(xc, DYc, DZc)}"
    skip = ("shell", "tray", "air", "pumps", "pcb", "screen", "tank_water", "liquid", "waste", "waste_glass", "cart", "c_dev", "c_bl", "c_fix", "c_stab", "c_water")
    rails, bear = [e for e, m in base_rails()], [e for e, m in base_bearings()]
    base = [x for x in base_static() if x[1] not in skip]
    L.append(solid("deck", deck_items() + deck_fix())); L.append(solid("stage", stage_static()))
    L.append(solid("base", [x for x in base if x[0] not in rails and x[0] not in bear]))
    L.append(solid("rails", base_rails())); L.append(solid("dbear", base_bearings()))
    L.append(solid("drum", drum(), f" | rot({drum_deg:.2f}, 0, 0) | move{P(DXc, DYc, DZc)}"))
    C = carriage(); hinge = C[-3:]; C = C[:-3]
    block = [x for x in C if x[0] == SCREW_BLOCK]; rol = [x for x in C if x[1] in ("rollc", "tyre")]; dog = [x for x in C if x[1] == "arrow"]
    assert len(block) == 1 and len(rol) == 3 and len(dog) == 1
    body = [x for x in C if x not in block and x not in rol and x not in dog]
    L.append(solid("carriage", body, car)); L.append(solid("cblock", block, car)); L.append(solid("croller", rol, car)); L.append(solid("chinge", hinge, car))
    L.append(solid("dog", dog, (f" | move{P(-DOG_BACK, 0, 0)}" if tilt > 0.01 else "") + car))
    L.append(solid("cradle", [(tip(e, tilt), m) for e, m in cradle()], car))
    J = [(roty_about(e, jaw_deg, *JAW_H), m) for e, m in jaw()]
    L.append(solid("jawpin", J[:1], car)); L.append(solid("idler", [x for x in J if x[1] in ("rollc", "tyre")], car))
    L.append(solid("jaw", [x for x in J[1:] if x[1] not in ("rollc", "tyre")], car))
    L.append(solid("lid", [(rotx_about(e, lid_deg, 0, 0), m) for e, m in lid()], f" | move{P(*LID_O)}"))
    if can: L.append(can_solid("can", tilt, up, leader, xc=xc))
    if d is not None:
        stn = f" | move{P(XC0 + XS, DYc, DZc)}"
        bi = blade_items(d); L.append(solid("blade", bi[:1], stn)); L.append(solid("tape", bi[1:], stn)); L.append(solid("bladecar", bladecar(d), stn))
    return "\n".join(L) + "\n"

NAMES = ["deck", "stage", "base", "rails", "dbear", "drum", "carriage", "cblock", "croller", "chinge", "dog", "cradle", "jawpin", "idler", "jaw", "lid", "can", "blade", "tape", "bladecar"]
# contacts that exist by design.  Every entry is a mounting or a working contact between two SMALL solids, or a blade/film contact
EXPECT = {("cblock", "rails"), ("cblock", "carriage"), ("croller", "carriage"), ("chinge", "carriage"), ("dog", "carriage"), ("chinge", "cradle"),
          ("jawpin", "jaw"), ("jawpin", "carriage"), ("idler", "jaw"), ("idler", "croller"), ("dbear", "drum"), ("dbear", "base"), ("rails", "base"),
          ("tape", "can"), ("tape", "blade"), ("stage", "bladecar"), ("blade", "bladecar")}
def checks():
    t1 = lambda a: XC0 + B.PITCH * a / 360.0
    U = dict(tilt=90, jaw_deg=-100)
    cases = [
        ("insert_40", dict(U, up=40, lid_deg=LID_OPEN)), ("insert_15", dict(U, up=15, lid_deg=LID_OPEN)), ("loaded_open", dict(U, lid_deg=LID_OPEN)),
        ("lid_70", dict(U, lid_deg=-70)), ("lid_45", dict(U, lid_deg=-45)), ("lid_30", dict(U, lid_deg=-30)), ("lid_15", dict(U, lid_deg=-15)), ("lid_5", dict(U, lid_deg=-5)), ("loaded_shut", dict(U)),
        ("leader_in_40", dict(U, up=40, lid_deg=LID_OPEN, leader=True)), ("leader_loaded", dict(U, leader=True)),
        ("tip_75", dict(tilt=75, jaw_deg=-100)), ("tip_60", dict(tilt=60, jaw_deg=-100)), ("tip_45", dict(tilt=45, jaw_deg=-100)),
        ("tip_30", dict(tilt=30, jaw_deg=-100)), ("tip_15", dict(tilt=15, jaw_deg=-100)), ("tip_10", dict(tilt=10, jaw_deg=-100)), ("tip_5", dict(tilt=5, jaw_deg=-100)), ("tip_2", dict(tilt=2, jaw_deg=-100)), ("tip_0", dict(jaw_deg=-100)),
        ("tipL_75", dict(tilt=75, jaw_deg=-100, leader=True)), ("tipL_50", dict(tilt=50, jaw_deg=-100, leader=True)),
        ("tipL_25", dict(tilt=25, jaw_deg=-100, leader=True)), ("tipL_0", dict(jaw_deg=-100, leader=True)),
        ("jaw_80", dict(jaw_deg=-80)), ("jaw_65", dict(jaw_deg=-65)), ("jaw_50", dict(jaw_deg=-50)), ("jaw_35", dict(jaw_deg=-35)), ("jaw_20", dict(jaw_deg=-20)), ("jaw_12", dict(jaw_deg=-12)), ("jaw_ajar", dict(jaw_deg=-6)), ("jaw_closed", dict(drum_deg=0)),
        ("hook_350", dict(drum_deg=350)), ("hook_340", dict(drum_deg=340)), ("hook_325", dict(drum_deg=325)),
        ("turn1_350", dict(xc=t1(350), drum_deg=350, d=D_PARK)), ("turn1_340", dict(xc=t1(340), drum_deg=340, d=D_PARK)), ("turn1_325", dict(xc=t1(325), drum_deg=325, d=D_PARK)),
        ("move_30", dict(xc=XC0 + 30, jaw_deg=-6, d=D_PARK)), ("move_58", dict(xc=XC0 + 58, jaw_deg=-6, d=D_PARK)),
        ("pick_park", dict(xc=XC0 + XS, jaw_deg=-6, d=D_PARK)), ("pick_-40", dict(xc=XC0 + XS, jaw_deg=-6, d=-40)), ("pick_0", dict(xc=XC0 + XS, jaw_deg=-6, d=0)),
        ("pick_20", dict(xc=XC0 + XS, jaw_deg=-6, d=20)), ("pick_40", dict(xc=XC0 + XS, jaw_deg=-6, d=D_WORK)), ("pick_max", dict(xc=XC0 + XS, jaw_deg=-6, d=D_MAX)),
        ("handoff", dict(xc=XC0 + XS, jaw_deg=0, d=-HAND)),
        ("wind_60", dict(xc=XC0 + 60, d=D_PARK, drum_deg=40)), ("wind_100", dict(xc=XC0 + 100, d=D_PARK, drum_deg=200)),
        ("wind_end", dict(xc=XC0 + B.FILM_TURNS * B.PITCH, d=D_PARK, drum_deg=300)),
        ("back_up", dict(U, lid_deg=LID_OPEN, d=D_PARK)),
        ("rest_shut", dict(tilt=90, jaw_deg=0, d=D_PARK)), ("rest_jaw_50", dict(tilt=90, jaw_deg=-50)),
    ]
    names = NAMES
    only = sys.argv[2].split(',') if len(sys.argv) > 2 else None
    if only: cases = [c for c in cases if any(c[0].startswith(o) for o in only)]
    rows = []
    for tag, kw in cases:
        sc = pose(**kw); have = [n for n in names if re.search(rf"^{n} = ", sc, re.M)]
        q = [f"clearance({a}, {b})" for i, a in enumerate(have) for b in have[i + 1:]]
        out = run(sc + "\n".join(q) + "\n", "chk_" + tag)
        for l in out.splitlines():
            if l.startswith("query: clearance("):
                a, b = [x.strip() for x in l.split("clearance(")[1].split(")")[0].split(",")]
                stt = l.split("):")[1].strip().split()[0]
                md = float(l.split("min_dist=")[1].split()[0].rstrip(",)")) if "min_dist=" in l else None
                rows.append(dict(case=tag, a=a, b=b, status=stt, min_dist=md, line=l.strip()))
        print(tag, len(q), "queries", flush=True)
    ks = {} if only else key_sweep()
    lying = {t for t, kw in cases if kw.get('tilt', 0) == 0}                     # the dog sits in the spool only then
    def exp(r):
        pr = {r['a'], r['b']}
        return (r['a'], r['b']) in EXPECT or (r['b'], r['a']) in EXPECT or (pr == {'dog', 'can'} and r['case'] in lying)
    bad = [r for r in rows if r["status"] != "CLEAR" and not exp(r)]
    ok = sorted((r for r in rows if r["status"] == "CLEAR" and r["min_dist"] is not None and not exp(r)), key=lambda r: r["min_dist"])
    seen = set(); tight = []
    for r in ok:
        if (r["a"], r["b"]) in seen: continue
        seen.add((r["a"], r["b"])); tight.append({k: r[k] for k in ("case", "a", "b", "min_dist")})
    json.dump(dict(n_queries=len(rows), n_cases=len(cases), problems=bad, tightest=tight[:30], key_sweep={str(k): v for k, v in ks.items()},
                   expected_contacts=sorted(map(list, EXPECT))), open(os.path.join(OUT, "checks_part.json" if only else "checks_v2.json"), "w"), indent=1)
    print("queries", len(rows), "cases", len(cases), "problems", len(bad))
    for r in bad: print("  PROBLEM", r["case"], r["a"], r["b"], r["line"][-90:])
    for t in tight[:28]: print("  tight", t["case"], t["a"], t["b"], t["min_dist"])

def key_sweep():
    """the keyed sleeve: the right end down fits near one angle only, the wrong end down fits at no angle.
    The wrong end is also tried pushed sideways by the full play in four directions (it may sit anywhere in the bore)"""
    res = {}
    for c in (KEY_C, 0.6, 0.8, 1.0, 1.2):
        L = ['units("mm")', solid("key", cradle(c)[:1])]; q = []
        for a in range(0, 360, 5):
            n = f"u{a:03d}"; L.append(can_solid(n, turn=a)); q.append(n)
        for a in (-3, -2, -1, 1, 2, 3):
            n = f"w{a + 3}"; L.append(can_solid(n, turn=a)); q.append(n)
        offs = [(0.0, 0.0)] + [(c * 0.9 * math.cos(k * math.pi / 2), c * 0.9 * math.sin(k * math.pi / 2)) for k in range(4)]
        if c not in (KEY_C, 1.0): offs = offs[:1]                                # side play tried at the design clearance and at 1.0
        for io, (oy, oz) in enumerate(offs):
            for a in range(0, 360, 2):
                n = f"d{io}_{a:03d}"; L.append(can_solid(n, flip=True, turn=a) .rstrip("\n") + f" | move{P(0, oy, oz)}"); q.append(n)
        out = run("\n".join(L) + "\n" + "\n".join(f"clearance(key, {n})" for n in q) + "\n", f"key_c{int(c * 10):02d}")
        fit = {}
        for l in out.splitlines():
            if l.startswith("query: clearance(key,"):
                n = l.split("clearance(key,")[1].split(")")[0].strip(); st = l.split("):")[1].strip().split()[0]
                md = float(l.split("min_dist=")[1].split()[0].rstrip(",)")) if "min_dist=" in l else 0.0
                fit[n] = (st == "CLEAR", md)
        assert len(fit) == len(q), (len(fit), len(q))                         # every query answered
        upfit = [int(n[1:]) for n, v in fit.items() if n[0] == "u" and v[0]]; dnfit = [n for n, v in fit.items() if n[0] == "d" and v[0]]
        wob = [int(n[1:]) - 3 for n, v in fit.items() if n[0] == "w" and v[0]]
        res[c] = dict(right_way_fits_at=upfit, gap=fit["u000"][1], wrong_way_fits_at=dnfit, small_turn_ok=sorted(wob), n_queries=len(q))
        print(f"sleeve clearance {c}: right way fits at {upfit} deg (gap {fit['u000'][1]:.3f}), small turns that still fit {sorted(wob)}; wrong end down fits at {dnfit} ({len(q)} queries)", flush=True)
    assert res[KEY_C]["right_way_fits_at"] == [0] and not any(r["wrong_way_fits_at"] for r in res.values()), "key does not work"
    return res

if __name__ == "__main__":
    what = sys.argv[1] if len(sys.argv) > 1 else "all"
    if what in ("export", "all"): export()
    if what in ("checks", "all"): checks()
    if what == "key": key_sweep()
