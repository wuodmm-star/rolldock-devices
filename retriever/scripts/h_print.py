"""Hand-held leader retriever, print set v2 (12-26, after the three-seat review; v1 is kept as h_print_h1_before_tribunal.py.bak and print/h1).
The user's decisions stay: the cassette lies in the open in front of the body, held only at its two ends; cassette in, press once;
the method is the lab machine's (Noritsu SB-3), nothing invented blind.
What v1 got wrong (review/tribunal_1226/VERDICT.md):
  * two narrow steel blades pushed in one after the other cannot catch the film end: the end has to run INTO a gap between a tongue on
    the shell wall and a second tongue whose tip stands off it, while the spool is turned in the feed direction (US 4047653, the
    Kaiser 204132 instruction sheet, the Noritsu patent US 4283021);
  * the cassette dummy was not an ISO 1007 cassette (film plane, lip, long hub, cross bar depth), nothing stopped the shell from turning;
  * strokes needed more than the servo's 300 degrees, the pinions sat on nothing, no sensor told whether the leader had come out;
  * servo ear holes were drawn 27.8 apart (the maker's drawing says 28.5), the horns were not in the model at all.
v2: lower tongue = printed sheet 0.24 x 29.4 mm, goes 64 mm in (lies on about 2/3 of the shell wall); upper tongue = printed sheet
10 mm wide that stops just inside the mouth; two 0.24 mm bumps on the lower tongue hold the upper tip off it = the gap the film end
runs into.  Each tongue is ONE part with its own rack; the pinions sit on the servos' stock cross horns and run with a stub in the floor.
The cassette drops into a cradle: lip on a ledge (datum for the film plane), lip tip against the nozzle face, two posts in front,
long hub on a slotted boss on servo C, flat end pushed by a printed hairpin spring.  An infrared slot sensor (ITR9606) sees the leader.
Servos = Feetech SCS0009 by the maker's specification sheet (2020-11-23): ear screws, cross horn (about 21 across), lead out of the end
next to the shaft, each one comes with a small 3-socket board and a 3-wire link cable.
Frame: x = cassette axis (long hub at +x), cassette axis = origin, mouth toward -y, z up; the body lies behind the mouth (-y).
  python scripts/h_print.py           -> print/h2/*.stl, parts.json, web/print.json (+ stow.json for the dark box's page)
  python scripts/h_print.py check     -> clearance check (home position + tongues pushed in)
  python scripts/h_print.py stow      -> the machine put away on top of the dark box: clearance check + how easily the stack falls"""
import os, sys, math, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, "D:/RollDock_V3/variants/C_darkbox/scripts")
import machine_v3 as M3
from labkit import Kit, P, bx, box, cylx, cyly, cylz
from c_print import read_stl, mesh_report, U, C, poly, prism_yz, arc, HORN, FIT, SERVO, overlap, DOCK_X, SIDE_MAG, HOOD_TOP

ROOT = os.path.dirname(HERE)
OUT = os.path.join(ROOT, "print", "h2"); os.makedirs(OUT, exist_ok=True)
WEB = os.path.join(ROOT, "web")
K = Kit(OUT, M3.C)
rad = math.radians

X_L, X_R, Y_B, Y_F, Z0 = -51.75, 67.25, -157.0, 15.5, -19.5     # outside of the tray.  119 wide since 12-27 (107.5 before): as wide as the dark box's tank is long, see "put away" below
XS_L = -43.5                                   # inner face of the left arm's wall: the spring's fixed leg lies against it (where the outer wall was before the shell was widened)
W = 2.5
ZL = -12.55                                    # ledge the cassette lip lies on (outer lip face = 12.45..12.65 from the axis by ISO 1007)
ZC0 = ZL + 0.72; ZC1 = ZC0 + 0.95              # floor and roof of the tongue channel: its middle is 1.2 above the ledge = where the two velvets meet
TS, TB = 0.24, 4.0                             # sheet = two layers of 0.12; bar (with the rack) thickness
TB2 = 3.5                                      # the upper bar is half a millimetre lower: the horn of its pinion turns above it
ZD1 = -5.5                                     # top of the deck slab = top of the tray walls
NOZ, NZB = -13.0, -22.0                        # nozzle face (the lip tip ends 0.25 before it); back of the nozzle zone
TIP0 = -14.0                                   # both tongue tips at home: 1 mm inside the nozzle
S1, S2, PARK = 64.0, 26.0, 12.5                # travel of the lower tongue; most the upper one can do; where the upper one waits (tip 3 mm inside the round room)
LX0, LX1 = -16.0, 13.4                         # lower sheet (the film is -17.5..17.5; the strip 14..17.5 stays free for the sensor)
BX0, BX1 = 9.5, 21.5                           # its bar: outside the upper tongue, on the last 3.9 mm of the sheet
YB1 = NZB - 0.5 - S1; LB1 = S1 + 3.0           # front end of the lower bar at home, its length
NA, NB = 28, 12                                # pinion teeth (module 1): 64 mm = 262 deg, 26 mm = 248 deg, waiting place 119 deg (the servo has 300)
XA, YA = BX1 + 1.25 + NA / 2 + 0.1, YB1 - 1.5
UX0, UX1 = -1.0, 9.0                           # upper sheet: inside the narrow factory leader (-5.5..17.5)
UB0, UB1 = -22.5, -16.5                        # its bar, beside the lower sheet
YB2 = NZB - 6.5 - S2 - 16.0; LB2 = S2 + 3.0    # front end of the upper bar at home: 57 mm behind the mouth, a pulled-out leader never reaches it
XB, YB = UB0 - 1.25 - NB / 2 - 0.1, YB2 - 1.5
YBUMP = TIP0 - (S1 - PARK + 3.0)               # the two bumps on the lower sheet: 3 mm behind the upper tip when both are in place
SV = -2.7                                      # top of the output boss of servos A and B (shaft down); the horn plate ends 4.4 below it, above the bars
ZPT = SV - 2.9                                 # top of the pinions
ZG = ZC0 + TB + 0.4                            # ceiling of the lower bar's groove in the deck (a 15 mm bridge when printed: 0.4 for its sag)
ZG2 = ZC0 + TB2 + 0.4                          # ceiling of the upper bar's groove
ZCEIL = ZPT + 0.8                              # ceiling of the two pinion rooms: the horn may sit half a millimetre higher or lower on the shaft than assumed
C_TOP = 33.6                                   # top of the output boss of servo C (shaft toward -x on the cassette axis)
EARX = C_TOP + 8.45 + FIT                      # the screw blocks behind the ears of servo C begin here
CAS = dict(x0=-21.5, x1=21.9, hub=4.3, r=12.65)
BAY_L = -31.0                                  # left wall of the open bay: the cassette can be pushed 8 mm to the left, the fork needs 6.5
ZSEN = (ZC0 + ZC1) / 2                         # slot sensor: its 5 mm gap straddles the channel, beam at x 15.45..17.55
DX0, DX1, DY0 = X_L + W + FIT, X_R - W - FIT, Y_B + W + FIT
POSTS = [(-36.0, -147.0), (51.0, -147.0), (2.0, -34.0)]          # lid screws
DSCREW = [(-38.0, -125.0), (-38.0, -28.0), (52.0, -125.0), (27.0, -30.0)]      # deck screws
BTN, LED = (2.0, -60.0), (-12.0, -60.0)       # 12-27: 10 further back (was -50): put away with the back end down, the button must stand below the dark box hood's skirt
ZT = 25.5
BRD = dict(x0=-25.0, x1=35.0, y0=-154.4, y1=-114.4, z0=-2.0)     # stock 4 x 6 cm perfboard (40 x 60 x 1.6, 14 x 20 holes, 2 mm corner holes about 35.2 x 55.2 apart)
X_USB = BRD["x0"] + 5.87 + 2.54 * 9                              # the ESP32-C3 SuperMini sits on hole columns 7 and 13: its USB-C socket is the power inlet
STUD = [(BRD["x0"] + 2.4, BRD["y1"] - 2.4), (BRD["x1"] - 2.4, BRD["y0"] + 2.4), (BRD["x0"] + 2.4, BRD["y0"] + 2.4), (BRD["x1"] - 2.4, BRD["y1"] - 2.4)]   # screw, slotted screw, rest, rest
CROSS = 25.0                                   # length of the slots for the cross horn (the stock horn is about 21 across)
# Put away (12-27).  The user: the two small machines together must make ONE BLOCK ("要么在侧边，要么缩小当盖子，要么放大暗盒"); lying across
# the dark box's hood this one looked wrong.  Chosen: at the side.  The machine stands on its front end against the dark box's plain long side,
# top face toward the tank.  It is 172.5 long = the dark box's height (the hood was made 10 higher for this) and its shell is 119 wide = the
# tank's length (the works inside are where they were).  The open room in front of the lid, over the cassette bay, then is a low tunnel along
# the tank wall: the hose nipple stands in it.  Two magnets 8 x 2 under the lid's top hold it to two pads on the tank wall (c_print.SIDE_MAG).
# Nothing is joined for working: each machine is used on its own.
XM = (X_L + X_R) / 2
# 12-27 night, the user: "取片器的上下颠倒" -> put away it now stands on its BACK end (the full flat end), the open cassette bay is up
MAG_Y = -71.5; MAG_X = [XM - 52.25, XM + 52.25]                  # the two magnets under the lid's top (85.5 from the back end = the height of the tank's two pads)
DOCK = (DOCK_X - 25.5, -70.5 - XM, -104.0 - Y_B)                 # machine frame -> dark box frame: (x, y, z) -> (z + DOCK[0], x + DOCK[1], y + DOCK[2]); 25.5 = top of the lid (ZT)
def dock_move(): return f" | rot(90, 0, 0) | rot(0, 0, 90) | move{P(*DOCK)}"
assert abs((Y_F - Y_B) - (104.0 + HOOD_TOP)) < 1e-6 and abs((X_R - X_L) - 119.0) < 1e-6                     # as tall as the dark box, as wide as its tank is long
assert sorted((round(x + DOCK[1], 3), round(MAG_Y + DOCK[2], 3)) for x in MAG_X) == sorted((round(y, 3), round(z, 3)) for y, z in SIDE_MAG)
STOW_JSON = "D:/RollDock_V3/variants/C_darkbox/web/c/stow.json"  # what the dark box's page draws at its side (written by export())
STOW_SHOW = ["01_tray", "02_deck", "03_lid", "08_fork", "09_pad_spring", "buy_servo_c", "buy_horn_c", "buy_button"]     # the parts one can see from outside

def prism_xy(pts, z0, z1): return f"extrude2d({poly(pts)}, {z0:.3f}, {z1:.3f})"
def mvd(e, dy): return e + (f" | move{P(0, dy, 0)}" if dy else "")
def rack_pts(xr, sgn, y0, y1, yref, add=1.0, thin=0.12):
    """rack teeth, module 1, growing from the bar face x = xr; a tooth GAP is centred on yref (the pinion has a tooth there).
    thin: each flank set back by this much (printed teeth come out fat; with the 0.1 of extra centre distance about 0.4 mm of play in all).
    add: height of the teeth above the pitch line.  The 12-tooth pinion has straight flanks below its base circle (radius 5.64): a full-height
    rack tooth would dig into them, so its rack gets teeth 0.75 high (no interference up to 12 x sin(20)^2 / 2 = 0.70 past the pitch circle)."""
    p = math.pi; t20 = math.tan(rad(20)); a, b = p / 4 + 1.25 * t20 - thin, p / 4 - add * t20 - thin; pts = []; h = 1.25 + add
    k = math.ceil((y0 + 0.2 + a - yref) / p - 0.5)
    while yref + (k + 0.5) * p + a <= y1 - 0.2:
        yc = yref + (k + 0.5) * p; pts += [(xr, yc - a), (xr + sgn * h, yc - b), (xr + sgn * h, yc + b), (xr, yc + a)]; k += 1
    return pts

# ---------------------------------------------------------------------------------------------------------------- tongues
def tongue_low(dy=0.0, bumps=True):
    ya = YB1 - LB1
    sheet = prism_xy([(LX0, ya), (LX1, ya), (LX1, TIP0 - 12), (7.0, TIP0), (-9.0, TIP0), (LX0, TIP0 - 12)], ZC0 + 0.02, ZC0 + TS)
    bar = prism_xy([(BX0, ya), (BX1, ya)] + rack_pts(BX1, 1, ya, YB1, YA) + [(BX1, YB1), (BX0, YB1)], ZC0 + 0.02, ZC0 + TB)
    bump = [f"cone(1.3, 0.5, {TS}) | move{P(x, YBUMP, ZC0 + 1.5 * TS - 0.01)}" for x in (1.5, 6.5)] if bumps else []
    return mvd(U(sheet, bar, *bump), dy)
def tongue_up(dy=0.0):
    yr = YB2 - LB2; z0 = ZC0 + TS + 0.02                                                                   # (0.02: drawn just clear of what it lies on, so that the check tells touching from cutting)
    sheet = prism_xy([(UX0, YB2 - 12), (UX1, YB2 - 12), (UX1, TIP0 - 2), (UX1 - 2, TIP0), (UX0 + 2, TIP0), (UX0, TIP0 - 2)], z0, z0 + TS)
    web = bx(UB0, UX1, YB2 - 12, YB2, z0, z0 + TS)
    bar = prism_xy([(UB1, yr), (UB1, YB2), (UB0, YB2)] + rack_pts(UB0, -1, yr, YB2, YB, add=0.75)[::-1] + [(UB0, yr)], z0, ZC0 + TB2)
    return mvd(U(sheet, web, bar), dy)

def pinion(n, xc, yc, zb, stub_r, disc=0.0):
    """gear on the servo's stock cross horn: the horn plate lies in a cross slot in the top face, an M2 x 6 machine screw goes up through the
    pinion and the horn into the shaft; a stub under the gear runs in a hole in the tray floor (the pinion cannot bend away from the rack).
    The slot is 1.7 deep and ends 0.5 above the top of the rack: the teeth that work are whole.
    disc: for a gear smaller than the horn, a disc round the horn at the level of the slots (four sectors): the part then stands on the bed
    with a wide face instead of four tooth stumps, and the horn's arms are enclosed."""
    h = ZPT - zb; zs = ZPT - 0.8; L = CROSS + (1.5 if disc else 0.0)
    s = U(f"gear({n}, module=1, h={h:.3f}, bore=0) | move{P(xc, yc, (ZPT + zb) / 2)}", cylz(stub_r, 2.7, (xc, yc, zb - 1.3)),
          *([cylz(disc, 1.65, (xc, yc, ZPT - 0.825))] if disc else []))
    return C(s, box(L, HORN["arm_w"], 1.7, (xc, yc, zs)), box(HORN["arm_w"], L, 1.7, (xc, yc, zs)), cylz(HORN["hub_r"], 1.7, (xc, yc, zs)),
             cylz(1.15, 20, (xc, yc, ZPT - 8)), cylz(2.1, ZPT - 3.1 - (zb - 3), (xc, yc, (ZPT - 3.1 + zb - 3) / 2)))
def pinion_a(): return pinion(NA, XA, YA, ZC0 + 0.15, 3.0)
def pinion_b(): return pinion(NB, XB, YB, ZC0 + TS + 0.15, 3.0, disc=CROSS / 2 + 0.1)

# ---------------------------------------------------------------------------------------------------------------- tray
REST = [(-21.0, -17.0), (10.0, 14.0)]          # under the two ends of the cassette body (the right one also carries it while it is pushed to the left)
def tray():
    I = [bx(X_L, X_R, Y_B, Y_F, Z0, ZC1),                                                                  # slab up to the level the deck lies on
         bx(X_L, X_L + W, Y_B, NOZ, ZC1 - 0.1, ZD1), bx(X_R - W, X_R, Y_B, NOZ, ZC1 - 0.1, ZD1), bx(X_L, X_R, Y_B, Y_B + W, ZC1 - 0.1, ZD1),
         bx(X_L, BAY_L - 0.5, NOZ, Y_F, ZC1 - 0.1, -5.1), bx(X_L, XS_L, NOZ - 0.1, Y_F, -5.2, 6.0), bx(X_L, BAY_L - 0.5, Y_F - W, Y_F, -5.2, 6.0),    # left arm: the spring lies on it
         bx(31.0, X_R, -24.2, Y_F, ZC1 - 0.1, -6.1),                                                       # right arm: servo C lies on this block
         bx(31.0, 33.4, NOZ, Y_F, -6.2, 6.15), bx(59.3, X_R, NOZ - 0.1, Y_F, -6.2, 6.15), bx(31.0, X_R, 11.0, Y_F, -6.2, 6.15)]
    I += [bx(EARX, EARX + 5.0, y0, y1, -6.2, 6.0) for y0, y1 in ((-22.4, -17.65), (6.25, 11.1))]             # screw blocks behind the two ears of servo C
    cuts = [bx(BAY_L, 31.0, NOZ, Y_F + 1, -13.6, 40),                                                       # the open bay for the cassette
            bx(LX0 - 0.3, 24.2, Y_B + W, NZB, ZC0, ZC1 + 1), bx(LX0 - 0.3, 18.5, NZB - 0.1, NOZ + 0.1, ZC0, ZC1 + 1),      # floor the sheets slide on; through the nozzle only as wide as the film
            bx(-25.2, LX0 - 0.29, YB2 - LB2 - 1.5, NZB - 5.5, ZC0 + TS, ZC1 + 1),                           # step the upper bar runs on (one sheet higher)
            bx(-18.6, LX0 - 0.29, NZB - 5.6, NOZ + 0.1, ZC0 + TS, ZC1 + 1),                                 # the film is 1.5 wider than the lower sheet on this side: way out for its edge
            cylz(NA / 2 + 1.6, 6, (XA, YA, ZC0 - 0.35 + 3)), cylz(3.3, 3.0, (XA, YA, ZC0 - 1.45)),          # room for the pinions + holes for their stubs
            cylz(NB / 2 + 1.6, 6, (XB, YB, ZC0 + TS - 0.35 + 3)), cylz(3.3, 3.0, (XB, YB, ZC0 + TS - 1.45)),
            bx(13.9, 24.15, -20.6, -14.4, -18.6, ZC1 + 1), bx(24.1, 29.5, -20.6, -14.4, -18.6, ZC1 + 1),    # slot sensor (lower half) + the shaft its four wires go up through
            bx(30.9, 33.5, -4.7, 4.7, 0, 7), cylx(4.7, 2.6, (32.2, 0, 0)),                                  # U-slot for the horn hub of servo C
            cylx(2.6, 2.6, (32.2, 8.55, 0)),                                                                # the screwdriver for the front ear screw comes through here
            bx(52.5, 58.9, -24.3, 11.0, -8.7, -6.0),                                                        # the lead of servo C leaves at its front end and runs back under it
            cylz(0.85, 7, (-39.5, 8.4, -8.5))]
    cuts += [cylx(0.85, 5.2, (EARX + 2.5, y, 0)) for y in (-19.95, 8.55)]                                    # pilot holes for the two ear screws (28.5 apart)
    cuts += [cylz(0.85, 8, (x, y, ZC1 - 3.9)) for x, y in DSCREW]
    add = [bx(BAY_L, 22.5, NOZ - 0.1, -9.6, -13.7, ZL)]                                                     # ledge under the lip
    for x0, x1 in REST:
        add += [prism_yz([(0.0, -13.7), (6.0, -13.7)] + arc(12.75, -62, -90), x0, x1),                      # rest under the body
                bx(x0, x1, 12.85, Y_F, -13.7, 3.0)]                                                         # post in front: takes the push of the tongues
    return U(C(U(*I), *cuts), *add)

# ---------------------------------------------------------------------------------------------------------------- deck
def ped(xs, ys):
    """seat of a servo that stands shaft down: the two ears lie on the frame and are screwed to it, the boss hangs 0.2 above the floor"""
    return C(bx(xs - 8.6, xs + 8.6, ys - 22.6, ys + 11.4, ZD1 - 0.1, SV + 6.85), bx(xs - 6.25, xs + 6.25, ys - 17.6, ys + 6.2, SV - 0.2, SV + 8),
             cylz(0.85, 5, (xs, ys - 19.95, SV + 4.45)), cylz(0.85, 5, (xs, ys + 8.55, SV + 4.45)))
def deck():
    bz = BRD["z0"]
    I = [bx(DX0, DX1, DY0, NOZ, ZC1, ZD1), bx(-20.0, 30.8, NZB, NOZ, ZD1 - 0.1, -3.0),                      # slab (its underside is the channel roof) + the higher block over the nozzle
         cylz(17.6, SV - 0.2 - ZD1 + 0.1, (XA, YA, (SV - 0.2 + ZD1 - 0.1) / 2)),                           # plate over pinion A
         bx(DX0, XB + 14.6, YB - 14.6, YB + 14.6, ZD1 - 0.1, ZCEIL + 1.0),                                 # roof over the horn of pinion B
         ped(XA, YA), ped(XB, YB)]
    I += [cylz(4.0, 10 - ZD1 + 0.1, (x, y, (10 + ZD1 - 0.1) / 2)) for x, y in POSTS]
    I += [cylz(2.6, bz - ZD1 + 0.1, (x, y, (bz + ZD1 - 0.1) / 2)) for x, y in (STUD[0], STUD[3])]            # the board lies on four studs
    I += [bx(x - 3.0, x + 3.0, DY0, y + 2.6, ZD1 - 0.1, bz) for x, y in (STUD[1], STUD[2])]
    dg = (BRD["x1"] - BRD["x0"] - 4.8, BRD["y0"] - BRD["y1"] + 4.8); dl = math.hypot(*dg)
    cuts = [bx(BX0 - 0.3, 24.2, DY0 - 1, NZB, ZC1 - 1, ZG),                                                 # groove the lower bar runs in
            bx(-25.2, UB1 + 0.3, YB2 - LB2 - 1.5, YB2 + S2 + 0.5, ZC1 - 1, ZG2),                            # groove of the upper bar
            cylz(NA / 2 + 1.6, ZCEIL - (ZC1 - 1), (XA, YA, (ZCEIL + ZC1 - 1) / 2)),                         # room for pinion A with its horn inside
            cylz(CROSS / 2 + 0.6, ZCEIL - (ZC1 - 1), (XB, YB, (ZCEIL + ZC1 - 1) / 2)),                      # room for pinion B: as wide as its horn disc, open downward (supports come out)
            cylz(4.6, 6, (XA, YA, SV - 2)), cylz(4.6, 6, (XB, YB, SV - 2)),
            bx(30.8, DX1 + 1, -24.4, NOZ + 1, ZC1 - 1, 10),                                                 # corner left free for servo C
            bx(13.9, 24.15, -20.6, -14.4, ZC1 - 1, -4.2), bx(24.1, 29.5, -20.6, -14.4, ZC1 - 1, 0),         # slot sensor (upper half) + wire shaft
            cylz(0.85, 5.5, (STUD[0][0], STUD[0][1], bz - 2.65))]                                           # board screw 1 ...
    cuts += [cylz(0.85, 5.5, (STUD[1][0] - dg[0] / dl * k, STUD[1][1] - dg[1] / dl * k, bz - 2.65)) for k in (-1.2, -0.6, 0.0, 0.6, 1.2)]     # ... screw 2 in a slot that points at screw 1: boards differ by a millimetre
    cuts += [cylz(0.85, 8.2, (x, y, 6.0)) for x, y in POSTS]
    for x, y in DSCREW: cuts += [cylz(1.15, 10, (x, y, -8)), cylz(2.1, 1.6, (x, y, ZD1 - 0.79))]
    if XB - CROSS / 2 - 0.6 - DX0 < 1.0: cuts.append(bx(DX0 - 1, DX0 + 1.0, YB - 4.2, YB + 4.2, ZC1 - 1, ZCEIL))   # where the room of pinion B comes within a millimetre of the deck's edge: a clean window instead of a paper-thin wall (not with the 119 shell)
    return C(U(*I), *cuts)

def lid():
    I = [C(bx(X_L, X_R, Y_B, -14.0, ZD1, ZT), bx(X_L + 2.0, X_R - 2.0, Y_B + 2.0, -16.5, ZD1 - 1, ZT - 2.0))]
    I += [cylz(4.0, ZT - 2.0 - 10.0 + 0.1, (x, y, (ZT - 2.0 + 10.0 + 0.1) / 2)) for x, y in POSTS]
    I += [cylz(6.0, 1.3, (x, MAG_Y, ZT - 2.0 - 0.6)) for x in MAG_X]                                         # rings under the top for the two holding magnets ..
    cuts = [cylz(4.1, 2.6, (x, MAG_Y, ZT - 0.6 - 1.3)) for x in MAG_X]                                       # .. their pockets: 0.6 of skin left on the outside, glued in from inside
    cuts += [bx(-43.8, -21.5, -17, -13, ZD1 - 1, 5.6), bx(-21.5, 31.0, -17, -13, ZD1 - 1, -2.9), bx(31.0, 59.3, -17, -13, ZD1 - 1, 6.6),     # front: doorways for the spring and for servo C
            cylz(6.1, 4, (BTN[0], BTN[1], ZT - 1)), cylz(1.55, 4, (LED[0], LED[1], ZT - 1)),
            bx(X_USB - 7.0, X_USB + 7.0, Y_B - 1, Y_B + 3, 1.3, 9.3)]                                       # the USB-C plug goes through the back wall into the ESP32 board
    for x, y in POSTS: cuts += [cylz(1.2, 6, (x, y, 12.5)), cylz(2.3, ZT - 14.0 + 1, (x, y, (ZT + 1 + 14.0) / 2))]
    return C(U(*I), *cuts)

# ---------------------------------------------------------------------------------------------------------------- cassette ends
def fork():
    """on the stock cross horn of servo C (disc radius 12: one millimetre clear of the nozzle face).  Disc against the end of the long hub (that sets the film sideways),
    slotted boss 8.8 in the hub's bore (ISO 1007: bore 9.2 or more; the driving bar is 2.1 thick or less and begins 2.0..4.2 below the hub end)"""
    xs = C_TOP - 2.9
    s = U(cylx(12.0, xs - 26.2, ((xs + 26.2) / 2, 0, 0)), cylx(4.4, 5.1, (26.25 - 2.55, 0, 0)), f"cone(3.6, 4.4, 1.5) | rot(0, 90, 0) | move{P(20.45, 0, 0)}")
    hz = xs - 0.8
    return C(s, box(5.4, 10, 2.6, (22.2, 0, 0)), cylx(1.15, 14, (26, 0, 0)), cylx(2.1, xs - 3.0 - 19.0, ((xs - 3.0 + 19.0) / 2, 0, 0)),
             box(1.7, HORN["arm_w"], CROSS, (hz, 0, 0)), box(1.7, CROSS, HORN["arm_w"], (hz, 0, 0)), cylx(HORN["hub_r"], 1.7, (hz, 0, 0)))
def pad_spring(d=0.0):
    """printed hairpin: pushes the flat end of the cassette toward the fork.  It gives 12 mm, so the hub can be lowered beside the fork and
    the fork finds the driving bar by itself when the servo turns.  Two legs 1.6 x 10, 36 and 40 long (PETG: strain below 1 %).
    d: only for the page - the free leg drawn pushed back by d (4.2 with a cassette in place, 11 while one is being put in); printed with d = 0"""
    leg2 = prism_xy([(-25.1, -36.1), (-23.5, -36.1), (-23.5 - d, 4.0), (-25.1 - d, 4.0)], -5, 5)
    return C(U(bx(-43.3, -35.7, 4.0, 12.8, -5, 5), bx(-43.3, -41.7, -36, 4.1, -5, 5), bx(-43.3, -23.5, -38, -36, -5, 5), leg2,
               bx(-23.6 - d, -18.5 - d, -4, 4, -5, 5), f"cone(4.2, 2.0, 1.2) | rot(0, 90, 0) | move{P(-17.9 - d, 0, 0)}"),
             cylz(1.15, 12, (-39.5, 8.4, 0)), cylz(2.1, 6.2, (-39.5, 8.4, 1.91)))                           # M2 x 10 self-tapping screw, head sunk 6 mm: 3.8 of block under it, 6 in the tray

# ---------------------------------------------------------------------------------------------------------------- bought parts (dummies)
def servo_ab(xs, ys): return SERVO + f" | rot(90, 0, 0) | move{P(xs, ys, SV + 14.5)}"
def servo_c(): return SERVO + f" | rot(0, 0, -90) | rot(-90, 0, 0) | rot(180, 0, 0) | move{P(C_TOP + 14.5, 0, 0)}"
def horn_ab(xc, yc):
    """stock cross horn, drawn at the biggest size the slots take minus 0.1 all round"""
    z = ZPT - 0.85
    return U(box(CROSS - 0.4, HORN["arm_w"] - 0.2, 1.5, (xc, yc, z)), box(HORN["arm_w"] - 0.2, CROSS - 0.4, 1.5, (xc, yc, z)), cylz(HORN["hub_r"] - 0.1, SV - 0.3 - (ZPT - 1.6), (xc, yc, (SV - 0.3 + ZPT - 1.6) / 2)))
def horn_c():
    x = C_TOP - 2.9 - 0.85
    return U(box(1.5, HORN["arm_w"] - 0.2, CROSS - 0.4, (x, 0, 0)), box(1.5, CROSS - 0.4, HORN["arm_w"] - 0.2, (x, 0, 0)), cylx(HORN["hub_r"] - 0.1, 4.2, (C_TOP - 0.3 - 2.1, 0, 0)))
def cassette():
    """ISO 1007: body 25.3 x 43.4, lip 10.6..12.65 below the axis ending 12.75 from it, long hub 11 x 4.3 on +x (here: lip resting on the ledge)"""
    x0, x1 = CAS["x0"], CAS["x1"]
    return U(cylx(CAS["r"], x1 - x0, ((x0 + x1) / 2, 0, 0)), bx(x0, x1, -12.75, 0, ZL, -10.6), cylx(5.5, CAS["hub"] + 0.1, (x1 + CAS["hub"] / 2 - 0.05, 0, 0)))
def sensor():
    """ITR9606-F slot sensor (Everlight drawing): 14 x 6 x 10, gap 5.0, optical centre 2.5 below the tops; lying on its side, gap toward -x"""
    leads = [bx(24.0, 28.0, -17.5 + sy * 1.27 - 0.25, -17.5 + sy * 1.27 + 0.25, ZSEN + sz * 5.15 - 0.25, ZSEN + sz * 5.15 + 0.25) for sy in (-1, 1) for sz in (-1, 1)]
    return U(C(bx(14.0, 24.0, -20.5, -14.5, ZSEN - 7, ZSEN + 7), bx(13.9, 21.5, -21, -14, ZSEN - 2.5, ZSEN + 2.5)), *leads)
def board():
    """perfboard + ESP32-C3 SuperMini (22.5 x 18) soldered on pin strips at the back edge, USB-C socket toward the back wall"""
    zt = BRD["z0"] + 1.6; y0 = BRD["y0"]
    return U(bx(BRD["x0"], BRD["x1"], y0, BRD["y1"], BRD["z0"], zt), bx(X_USB - 9, X_USB + 9, y0 + 1.1, y0 + 23.6, zt + 2.5, zt + 4.1), bx(X_USB - 4.5, X_USB + 4.5, y0 + 0.1, y0 + 7.4, zt + 4.1, zt + 7.3))
def button(): return U(cylz(5.9, 14, (BTN[0], BTN[1], ZT - 2.0 - 7.0 + 2.0)), cylz(7.0, 2.0, (BTN[0], BTN[1], ZT + 1.0)))
def mag_dock(): return U(*[cylz(4.0, 1.96, (x, MAG_Y, ZT - 0.62 - 0.98)) for x in MAG_X])                    # bought: two magnets 8 x 2

# name: (title, expression in place, rotation that lays it on the bed, number, note)
PARTS = [
    ("01_tray",        "底壳（片盒座、滑道、片轴舵机座）",      tray(),        "",               1, "底朝下打"),
    ("02_deck",        "中层板（压住两片舌头，上面装两只舵机和电路板）", deck(), "",              1, "平的一面朝下；两个圆坑要开支撑"),
    ("03_lid",         "上盖",                                  lid(),         "rot(180, 0, 0)", 1, "倒着打"),
    ("04_tongue_low",  "下舌头（宽薄片 + 齿条）",               tongue_low(),  "",               1, "平着打，0.12 层高，薄片两层；用 PETG；线条顺着长度方向"),
    ("05_tongue_up",   "上舌头（窄薄片 + 齿条）",               tongue_up(),   "",               1, "平着打，0.12 层高；用 PETG"),
    ("06_pinion_low",  "下舌头的齿轮（套在舵机十字舵盘上）",    pinion_a(),    "rot(180, 0, 0)", 1, "十字槽朝下打"),
    ("07_pinion_up",   "上舌头的齿轮（套在舵机十字舵盘上）",    pinion_b(),    "rot(180, 0, 0)", 1, "十字槽朝下打"),
    ("08_fork",        "片轴拨叉（套在舵机十字舵盘上，插进片轴）", fork(),      "rot(0, 90, 0)",  1, "圆盘朝下、两个叉朝上"),
    ("09_pad_spring",  "顶片盒的弹片",                          pad_spring(),  "",               1, "平着打；用 PETG"),
]
BOUGHT = [("servo_a", servo_ab(XA, YA), "servo"), ("servo_b", servo_ab(XB, YB), "servo"), ("servo_c", servo_c(), "servo"),
          ("horn_a", horn_ab(XA, YA), "shell"), ("horn_b", horn_ab(XB, YB), "shell"), ("horn_c", horn_c(), "shell"), ("cassette", cassette(), "can"),
          ("sensor", sensor(), "sensor"), ("board", board(), "pcb"), ("button", button(), "arrow"), ("mag_dock", mag_dock(), "steel")]

def export():
    parts = []; G = {}
    for name, title, expr, bed, n, note in PARTS:
        stl = os.path.join(OUT, name + ".stl")
        if os.path.exists(stl): os.remove(stl)
        laid = expr + (f" | {bed}" if bed else "") + " | align(z, min, 0) | align(x, center, 0) | align(y, center, 0)"
        K.run('units("mm")\npart = ' + laid + "\n", name, stl, scene=False)
        tri = read_stl(stl); lo, hi = tri.reshape(-1, 3).min(0), tri.reshape(-1, 3).max(0); bad, vol, foot = mesh_report(tri)
        parts.append(dict(name=name, title=title, n=n, note=note, size=[round(float(v), 1) for v in hi - lo], tris=len(tri), open_edges=bad, cm3=round(vol / 1000, 1), bed_cm2=round(foot / 100, 1)))
        print(f"{name:16s} {parts[-1]['size']}  {len(tri):6d} tris  open edges {bad}  {parts[-1]['cm3']:6.1f} cm3  on bed {parts[-1]['bed_cm2']:5.1f} cm2", flush=True)
        G[name] = K.export_group(name + "_asm", [(expr, "gray")]); G[name + "@bed"] = K.export_group(name + "_bed", [(laid, "gray")])
    for name, expr, col in BOUGHT: G["buy_" + name] = K.export_group("buy_" + name, [(expr, col)])
    G["09_pad_spring@seated"] = K.export_group("spring_seated", [(pad_spring(-17.3 - CAS["x0"]), "gray")])   # as it stands with a cassette in place / while one is put in
    G["09_pad_spring@open"] = K.export_group("spring_open", [(pad_spring(-17.3 - CAS["x0"] + 7.0), "gray")])
    json.dump(parts, open(os.path.join(OUT, "parts.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    meta = dict(parts=parts, XA=XA, YA=YA, XB=XB, YB=YB, NA=NA, NB=NB, S1=S1, S2=S2, PARK=PARK, NOZ=NOZ, TIP0=TIP0, ZC0=ZC0, TS=TS, LX=[LX0, LX1], UX=[UX0, UX1],
                YBUMP=YBUMP, C_TOP=C_TOP, ZPT=ZPT, SV=SV, LED=LED, BTN=BTN, ZT=ZT, Z0=Z0, SIZE=[X_R - X_L, Y_F - Y_B, ZT - Z0], plastic_cm3=round(sum(p["cm3"] * p["n"] for p in parts), 1))
    json.dump(dict(meta=meta, groups=G), open(os.path.join(WEB, "print.json"), "w"))
    print("print.json", round(os.path.getsize(os.path.join(WEB, "print.json")) / 1e6, 2), "MB;  plastic", meta["plastic_cm3"], "cm3;  size", meta["SIZE"])
    # the machine as the dark box's page draws it at its side: m = the 4 x 4 matrix (column by column) that takes this machine's frame to the dark box's
    smeta = dict(m=[0, 1, 0, 0, 0, 0, 1, 0, 1, 0, 0, 0, DOCK[0], DOCK[1], DOCK[2], 1], size=meta["SIZE"])
    json.dump(dict(meta=smeta, groups={k: G[k] for k in STOW_SHOW}), open(STOW_JSON, "w"))
    print("stow.json", round(os.path.getsize(STOW_JSON) / 1e6, 2), "MB")

# pairs that touch on purpose (anything else closer than 0.15 mm is reported as NEW)
EXPECT = {frozenset(k) for k in [
    ("01_tray", "02_deck"), ("01_tray", "03_lid"), ("02_deck", "03_lid"),                                                # seats
    ("01_tray", "04_tongue_low"), ("01_tray", "05_tongue_up"), ("04_tongue_low", "05_tongue_up"),                        # the sheets lie on the floor and on each other
    ("02_deck", "servo_a"), ("02_deck", "servo_b"), ("01_tray", "servo_c"),
    ("06_pinion_low", "horn_a"), ("07_pinion_up", "horn_b"), ("08_fork", "horn_c"),                                      # each horn lies in its slot
    ("01_tray", "09_pad_spring"), ("01_tray", "cassette"), ("01_tray", "sensor"), ("02_deck", "sensor"),
    ("02_deck", "board"), ("03_lid", "button"), ("03_lid", "mag_dock")]}
SKIP = {frozenset(k) for k in [("04_tongue_low", "06_pinion_low"), ("05_tongue_up", "07_pinion_up"),                     # teeth in mesh
                               ("servo_a", "horn_a"), ("servo_b", "horn_b"), ("servo_c", "horn_c"),                      # the horn sits on the shaft
                               ("08_fork", "cassette"), ("09_pad_spring", "cassette")]}                                  # the fork is inside the (solid) hub dummy; the spring is drawn relaxed
def check(verbose=False):
    S = {n: e for n, _, e, *_ in PARTS}; S.update({n: e for n, e, _ in BOUGHT})
    S["04_tongue_low"] = tongue_low(bumps=False)                                                             # the upper sheet rides over the two 0.24 bumps (0.72 of the 0.95 channel): left out here
    clip = f" | intersect({bx(-60, 60, -200, NOZ, -30, 30)})"                                                # what is past the nozzle bends away inside the cassette
    M = {"04_tongue_low@in": tongue_low(S1, bumps=False) + clip, "05_tongue_up@park": tongue_up(PARK) + clip, "05_tongue_up@in": tongue_up(S2) + clip}
    A = dict(S); A.update(M); base = lambda k: k.split("@")[0]
    jobs = [(a, b) for i, a in enumerate(S) for b in list(S)[i + 1:]]
    jobs += [(m, b) for m in M for b in S if b != base(m)] + [("04_tongue_low@in", "05_tongue_up@park"), ("04_tongue_low@in", "05_tongue_up@in")]
    jobs = [j for j in jobs if frozenset((base(j[0]), base(j[1]))) not in SKIP]
    N = {k: "s%02d" % i for i, k in enumerate(A)}; R = {v: k for k, v in N.items()}
    rows = K.clearances([f"{N[k]} = {e}" for k, e in A.items()], "h_print_check", [(N[a], N[b]) for a, b in jobs]); bad = new = 0
    for a, b, st, md in rows:
        if st == "INTERSECTING":
            v = overlap(A[R[a]], A[R[b]])
            if v < 0.05: st = "CONTACT"                                                                      # they share no volume: a seat
            else: md = f"{v:.2f} mm3 shared"
        if st != "CLEAR" or (md is not None and md < 0.15):
            ok = frozenset((base(R[a]), base(R[b]))) in EXPECT and st != "INTERSECTING"
            bad += st == "INTERSECTING"; new += not ok
            if verbose or not ok: print(f"  {'' if ok else 'NEW '}{R[a]:20s} {R[b]:20s} {st:13s} {'' if md is None else md if isinstance(md, str) else round(md, 2)}")
    print(len(rows), "pairs checked;", bad, "intersecting;", new, "not in the expected list")

# ---------------------------------------------------------------------------------------------------------------- put away on the dark box
def centroid(group):
    """volume (mm3) and centre of the closed meshes of one group of a page's print.json (base64 float32 triangle soup)"""
    import base64, numpy as np
    vol = 0.0; mom = np.zeros(3)
    for e in group:
        t = np.frombuffer(base64.b64decode(e["b64"]), dtype="<f4").astype(np.float64).reshape(-1, 3, 3)
        v = np.einsum("ij,ij->i", t[:, 0], np.cross(t[:, 1], t[:, 2])) / 6.0
        if v.sum() < 0: v = -v
        vol += v.sum(); mom += (v[:, None] * t.sum(1) / 4.0).sum(0)
    return vol, mom / vol
# what the bought things weigh, grams per group (servo: maker's sheet 13.5; magnets 7.5 g/cm3; the rest weighed by their size)
G_DARK = dict(buy_servo_reel=13.5, buy_servo_knife=13.5, buy_blade=1.5, buy_pin_screw=1.4, buy_pin_washer=0.4, buy_ball_front=0.1, buy_ball_back=0.1, buy_wall_washer=0.1,
              buy_horn_reel=0.6, buy_horn_knife=0.4, buy_mag_tub=1.5, buy_mag_box=1.5, buy_mag_in=10.6, buy_mag_out=10.6, buy_mag_side=1.5)
G_HAND = dict(buy_servo_a=13.5, buy_servo_b=13.5, buy_servo_c=13.5, buy_horn_a=0.6, buy_horn_b=0.6, buy_horn_c=0.6, buy_sensor=0.6, buy_board=10.0, buy_button=2.0, buy_mag_dock=1.5)
def bodies(path, grams, fill):
    """[(grams, centre)] of everything in a page's print.json; fill(name) = share of a printed part that is plastic (PETG 1.27 g/cm3)"""
    import numpy as np
    D = json.load(open(path)); out = []
    for p in D["meta"]["parts"]:
        v, c = centroid(D["groups"][p["name"]]); out.append((v / 1000 * 1.27 * fill(p["name"]), c))
    for k, g in grams.items(): out.append((g, centroid(D["groups"][k])[1]))
    return out
def com(B):
    import numpy as np
    m = sum(g for g, _ in B); return m, sum(g * c for g, c in B) / m
def tip(m, c, hull, ztable, ztop):
    """weakest edge of the standing area: (how far the centre of mass is inside it, tilt at which the thing falls, sideways push at the top that starts it, grams-force)"""
    import numpy as np
    best = None
    for i in range(len(hull)):
        a = np.array(hull[i]); b = np.array(hull[(i + 1) % len(hull)]); e = (b - a) / np.linalg.norm(b - a)
        d = e[0] * (c[1] - a[1]) - e[1] * (c[0] - a[0])                                                    # counter-clockwise hull: positive = inside
        if best is None or d < best[0]: best = (d, math.degrees(math.atan2(d, c[2] - ztable)), m * d / (ztop - ztable), (a.tolist(), b.tolist()))
    return best
def check_stow():
    """1. the machine standing against the dark box's side against every part of the dark box (collision / clearance);
       2. how easily the dark box alone, this machine alone on its front end, and the two together fall over"""
    import numpy as np, c_print as CP
    Dk = {k: v for k, v in CP.solids().items() if k != "cassette"}                                         # put away: no cassette in either machine
    R = {n: e for n, _, e, *_ in PARTS}; R.update({n: e for n, e, _ in BOUGHT}); R.pop("cassette")
    rest = U(*[e for n, e in R.items() if n not in ("01_tray", "03_lid", "mag_dock")]); mvx = dock_move()
    A = {"h_tray": R["01_tray"] + mvx, "h_lid": R["03_lid"] + mvx, "h_mag": R["mag_dock"] + mvx, "h_rest": rest + mvx}; hk = list(A); A.update(Dk)
    N = {k: "s%02d" % i for i, k in enumerate(A)}; Rv = {v: k for k, v in N.items()}
    rows = K.clearances([f"{N[k]} = {e}" for k, e in A.items()], "h_stow", [(N[a], N[b]) for a in hk for b in Dk]); near = []; new = 0
    for a, b, st, md in rows:
        a, b = Rv[a], Rv[b]
        if st == "INTERSECTING":
            v = overlap(A[a], A[b]); st, md = ("CONTACT", 0.0) if v < 0.05 else (st, f"{v:.2f} mm3 shared")
        ok = (a, b) == ("h_lid", "01_tub") and st == "CONTACT" or (a, b) == ("h_lid", "mag_side") and st == "CLEAR" or st == "CLEAR" and md is not None and md >= 0.15
        new += not ok; near.append((md if isinstance(md, float) else -1.0, a, b, st, md, ok))
    near.sort(key=lambda r: r[0])
    print(f"{len(rows)} pairs; nearest:")
    for _, a, b, st, md, ok in near[:8]: print(f"   {'' if ok else 'NEW '}{a:8s} {b:18s} {st:13s} {md if isinstance(md, str) else round(md, 2)}")
    print("not as expected:", new)
    # ---- weights
    bo = CP.BOX_OUT                                                                                         # the drive box is a slab over the whole +x side now: it hangs 0.3 off the table and carries as soon as the tank leans
    tank = [(bo, -130.0), (bo, -11.0), (-33.0, -11.0), (-33.0, -130.0)]    # what stands on the table: tank bottom + drive box + the little foot under the hose nipple
    xo, xi = Z0 + DOCK[0], ZT + DOCK[0]                                                                     # the retriever stands on its back end: tray and lid, the full thickness
    both = [(bo, -130.0), (bo, -11.0), (xo, -11.0), (xo, -130.0)]
    cdark = "D:/RollDock_V3/variants/C_darkbox/web/c/print.json"; chand = os.path.join(WEB, "print.json")
    for label, fd, fh in (("all printed parts solid", lambda n: 1.0, lambda n: 1.0), ("tank solid, the other printed parts 55 % plastic", lambda n: 1.0 if n == "01_tub" else 0.55, lambda n: 0.55)):
        Bd = bodies(cdark, G_DARK, fd); Bh = bodies(chand, G_HAND, fh); md_, cd = com(Bd); mh, ch = com(Bh)
        chd = np.array([ch[2] + DOCK[0], ch[0] + DOCK[1], ch[1] + DOCK[2]])
        print(f"\n{label}: dark box {md_:.0f} g, centre {np.round(cd, 1)};  retriever {mh:.0f} g, centre (own frame) {np.round(ch, 1)}, standing at the side {np.round(chd, 1)}")
        d, ang, push, edge = tip(md_, cd, tank, -104.0, HOOD_TOP)
        print(f"  dark box alone (empty): centre {d:.1f} mm inside the weakest edge {edge}; falls at {ang:.1f} deg; push at the top {push:.0f} gf")
        d, ang, push, edge = tip(mh, chd, [(xi, -130.0), (xi, -11.0), (xo, -11.0), (xo, -130.0)], -104.0, HOOD_TOP)
        print(f"  retriever alone on its back end: {d:.1f} mm inside {edge}; falls at {ang:.1f} deg; push at the top {push:.0f} gf")
        m, c = com([(md_, cd), (mh, chd)]); d, ang, push, edge = tip(m, c, both, -104.0, HOOD_TOP)
        print(f"  the two held together by the magnets: {m:.0f} g, centre {np.round(c, 1)}; {d:.1f} mm inside {edge}; falls at {ang:.1f} deg; push at the top {push:.0f} gf")

if __name__ == "__main__":
    a = sys.argv[1:]
    check_stow() if a and a[0] == "stow" else check(len(a) > 1) if a and a[0] == "check" else export()
