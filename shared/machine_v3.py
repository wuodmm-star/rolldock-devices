"""RollDock V3, whole machine, version 3 (12-16 evening): the helix drum is gone (user: "不保留螺旋筒子").

Wet section = closed tank with a spiral reel (same principle as the daylight box in labbox.py), reel motor outside through a
shaft seal, ONE film slit in the tank top.  Inlet (stepped top, lid, keyed sleeve), feed head and leader picker are the ones of
machine_v2, unchanged; the feed head now only travels between home and the blade station (60 mm).

Film route (all in one plane, x = XC0, film width along x):
  load:    cassette mouth -> channel (-y) -> bridge -> turn roller -> down the chute -> slit -> guide -> reel (wound from the core)
  unload:  reel turns back, tail first -> slit -> chute tilted 60 deg -> pull rollers -> drying run (+y, under the feed head)
           -> back roller, down: scan gate -> bottom roller, forward (-y): cutter -> 6-frame strips drop into the strip tray
All new parts are CONCEPT boxes: placed and checked for collisions only.  Nothing of the new route is simulated or built.

Frames: machine (x, y, z) as build.py.  LS = machine - (XC0, DYc, DZc) with the feed head at home.
LB = frame of labbox.py (x along the film into the tank, y across the film, z "up" of the hand box).  LB -> LS:
  x_LS = -y_LB,  y_LS = YS + (z_LB - LB.ZF),  z_LS = ZS - x_LB
Run:  python machine_v3.py export | checks | all
"""
import os, sys, re, math, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from labkit import Kit, ROOT, f, P, box, bx, cylx, cyly, cylz, mv, cut, rotx
_argv = sys.argv; sys.argv = sys.argv[:1]
import machine_v2 as M2
import labbox as LB
sys.argv = _argv
B, K2 = M2.B, M2.K
M2.D_MAX = 40.0; M2.DSTEPS = [d for d in M2.DSTEPS if d <= 40.0]   # the blade carrier must stay in front of the jaw (y < 3)
M2.XS = 0.0                                     # 12-16 night (user go): the feed head no longer travels; the blade stage sits straight in front of the mouth

OUT = os.path.join(ROOT, "web", "anim3d3"); os.makedirs(OUT, exist_ok=True)
C = dict(M2.C); C.update(LB.C)
C.update({"tank3": ((0.93, 0.45, 0.13), "alpha=0.30"), "duct": ((0.85, 0.45, 0.30), "alpha=0.45"), "lamp": ((1.0, 0.97, 0.85), "roughness=0.3"),
          "tray3": ((0.30, 0.55, 0.85), "alpha=0.55"), "chute": ((0.25, 0.75, 0.55), "roughness=0.5")})
K = Kit(OUT, C)

XC0, DYc, DZc, ZF = M2.XC0, M2.DYc, M2.DZc, M2.ZF
HOME = (XC0, DYc, DZc)
FILM_Z = ZF - 0.07                              # film mid plane in the channel
YS, ZS = -30.0, 12.0                           # the slit: film goes down along y = YS; tank top outer face z = ZS
LBPOST = f" | rot(0, 90, 0) | rot(0, 0, 90) | move{P(0, YS - LB.ZF, ZS)}"
def lb(items): return [(e + LBPOST, m) for e, m in items]
def ls2lb(y, z): return (ZS - z, y - YS + LB.ZF)        # LS (y, z) -> LB (x, z)
REEL_LS = (YS + LB.REEL[1] - LB.ZF, ZS - LB.REEL[0])    # reel axis (y, z) = (-74, -48)

TURN = (9.0, FILM_Z - 6.0, 6.0)                 # turn roller (y, z, r) right at the channel end: the film dives BEFORE the parked blade tip (y = -2)
LIP = (YS + 3.0, ZS + 9.0, 3.0)                 # round lip above the slit (y, z, r): the film bends over it; the chute pivots about its axis
T_Y0, T_Y1, T_Z0 = YS + 0.0 - 100.0, YS + 19.0, ZS - 116.0   # 12-19: bigger reel (flange 98): tank 6 deeper, 4 longer.  Was -96 / -110
#      # tank outside: y -126 .. -11, z -98 .. 12
TW = 3.0; TXH = 33.0
WELL = (7.0, 24.0)                               # variant B roller well: half width along y (inside), depth below the roof outside face
NIP_Z = ZS - 18.0                                # roller nip height
TAB = 45.0                                       # the film tail stays out of the reel mouth by this much, so the rollers can grip it for unloading
EXIT_Y = -69.0                                  # 12-19 exit slit in the tank top (LS y): 39 mm in front of the entry slit, above the rear-top of the reel
STRIP_P = (5.0, 61.0, 34.0)                     # stripper plate, tank (LB) frame: pivot (x, z) just under the top behind the exit slit, plate length
EX_ROLL = (EXIT_Y + 6.0, 6.0)                   # turn roller after the exit: centre y, radius; its top is the level drying run (RUN_Z)
CH_P = LIP[:2]; CH_L, CH_Z0, CH_TILT = 32.0, 5.0, 75.0   # chute: pivot (y, z), channel from CH_Z0 to CH_L along the tangent of the lip, tilt for unloading
_dc = math.hypot(TURN[0] - LIP[0], TURN[1] - LIP[1])
ALPHA = math.degrees(math.atan2(TURN[1] - LIP[1], TURN[0] - LIP[0]) + math.asin((TURN[2] - LIP[2]) / _dc))    # slope of the film between lip and turn roller (46.9)
CH_LOAD = 90.0 - ALPHA                          # chute tilt while loading (43.1): it lies on the common tangent of lip and turn roller
def chute_line(deg, s):
    """point of the film line in the chute, s mm from the tangent point on the lip.  LS (y, z)"""
    a = math.radians(deg)
    return (LIP[0] - LIP[2] * math.cos(a) + s * math.sin(a), LIP[1] + LIP[2] * math.sin(a) + s * math.cos(a))
_e = chute_line(CH_TILT, CH_L); _a = math.radians(CH_TILT)
RUN_Y0, RUN_Z = _e[0] + 12.0 * math.cos(_a), _e[1] - 12.0 * math.sin(_a) + 12.0      # the film is level from here (14.0), drying run height (34.7)
PULL_Y = 14.0                                   # pull / squeegee rollers
NOSE = (2.6, FILM_Z + 0.67, 5.0, 60.0, 3.0)    # edge guides in front of the jaw: start (y, z), radius, turn (deg), straight run
LEAD_OK = 60.0                                  # a leader up to this length lies clear of the edge guides; longer ones rest on them and are pulled back
# ---- tower layout (12-16 late night; user: "窄高塔式", "核心机构把外壳和药液部分重新排一遍", "整个机构需要缩小一下")
# top layer = feed head + tank (unchanged); the dry - scan - cut - stack route is folded: level under the head, DOWN along the back wall,
# then FORWARD under the tank in a service layer; the liquids are three front drawers below that
BACK_Y, BR = 142.0, 8.0                         # back rollers (y of the axes, radius); the down leg runs at y = BACK_Y + BR = 150
DUCT = (21.0, 131.0); DUCT_V = (-82.0, 16.0)    # warm air: under the level run (y0, y1) and behind the down leg (z0, z1): 110 + 98 = 208 mm
GATE_Z = -112.0                                 # centre of the scan window on the down leg
LOW_Z = -158.0                                  # bottom leg, film runs forward (-y) under the tank
CUT_Y = 126.0; STRIP = 228.0                    # cutter; 6 frames = 228 mm
TRAY = (-131.5, 128.0, -197.0, -166.0)          # strip tray (y0, y1, z0, z1): pulled out to the FRONT
TWR = (-92.449, 147.551, -135.0, 165.0, -208.0, 120.0)     # tower outside (x0, x1, y0, y1, z0, z1): 240 x 300 x 610
SVC = (-200.0, -103.0)                          # service layer under the tank: strip tray, cutter, scan camera, pumps and valves
DRW_Y, DRW_Z = (-131.0, 159.0), (-486.0, -205.0)
DRAWERS = (("tank_water", -88.0, -4.0, "liquid", 0.82), ("cart", -1.0, 45.0, None, 0), ("waste_glass", 48.0, 143.0, "waste", 0.35))   # material, x0, x1, fill, fill level

# ------------------------------------------------------------------ fixed parts (machine frame)
def H(e): return mv(e, *HOME)
def rails3():
    return [(cylx(3, 150, (XC0 + 45, DYc + 106, DZc + 88)), "gray"), (cylx(2.5, 150, (XC0 + 45, DYc + 128, DZc + 88)), "gray")]   # fixed bars the head hangs on (no lead screw any more)

STEP_LS, LOW_TOP = 60.0, 94.0                    # the tower top steps down behind LS y = 60 to LS z = 92 (cassette seat level)
def shell3():
    """tower shell, LS.  The walls end at the deck height; the top is the deck of the inlet plus two filler plates"""
    x0, x1, y0, y1, z0, z1 = TWR; I = []
    e = f"box({x1 - x0:.3f}, {y1 - y0:.3f}, {z1 + 10 - z0:.3f}, at={P((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1 + 10) / 2)}) | bevel(vertical, 5, segs=3) | shell(3, open_top=false) " \
        f"| cut({bx(x0 - 5, x1 + 5, y0 - 5, y1 + 5, z1, z1 + 20)}) | cut({bx(-24.5, 24.5, y0 - 1, y0 + 4, TRAY[2] - 1.0, TRAY[3] + 1.0)})"      # the strip tray leaves through the front wall
    for m, a, b, fl, lv in (): e += f" | cut({bx(a - 0.4, b + 0.4, y0 - 1, y0 + 3.5, DRW_Z[0] - 0.4, DRW_Z[1] + 0.4)})"
    I.append((e, "shell"))
    I[0] = (I[0][0] + f" | cut({bx(x0 - 5, x1 + 5, STEP_LS, y1 + 5, LOW_TOP, z1 + 20)})", "shell")       # 12-19: the back part of the top is 28 mm lower
    I.append((bx(114.56, x1 - 3.05, y0 + 3.05, STEP_LS - 2, z1 - 4, z1), "shell")); I.append((bx(114.56, x1 - 3.05, STEP_LS, y1 - 3.05, LOW_TOP - 2, LOW_TOP), "shell"))
    I.append((bx(114.56, x1 - 3.05, STEP_LS - 2, STEP_LS, LOW_TOP - 2, z1), "shell")); I.append((bx(x0 + 3.05, 114.56, 134.0, y1 - 3.05, LOW_TOP - 2, LOW_TOP), "shell"))   # top filler plates beside / behind the deck
    I.append((bx(96, 140, y0 - 2.5, y0, 40, 100), "screen"))
    return I
def boxes3():
    """placeholders, LS: same contents as in the first V3 layout, re-arranged.  Sizes are budgets, not designs"""
    I = []; A = lambda e, m: I.append((e, m))
    A(bx(118, 141, -125, 56, -90, 105), "air"); A(bx(118, 141, 56, 95, -90, 90), "air")                                                      # cable chase (12-18: the boards moved to the dry cabinet on the right)
    A(bx(-86, -30, 0, 125, -95, 8), "air")                                                          # fan / filter for the drying air and the fumes, under the head
    A(bx(34, 140, -130, 120, -196, -132), "pumps"); A(bx(-87, -34, -130, 120, -196, -132), "pumps") # metering pumps, valves, inline heater: beside the strip tray
    A(bx(-40, 90, -131.5, -4, -110, -107), "tray")                                                    # drip pan under the tank
    return I
def drawers3():
    """12-19 user: no drawers (one machine for own use).  Chemistry bottles stand in a tempered water bath beside the tower (38 C, cheap immersion
    heater), so the bath arrives warm and no pre-heat cup is needed; fresh water jug and waste jug beside it.  LS, floor = TWR z0"""
    I = []; A = lambda e, m: I.append((e, m)); z0 = TWR[4]; xa, xb = -245.0, -105.0
    A(cut(bx(xa, xb, -135, 15, z0, z0 + 120), bx(xa + 3, xb - 3, -132, 12, z0 + 3, z0 + 121)), "tank_water")          # water bath tub
    A(bx(xa + 3, xb - 3, -132, 12, z0 + 3, z0 + 100), "liquid")
    for k, c in enumerate(("c_dev", "c_bl", "c_fix", "c_stab")):
        A(cylz(27, 150, (-210 + 70 * (k % 2), -97 + 72 * (k // 2), z0 + 5 + 75)), c)                                  # 4 bottles, 300 mL each is plenty
        A(cylz(8, 14, (-210 + 70 * (k % 2), -97 + 72 * (k // 2), z0 + 5 + 157)), "gray")                              # cap with the suction tube
    A(cylz(6, 110, (-175, -60, z0 + 60)), "heater")                                                                   # immersion heater + its probe
    A(cut(bx(xa, xb, 30, 95, z0, z0 + 200), bx(xa + 3, xb - 3, 33, 92, z0 + 3, z0 + 201)), "tank_water"); A(bx(xa + 3, xb - 3, 33, 92, z0 + 3, z0 + 165), "liquid")   # fresh water
    A(cut(bx(xa, xb, 105, 165, z0, z0 + 160), bx(xa + 3, xb - 3, 108, 162, z0 + 3, z0 + 161)), "waste_glass"); A(bx(xa + 3, xb - 3, 108, 162, z0 + 3, z0 + 60), "waste")  # waste
    A(bx(xb, TWR[0], -66, -54, z0 + 62, z0 + 74), "gray")                                                             # hose bundle into the pump layer
    return I

def nose_pts():
    """outline (y, z) of one edge guide: concave face = arc + straight run, 1.5 mm thick"""
    y0, z0, r, turn, run = NOSE; n = 10; I, O = [], []
    for k in range(n + 1):
        a = math.radians(turn) * k / n
        I.append((y0 - r * math.sin(a), z0 - r + r * math.cos(a))); O.append((y0 - (r + 1.5) * math.sin(a), z0 - r + (r + 1.5) * math.cos(a)))
    a = math.radians(turn); d = (-math.cos(a), -math.sin(a))
    I.append((I[-1][0] + run * d[0], I[-1][1] + run * d[1])); O.append((O[-1][0] + run * d[0], O[-1][1] + run * d[1]))
    return I + O[::-1]
def feed_fix():
    """turn roller at the channel end with its cheeks, the two FIXED edge guides in front of the jaw, clip opener.  LS.
    The edge guides touch the film outside the picture only (|x| >= 13.5); the blade (|x| <= 10) and its carrier pass between them"""
    I = []; A = lambda e, m: I.append((e, m))
    ty, tz, tr = TURN
    pts = ", ".join(f"({y:.3f}, {z:.3f})" for y, z in nose_pts())
    for s in (-1, 1):
        A(bx(s * 22.0 - 1.0, s * 22.0 + 1.0, -3.0, M2.CH_Y0 - 0.5, 44.0, 59.8), "frame2")           # cheeks that carry the roller (hang on the head)
        x0, x1 = sorted((s * 13.5, s * 19.0))
        A(f"extrude2d([{pts}], {x0}, {x1}) | rot(90, 0, 0) | rot(0, 0, 90)", "chute")                # edge guide: the pushed leader turns down on it
        x0, x1 = sorted((s * 19.0, s * 21.0)); A(bx(x0, x1, -3.0, 2.6, 55.0, 59.8), "frame2")       # web to the cheek
    A(cylx(2.0, 46, (0, ty, tz)), "gray")
    for s in (-1, 1): A(cylx(tr, 5.5, (s * 15.75, ty, tz)), "tyre")                                 # touches the margins of the base side only
    return I

def stage3():
    """tongue slide, LS (12-19 user: no cantilever, guide against a wall).  A U channel, open downward, hangs straight above the blade line and is
    fixed to the underside of the tower top plate along its whole length.  The lead screw runs inside the channel; its nut block is the carriage,
    guided by the channel walls, and the blade tail is clamped directly under it.  Small gear motor on top of the channel, 1:1 gear pair in front"""
    return [(bx(-8, -1.6, -128, 2, 75, 77), "stage"), (bx(1.6, 8, -128, 2, 75, 77), "stage"), (bx(-8, -6, -128, 2, 64.5, 75), "stage"), (bx(6, 8, -128, 2, 64.5, 75), "stage"),   # channel: top, walls
            (bx(-8, -6, -128, 2, 77, 116), "stage"), (bx(6, 8, -128, -19, 77, 116), "stage"),                   # webs up to the top plate (underside z = 116)
            (bx(-6, 6, -128, -127, 64.5, 75), "stage"), (bx(-6, 6, 0.5, 2, 64.5, 75), "stage"),                 # end walls with the screw bearings
            (cyly(1.5, 127, (0, -63.5, 68)), "gray")]                                                           # plain guide rod (12-19 user: hand lever, no motor, no screw)
def bladecar3(d=None):
    d = M2.D_PARK if d is None else d; t = M2.Y_LIP + d - M2.BL; bz = M2.BLADE_Z                    # t = blade tail
    return [(bx(-5.7, 5.7, t - 1, t + 11, bz + 0.075, 74.7), "guide"),                               # nut block in the channel, its foot sits on the blade tail
            (bx(-10, 10, t - 1, t + 14, bz + 0.075, 64.2), "gray"), (bx(-10, 10, t, t + 14, bz - 3.075, bz - 0.075), "stage"),
            (bx(-1.2, 1.2, t + 1, t + 9, 74.7, 124), "gray"), (bx(-9, 9, t - 2, t + 12, 124, 136), "arrow")]   # hand lever: stem up through the slot in the top plate, grip on top   # foot plate, clamp plate under the blade
def can3(name, tilt=0.0, up=0.0, lead=0.0):
    """canister in the sleeve at home, with a straight leader of the given length (M2.can_solid has 80 mm fixed)"""
    sh, sp = M2.canister_items(); items = sh + sp
    if lead: items = items + [(bx(-17.5, 17.5, K2.X_LIP - lead, K2.X_LIP, -K2.FILM_Y + 0.05, -K2.FILM_Y + 0.19), "film")]
    post = f" | move{P(-up, M2.CAN_Y, M2.CZ)}"
    if tilt: post += f" | move{P(-M2.HINGE[0], 0, -M2.HINGE[1])} | rot(0, {tilt:.3f}, 0) | move{P(M2.HINGE[0], 0, M2.HINGE[1])}"
    return K.solid(name, items, post + f" | move{P(*HOME)}")

def tank3():
    """closed tank, LS.  Film slit in the top, shaft hole in the +x wall, fill / drain port low on the -x wall, vent on top"""
    I = []; A = lambda e, m: I.append((e, m))
    ry, rz = REEL_LS
    A(cut(bx(-TXH, TXH, T_Y0, T_Y1, T_Z0, ZS), bx(-TXH + TW, TXH - TW, T_Y0 + TW, T_Y1 - TW, T_Z0 + TW, ZS - TW),
          bx(-20.5, 20.5, YS - WELL[0], YS + WELL[0], ZS - TW - 1, ZS + 1),
          cylz(1.6, 8, (-24.0, YS + 12.4, ZS - TW / 2)), cylz(1.6, 8, (24.0, YS + 12.4, ZS - TW / 2)), cylz(1.9, 8, (-19.0, ry, ZS - TW / 2))), "tank3")
    ry_z = rz
    # variant B roller well: a pocket hanging from the roof round the slit.  The black roller pair in it pushes the film in, pulls it out, wipes it,
    # and closes the slit against light (film or no film).  Its nip is 42 mm above the reel mouth
    wy, wz = WELL
    A(cut(bx(-22, 22, YS - wy - 1.5, YS + wy + 1.5, ZS - wz - 1.5, ZS - TW), bx(-20.5, 20.5, YS - wy, YS + wy, ZS - wz, ZS + 1),
          bx(-19, 19, YS - 1.2, YS + 1.2, ZS - wz - 2, ZS - wz + 1)), "tank3")
    for sgn in (-1, 1):                                                                                 # steel shafts, black rubber sleeves, a gear pair couples the two
        A(cylx(1.5, 40.4, (0, YS + sgn * 3.2, NIP_Z)), "steel")
        A(f"pipe(3.2, 1.56, 34.0, segs=32, axis=x) | move{P(0, YS + sgn * 3.2, NIP_Z)}", "tyre")
        A(f"gear(16, module=0.4, h=1.6, bore=1.56) | rot(0, 90, 0) | rot({0 if sgn < 0 else 11.25:.2f}, 0, 0) | move{P(-18.9, YS + sgn * 3.2, NIP_Z)}", "gray")
    my = YS - 3.2                                                                                       # roller motor on the roof, toothed belt down into the well
    A(cut(bx(22.5, 34.5, my - 6, my + 6, ZS + 2.0, ZS + 14.0), bx(22.4, 23.0, my - 7, my + 7, ZS + 1.0, ZS + 3.0)), "servo")
    A(cylx(0.9, 4.4, (20.3, my, ZS + 8.0)), "steel")
    for zz, rb in ((NIP_Z, 1.56), (ZS + 8.0, 0.95)): A(f"pipe(2.4, {rb}, 1.8, segs=32, axis=x) | move{P(19.0, my, zz)}", "gray")
    for sd in (-1, 1): A(bx(18.3, 19.7, my + sd * 2.75 - 0.3, my + sd * 2.75 + 0.3, NIP_Z, ZS + 8.0), "blade")
    for sgn in (-1, 1):                                                                                 # fixed edge rails from the well floor to the reel rim
        for sd in (-1, 1): A(bx(*sorted((sgn * 13.5, sgn * 17.2)), *sorted((YS + sd * 0.7, YS + sd * 1.9)), ZS - 37.0, ZS - wz - 1.5), "chute")
    # release fork: two rods come down behind the well to the height of the reel axis; a finger on each presses the release paddle of the parked
    # reel when the servo on the roof turns the rods (drawn at rest, fingers swung out toward the walls)
    for sgn in (-1, 1):
        A(cylz(1.2, 72.0, (sgn * 24.0, YS + 12.4, ZS - 26.0)), "steel")
        A(bx(*sorted((sgn * 24.0, sgn * 29.2)), YS + 11.4, YS + 13.4, ry_z + 3.0, ry_z + 5.0), "steel")
        A(bx(*sorted((sgn * 22.0, sgn * 26.0)), YS + 10.4, YS + 14.4, ZS + 8.0, ZS + 10.0), "gray")                       # crank on each rod
    A(bx(-26.0, 26.0, YS + 14.6, YS + 16.2, ZS + 8.2, ZS + 9.8), "gray")                                 # link bar between the two cranks
    A(bx(-6.0, 6.0, YS + 16.4, YS + 28.4, ZS + 0.0, ZS + 12.0), "servo")                                 # fork servo
    # park pin: drops into a notch on the rim of the far flange, so that flange stands still while the driven one rocks
    # 12-19: no own servo.  A rocker on the roof ties the pin to the link bar of the fork: ONE servo, three positions (load / process / unload)
    A(cylz(1.5, 24.0, (-19.0, ry, ZS + 1.5)), "steel"); A(bx(-25.0, -23.0, ry - 2.0, YS + 14.6, ZS + 12.4, ZS + 13.8), "gray")
    A(bx(-23.0, -17.0, ry - 2.0, ry + 2.0, ZS + 12.4, ZS + 13.8), "gray")
    A(cylx(4, 12, (-TXH - 6, ry, T_Z0 + 9)), "gray"); A(cylz(3, 8, (-22, T_Y0 + 14, ZS + 4)), "gray")
    A(cylx(LIP[2], 40.4, (0, LIP[0], LIP[1])), "gray")                                              # round lip: the film bends over it into the slit
    for s in (-1, 1): A(bx(s * 21.1 - 0.9, s * 21.1 + 0.9, LIP[0] - 3, LIP[0] + 3, ZS, LIP[1] + 3), "tank3")   # lip brackets
    A(bx(-17.9, 17.9, YS - 6.0, YS - 3.75, ZS, ZS + 10.0), "tank3")                                     # throat: a pushed leader slides down this face into the slit
    return I
def tank_in():
    """variant B: back saddle for the hub stub; blind cup on the front wall for the inner magnet stub (the wall has NO hole)"""
    rx, rz = LB.REEL
    return lb([LB.tank()[1], (cut(cyly(8.5, 3.0, (rx, -28.45, rz)), cyly(LB.SHAFT_R + 0.2, 4.0, (rx, -27.9, rz))), "inner")])
def tank_in_A(): return lb(LB.tank()[1:])                                   # hub saddle, shaft seal, guide pivot slots

def motor3():
    """reel frame (LB): ground 10 mm shaft through the lip seal into the hub + its belt pulley (they turn with the reel).  12-18: belt drive"""
    # variant B magnetic drive: inner stub + inner magnet rotor inside the tank; outer magnet rotor, shaft and pulley outside.  The wall between is closed
    mg = [(cyly(3.0, 3.6, (13.0 * math.cos(math.radians(60 * k)), yy, 13.0 * math.sin(math.radians(60 * k)))), "steel") for k in range(6) for yy in (-24.7, -36.4)]
    return mg + [(cyly(5.0, 14.0, (0, -22.8, 0)), "steel"), (cyly(18.0, 3.4, (0, -24.6, 0)), "blade"),
            (cyly(18.0, 5.0, (0, -36.5, 0)), "blade"), (cyly(2.5, 3.2, (0, -40.5, 0)), "steel")]
MOT_AX = (60.0, 112.0)                          # LB (x, z) of the motor axis: folded back beside the tank, 60 mm from the reel axis (HTD 3M, 30T + 30T, 210 belt)
def motor_box():
    """LS.  12-19 direct drive: with the magnetic coupling the stepper sits coaxial right outside the closed tank wall, on four standoffs; its shaft
    carries the outer magnet rotor.  No belt, pulleys, extra shaft or bearing block"""
    rx, rz = LB.REEL; I = []; A = lambda e, m: I.append((e, m))
    for a in (-15.5, 15.5):
        for b in (-15.5, 15.5): A(cyly(2.6, 9.0, (rx + a, -37.5, rz + b)), "gray")                    # standoffs wall -> motor face
    A(box(42, 48, 42, (rx, -66.0, rz)), "motor")                                                    # 42 x 48 stepper, face at s = 42
    return lb(I)

CAB = (153.551, 293.551, -135.0, 165.0, -205.0, 115.0)     # dry electronics cabinet on the right side (x0, x1, y0, y1, z0, z1), LS.  12-18 user: wider machine accepted (240 -> 386)
def cabinet():
    x0, x1, y0, y1, z0, z1 = CAB; I = []; A = lambda e, m: I.append((e, m))
    A(f"box({x1 - x0:.3f}, {y1 - y0:.3f}, {z1 - z0:.3f}, at={P((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)}) | bevel(vertical, 5, segs=3) | shell(3, open_top=false)", "shell")
    A(bx(x0 + 12, x0 + 77, -110, 50, -95, 5), "pcb")                                                # control board 160 x 100 (+ 65 for plugs)
    A(bx(x0 + 12, x0 + 70, -110, -20, 15, 105), "pcb")                                              # Pi 5
    A(bx(x0 + 10, x1 - 10, -120, 100, -198, -105), "pumps")                                         # two 24 V supplies (budget)
    for z in (-60, 20): A(cylx(4.0, 6.0, ((TWR[1] + x0) / 2, 0, z)), "gray")                        # spacers to the tower wall (cable entries)
    return I
def stripper():
    """pop-out stripper plate, own frame = tank (LB) axes with the pivot at the origin, plate along +x.  Like a fingernail on a roll of tape: while the reel
    turns backwards the film tail climbs onto it and leaves through the exit slit.  Light spring toward the reel, servo lifts it away"""
    L = STRIP_P[2]
    return [(bx(0, L, -13, 13, -0.5, 0.5), "steel"), (cyly(2.2, 3.0, (L - 1.0, 0, -1.2)), "steel"), (cyly(1.5, 40, (0, 0, 0)), "steel")]
def chute():
    """own frame: pivot = origin (x axis) = lip axis.  The channel runs along +z at y = -LIP_R, i.e. on the tangent of the lip at every
    tilt.  The outer plate flares at the top: a pushed leader arrives a few mm outside the line of the taut film"""
    I = []; o = -LIP[2]
    for s in (-1, 1): I.append((bx(-19, 19, o + s * 1.6 - 0.4, o + s * 1.6 + 0.4, CH_Z0, CH_L if s > 0 else CH_L - 6.5), "chute")); I.append((bx(s * 19.0 - 0.6, s * 19.0 + 0.6, o - 2.0, o + 2.0, CH_Z0, CH_L - 6.5), "chute"))
    I.append((f"{bx(-19, 19, -0.4, 0.4, 0.0, 7.0)} | rot(30, 0, 0) | move{P(0, o - 1.6, CH_L - 6.5)}", "chute"))
    return I
def chute_at(deg): return [(rotx(e, -deg) + f" | move{P(0, *CH_P)}", m) for e, m in chute()]

def dry_fix():
    """everything on the unload route that does not move.  LS"""
    I = []; A = lambda e, m: I.append((e, m))
    A(bx(-19, 19, RUN_Y0 - 1.6, RUN_Y0 + 2.3, RUN_Z + 1.2, RUN_Z + 2.4), "frame2")                      # guide that levels the film after the chute
    yf = BACK_Y + BR                                                                                # film plane of the down leg
    A(bx(-24, 24, DUCT[0], DUCT[1], RUN_Z - 18, RUN_Z - 2.6), "duct")                               # warm-air duct under the level run
    A(bx(-24, 24, yf + 2.6, yf + 11.0, DUCT_V[0], DUCT_V[1]), "duct")                               # and behind the down leg
    for s in (-1, 1):
        x0, x1 = sorted((s * 13.0, s * 20.0))
        A(bx(x0, x1, PULL_Y + 8, DUCT[1], RUN_Z - 1.3, RUN_Z - 0.2), "guide"); A(bx(x0, x1, PULL_Y + 8, DUCT[1], RUN_Z + 0.2, RUN_Z + 1.3), "guide")   # edge rails below / above
        A(bx(x0, x1, yf - 1.3, yf - 0.2, DUCT_V[0], 12.0), "guide"); A(bx(x0, x1, yf + 0.2, yf + 1.3, DUCT_V[0], 12.0), "guide")                       # edge rails of the down leg
    A(bx(26, 62, 60, 120, RUN_Z - 26, RUN_Z + 6), "heater")                                         # fan + heater beside the duct
    A(cylx(2.5, 46, (0, BACK_Y, RUN_Z - BR - 0.07)), "gray")                                        # upper back roller: the film is only half dry here,
    for s in (-1, 1): A(cylx(BR, 5.5, (s * 15.75, BACK_Y, RUN_Z - BR - 0.07)), "tyre")              #   so it is carried on its two margins only
    A(cylx(BR, 40, (0, BACK_Y, LOW_Z + BR + 0.07)), "tyre")                                         # bottom roller (driven)
    A(cut(bx(-24, 24, yf + 1.0, yf + 2.5, GATE_Z - 26, GATE_Z + 26), bx(-12.5, 12.5, yf, yf + 3.5, GATE_Z - 19, GATE_Z + 19)), "frame2")   # gate, window 25 x 38
    A(bx(-22, 22, yf + 3.0, yf + 9.0, GATE_Z - 24, GATE_Z + 24), "lamp")                            # light panel behind the film
    A(box(30, 40, 30, (0, yf - 78, GATE_Z)), "dark"); A(cyly(9, 16, (0, yf - 50, GATE_Z)), "lensglass")   # camera, looks +y
    A(cylx(4, 40, (0, BACK_Y, LOW_Z - 4.07)), "tyre")                                               # pinch roller under the bottom roller
    A(bx(25, 43, BACK_Y - 9, BACK_Y + 9, LOW_Z, LOW_Z + 18), "motor")
    A(bx(-19, 19, CUT_Y + 0.5, CUT_Y + 1.5, LOW_Z - 6, LOW_Z - 0.4), "gray")                        # anvil: on the roller side of the cut, so that the cut strip is free to fall
    A(bx(-6, 6, CUT_Y - 4, CUT_Y + 4, LOW_Z + 9, LOW_Z + 22), "heater")                             # knife solenoid
    return I
def knife3(): return [(bx(-19, 19, CUT_Y - 0.4, CUT_Y + 0.4, LOW_Z + 0.6, LOW_Z + 9), "blade")]     # moves -z by 1.6 to cut
def srail(s):
    """one of the two rails the cut strip lies on; they move apart to drop it"""
    x0, x1 = sorted((s * 14.5, s * 21.0))
    return [(bx(x0, x1, CUT_Y - 3 - STRIP - 4, CUT_Y - 3, LOW_Z - 1.3, LOW_Z - 0.2), "guide")]
def tray3():
    y0, y1, z0, z1 = TRAY; yw = TWR[2]                                                             # outer face of the front wall
    return [(cut(bx(-23, 23, y0, y1, z0, z1), bx(-21, 21, y0 + 2, y1 - 2, z0 + 2, z1 + 1)), "tray3"),
            (bx(-24, 24, yw, y0, z0 - 0.5, z1 + 0.5), "tray3"), (bx(-8, 8, yw - 5, yw, z0 + 10, z0 + 16), "gray")]      # face plate fills the opening in the wall; handle

def static3():
    return rails3() + M2.inlet_static() + [(H(e), m) for e, m in shell3() + boxes3() + stage3()] + \
           [(H(e), m) for e, m in feed_fix() + tank3() + tank_in() + motor_box() + dry_fix()] + \
           [(H(e), m) for e, m in cabinet()]

# ------------------------------------------------------------------ export
def export():
    G = {}; g = lambda n, it: G.__setitem__(n, K.export_group(n, it))
    g("static", static3()); g("lid", M2.lid()); g("carriage", M2.carriage())
    # 12-19 user: no tilting sleeve; the user lays the cassette down into a fixed open trough (lower half of the old keyed sleeve, end stop kept)
    _top = bx(-40, 60, M2.CAN_Y - 30, M2.CAN_Y + 30, M2.CZ + 2.0, M2.CZ + 40)
    g("cradle", M2.group_move([(e + f" | cut({_top})", m) for e, m in M2.cradle()[:2]], -M2.HINGE[0], 0, -M2.HINGE[1])); g("jaw", M2.group_move(M2.jaw(), -M2.JAW_H[0], 0, -M2.JAW_H[1]))
    sh, sp = M2.canister_items(); g("canister", sh); g("spool", sp)
    g("bladecar", bladecar3()); g("blade_park", M2.blade_items(M2.D_PARK) + [(mv(e, 0, 0, 0.9), m) for e, m in M2.blade_items(M2.D_PARK)])
    two = lambda it: it + [(mv(e, 0, 0, 0.9), m) for e, m in it]           # 12-19: lower + upper tongue (SB-3 principle), no adhesive tape
    for d in M2.DSTEPS: g(f"blade_{d:.1f}", two(M2.blade_items(d)))
    g("hub", LB.hub()); g("flangeF", LB.flange(-1)); g("flangeB", LB.flange(1)); g("mshaft", motor3())
    g("supply", drawers3()); g("chute", chute()); g("knife", knife3()); g("srailL", srail(-1)); g("srailR", srail(1)); g("tray3", tray3())
    ry, rz = REEL_LS
    meta = dict(DRUM=B.DRUM, XC0=XC0, ZF=ZF, CAN_Y=M2.CAN_Y, CZ=M2.CZ, Y_LIP=M2.Y_LIP, Y_NIP=M2.Y_NIP, FILM_Y=K2.FILM_Y, XS=M2.XS, BL=M2.BL, D_MAX=M2.D_MAX, D_WORK=M2.D_WORK,
                HAND=M2.HAND, MOUTH=-K2.X_LIP, D_PARK=M2.D_PARK, DSTEPS=[f"{d:.1f}" for d in M2.DSTEPS], HINGE=M2.HINGE, UPX=M2.UPX, UPZ=M2.UPZ, LX=M2.LXm, LY=M2.LYm,
                DECK=M2.DECK, XSTEP=M2.XSTEP, YSTEP=M2.YSTEP, LID_O=M2.LID_O, LID_OPEN=M2.LID_OPEN, CH_Y0=M2.CH_Y0, JAW_H=M2.JAW_H, CAM_C=M2.CAM_C, DZ=B.DZ, DX=B.DX, DY=B.DY,
                BLADE_Z=M2.BLADE_Z, CAP_R=K2.CAP_R, SLV=M2.SLV, KNIFE_Y=41.8,
                YS=YS, ZS=ZS, FILM_Z=FILM_Z, TURN=TURN, REEL_LS=[ry, rz], TANK=[T_Y0, T_Y1, T_Z0, ZS, TXH, TW], CH_P=CH_P, CH_L=CH_L, CH_TILT=CH_TILT, CH_LOAD=CH_LOAD, ALPHA=ALPHA, LIP=LIP, NOSE=NOSE, LEAD_OK=LEAD_OK, RUN_Z=RUN_Z, RUN_Y0=RUN_Y0,
                PULL_Y=PULL_Y, DUCT=DUCT, DUCT_V=DUCT_V, TWR=TWR, CAB=CAB, TAB=TAB, NIP_Z=NIP_Z, WELL=WELL, SVC=SVC, DRW_Z=DRW_Z, LIFT=-(DZc + TWR[4]), BACK_Y=BACK_Y, BR=BR, LOW_Z=LOW_Z, CUT_Y=CUT_Y, STRIP=STRIP, GATE_Z=GATE_Z, TRAY=TRAY,
                LB=dict(REEL=LB.REEL, PIV=LB.PIV, ZF=LB.ZF, R0=LB.R0, PITCH=LB.PITCH, FILM_L=LB.FILM_L, ARM=LB.ARM, COLLAR=LB.COLLAR, RIDE=LB.RIDE, G_TAPER=LB.G_TAPER, PIN=LB.PIN, LAND=LB.LAND, A_END=LB.A_END, RIB_W=LB.RIB_W, TURNS_LOAD=LB.TURNS_LOAD, TURNS_UNLOAD=LB.TURNS_UNLOAD, G_TIP=LB.G_TIP, GAP=LB.GAP, HOOK_X=2.0, STRAP_TH=LB.STRAP_TH, HUB_R=LB.HUB_R, R_OUT=LB.R_OUT, FL_R=LB.FL_R),
                ML=round((T_Y1 - T_Y0 - 2 * TW) * (2 * TXH - 2 * TW) * (rz - T_Z0 - TW) / 1000.0))
    K.write(G, meta); print("drying run z", round(RUN_Z, 2), "from y", round(RUN_Y0, 2), "bath to the reel axis mL", meta["ML"])

# ------------------------------------------------------------------ checks
DROP = ("base = ", "drum = ", "dbear = ", "rails = ", "stage = ", "bladecar = ", "can = ")
def pose(r_out=LB.R0, turns=LB.TURNS_LOAD, spin=None, chute_deg=CH_LOAD, tray_out=0.0, rail_open=0.0, knife_dn=0.0, lead=0.0, **kw):
    L = [l for l in M2.pose(**kw).splitlines() if l and not l.startswith(DROP)]
    car = f" | move{P(*HOME)}"
    ga, reel_deg, _ = LB.guide_pose(r_out, turns)                              # follower pins in the spiral groove: reel angle and guide angle belong together
    if spin is not None: ga, reel_deg = LB.guide_out(spin), spin               # processing: the reel spins on, the pins ride outside the last rib turn
    RP = f" | rot(0, {reel_deg:.2f}, 0) | move{P(LB.REEL[0], 0, LB.REEL[1])}{LBPOST}{car}"
    L += [K.solid("rails3", rails3()), K.solid("stage", stage3(), car), K.solid("feedfix", feed_fix(), car), K.solid("tank3", tank3(), car), K.solid("tankin", tank_in(), car),
          K.solid("dryfix", dry_fix(), car), K.solid("motor3", motor_box(), car), K.solid("hub", LB.hub(), RP), K.solid("flanges", LB.flange(-1) + LB.flange(1), RP), K.solid("mshaft", motor3(), RP),
          K.solid("guide", LB.guide(), f" | rot(0, {-ga:.3f}, 0) | move{P(LB.PIV[0], 0, LB.PIV[1])}{LBPOST}{car}"),
          K.solid("chute", chute_at(chute_deg), car), K.solid("knife", knife3(), f" | move{P(0, 0, -knife_dn)}{car}"),
          K.solid("srails", [(mv(e, s * rail_open, 0, 0), m) for s in (-1, 1) for e, m in srail(s)], car),
          K.solid("tray3", tray3(), f" | move{P(0, -tray_out, 0)}{car}"), K.solid("shellw", shell3()[:3], car), K.solid("boxes", boxes3() + drawers3(), car)]
    if kw.get("can", True): L.append(can3("can", kw.get("tilt", 0.0), kw.get("up", 0.0), lead))
    if kw.get("d") is not None: L.append(K.solid("bladecar", bladecar3(kw["d"]), car))
    return L

EXPECT = {p for p in M2.EXPECT if not ({"drum", "dbear", "base", "rails"} & set(p))} | \
         {("cblock", "rails3"), ("hub", "flanges"), ("tank3", "tankin"), ("mshaft", "tankin"), ("dryfix", "knife"), ("motor3", "mshaft"), ("shellw", "boxes"), ("tank3", "motor3")}   # the drawer faces sit in the wall openings   # the knife hangs on its solenoid
def checks():
    U = dict(tilt=90, jaw_deg=-100); S = XC0 + M2.XS
    PK = dict(d=M2.D_PARK)                                                      # the parked blade stays in front of the mouth all the time
    cases = [("insert_40", dict(U, **PK, up=40, lid_deg=M2.LID_OPEN)), ("loaded_open", dict(U, **PK, lid_deg=M2.LID_OPEN)), ("lid_45", dict(U, **PK, lid_deg=-45)), ("loaded_shut", dict(U, **PK)),
             ("leader_loaded", dict(U, **PK, lead=LEAD_OK)),
             *[(f"tip_{a}", dict(PK, tilt=a, jaw_deg=-100)) for a in (75, 60, 45, 30, 15, 0)],
             *[(f"tipL_{a}", dict(PK, tilt=a, jaw_deg=-100, lead=LEAD_OK)) for a in (75, 60, 45, 30, 15, 0)],
             *[(f"tipL80_{a}", dict(PK, tilt=a, jaw_deg=-100, lead=80.0)) for a in (75, 60, 45, 30, 15, 8, 0)],     # the longest leader: may only come to rest on the edge guides
             *[(f"jaw_{a}", dict(PK, jaw_deg=-a)) for a in (80, 60, 40, 20, 6, 0)], ("jawL_0", dict(PK, lead=LEAD_OK)),
             *[(f"pick_{a}", dict(jaw_deg=-6, d=float(a))) for a in (-60, -40, -20, 0, 20, 40)], ("handoff", dict(d=-M2.HAND)),
             ("pick_75", dict(jaw_deg=-6, d=M2.D_MAX, chute_deg=CH_TILT)),
             ("wind_start", dict(PK)), *[(f"wind_{r}", dict(PK, r_out=float(r))) for r in (15, 17, 20, 26, 31)], ("wind_full", dict(PK, r_out=LB.R_OUT)),
             *[(f"spin_{a}", dict(PK, r_out=LB.R_OUT, spin=float(a))) for a in (0, 90, 180, 270)],
             *[(f"unwind_{r}", dict(PK, r_out=float(r), turns=LB.TURNS_UNLOAD, chute_deg=CH_TILT)) for r in (36, 30, 22, 15)],
             *[(f"chute_{a}", dict(PK, r_out=LB.R_OUT, chute_deg=float(a))) for a in (47, 51, 55, 59, 63, 67, 71, 75)],
             ("cut", dict(PK, chute_deg=CH_TILT, knife_dn=1.6)), ("drop", dict(PK, chute_deg=CH_TILT, rail_open=9.0)),
             *[(f"tray_{a}", dict(PK, tray_out=float(a))) for a in (30, 60, 100, 140, 180, 220, 265)],
             ("eject", dict(U, **PK, lid_deg=M2.LID_OPEN, up=30))]
    only = sys.argv[2].split(',') if len(sys.argv) > 2 else None
    if only: cases = [c for c in cases if any(c[0].startswith(o) for o in only)]
    bad, tight, nq, rests = [], {}, 0, []
    for tag, kw in cases:
        L = pose(**kw); names = [l.split(" = ")[0] for l in L if " = " in l and not l.startswith("units")]
        prs = [(a, b) for i, a in enumerate(names) for b in names[i + 1:] if "shellw" not in (a, b) or {a, b} in ({"shellw", "tray3"}, {"shellw", "boxes"})]
        lying = kw.get("tilt", 0) == 0
        rows = K.clearances([l for l in L if not l.startswith("units")], "chk_" + tag, prs); nq += len(rows)
        for a, b, st, md in rows:
            exp = (a, b) in EXPECT or (b, a) in EXPECT or ({a, b} == {"dog", "can"} and lying) or (tag == "jawL_0" and {a, b} == {"idler", "can"})   # the nip holds the leader
            if st != "CLEAR" and not exp and tag.startswith("tipL80") and {a, b} == {"can", "feedfix"}: rests.append((tag, st))   # the 80 mm leader lands on the edge guides
            elif st != "CLEAR" and not exp: bad.append((tag, a, b, st))
            elif st == "CLEAR" and md is not None and not exp and md < tight.get((a, b), (9e9,))[0]: tight[(a, b)] = (md, tag)
        print(tag, len(rows), "queries", flush=True)
    json.dump(dict(cases=len(cases), queries=nq, problems=bad, tightest=sorted(([round(v[0], 3), v[1], a, b] for (a, b), v in tight.items()))[:40]),
              open(os.path.join(OUT, "checks_part.json" if only else "checks_v3.json"), "w"), indent=1)
    print("cases", len(cases), "queries", nq, "problems", len(bad), "| 80 mm leader on the edge guides:", rests)
    for b in bad: print("  PROBLEM", *b)
    for (a, b), v in sorted(tight.items(), key=lambda kv: kv[1][0])[:34]: print("  tight", v[1], a, b, round(v[0], 3))

def selfcheck():
    """overlaps INSIDE the new fixed groups, which the pose checks cannot see (one solid per group there)"""
    its = [(n, i, e) for n, fn in (("feed", feed_fix), ("stage", stage3), ("tank", tank3), ("tin", tank_in), ("mot", motor_box), ("dry", dry_fix), ("box", boxes3), ("drw", drawers3),
                                              ("shell", shell3), ("rail", lambda: [(mv(e, -XC0, -DYc, -DZc), m) for e, m in rails3() + M2.inlet_static()]))
           for i, (e, m) in enumerate([(H(e), m) for e, m in fn()])]
    sol = [f"{n}{i} = {e}" for n, i, e in its] + [f"cab{i} = {H(e)}" for i, (e, m) in enumerate(cabinet())]; nm = [x.split(" = ")[0] for x in sol]
    allp = [(a, b) for i, a in enumerate(nm) for b in nm[i + 1:]]; step = 3900 - len(sol); rows = []      # sculta runs at most 4096 statements per script
    for k in range(0, len(allp), step): rows += K.clearances(sol, "selfcheck", allp[k:k + step])
    hit = [r for r in rows if r[2] != "CLEAR"]
    print("selfcheck items", len(its), "queries", len(rows), "not clear", len(hit))
    for a, b, st, md in hit: print("  ", a, b, st)
    json.dump(hit, open(os.path.join(OUT, "selfcheck.json"), "w"))

if __name__ == "__main__":
    mode = sys.argv[1] if len(sys.argv) > 1 else "all"
    if mode in ("export", "all"): export()
    if mode in ("checks", "all"): checks()
    if mode in ("self", "all"): selfcheck()
