"""Daylight developing box for 135 film - own design of the same functional type as the ars-imago LAB-BOX (135 kit).

Part list follows the product (user's screenshots 12-16, E:/EDesktop/BOX): lid, tank, 135 module, knob, film guide, reel hub,
135 reel (two halves).  Working principle from the LAB-BOX user manual (read 12-16):
  cassette lies in the side module; the leader goes under two steel pins and is hooked by a metal clip on a strap fixed to the
  reel hub; lid on; the outer knob turns the reel clockwise and winds the film onto a spiral reel from the core outward; when
  the knob stops, a lever on the back pushes a saw-tooth blade up against the pins and cuts the film from the cassette;
  chemistry is poured in and out through a light trap in the front of the lid; 300 mL = half full + continuous rotation,
  490 mL = full + intermittent.  Product size 182 x 98 x 124 mm, 750 g.
Everything else (all shapes and dimensions, how the guide bows the film, the light traps) is MY OWN design: not measured from
the product, not printed, not tested for light or leaks.  135 only.

Frame: mm, X right, Y back (front = -y, where the knob is), Z up.  Bottom of the box at z = 0.
Run:  python labbox.py export | checks | all
"""
import os, sys, math, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from labkit import Kit, ROOT, f, P, box, bx, cylx, cyly, cylz, mv, cut, union, roty, rotx
_argv = sys.argv; sys.argv = sys.argv[:1]
import machine_v2 as M2                                 # ISO 1007 cassette model only
sys.argv = _argv

OUT = os.path.join(ROOT, "web", "labbox"); os.makedirs(OUT, exist_ok=True)
C = {
    "tank": ((0.93, 0.45, 0.13), "alpha=0.30"), "module": ((0.20, 0.21, 0.24), "alpha=0.32"), "inner": ((0.16, 0.16, 0.18), "roughness=0.7"),
    "lidc": ((0.14, 0.14, 0.16), "roughness=0.6"), "steel": ((0.78, 0.80, 0.84), "metallic=0.8, roughness=0.25"),
    "reel": ((0.90, 0.90, 0.86), "roughness=0.5"), "hub": ((0.55, 0.57, 0.62), "roughness=0.5"), "knob": ((0.93, 0.45, 0.13), "roughness=0.5"),
    "guide": ((0.25, 0.62, 0.90), "roughness=0.5"), "blade": ((0.85, 0.87, 0.92), "metallic=0.9, roughness=0.2"), "lever": ((0.60, 0.62, 0.66), "roughness=0.5"),
    "gasket": ((0.85, 0.15, 0.15), "roughness=0.7"), "glass": ((0.80, 0.90, 0.95), "alpha=0.30"), "clip": ((0.80, 0.82, 0.86), "metallic=0.9, roughness=0.2"),
    "can": M2.C["can"], "dark": M2.C["dark"], "film": M2.C["film"], "core": M2.C["core"],
}
K = Kit(OUT, C)

# ------------------------------------------------------------------ dimensions
W = 3.0                                        # wall
TX0, TX1 = 0.0, 122.0                          # tank outside, x
MX0 = -74.0                                    # module outside, left face (module = MX0 .. 0, with its own right wall)
YH = 33.0                                      # half depth outside (inside +-30: a cassette with both hubs is up to 57.7 long)
RIM = 112.0                                    # top edge of tank and module
REEL = (60.0, 52.0)                            # reel axis (x, z), along y
FL_R, FL_T, GAP = 49.0, 2.5, 35.5              # flange radius, thickness, distance between the flanges
HUB_R, SHAFT_R = 12.5, 5.0
STRAP_TH = 6.6                                 # the strap lies on the hub over this angle (rad) before the film starts.  Strap = 88 mm long, 6 mm wide
                                               # (12-17, user: a little shorter than drawn (was 7.4 = 98 mm), and very narrow (was 12 mm)).  88 = hook point of
                                               # the hand box (79.5 mm of path to the core) + 0.6 rad left on the hub.  The reel still turns 0.85-1.0 turn while
                                               # the head is pulled in: that is set by where the clip waits, not by the strap length (sim/film/startup_pins.py)
R0, PITCH = 14.0, 3.4                          # 12-19 user: everything at the guide thicker and bigger -> pitch 2.2 -> 3.0
#                         # spiral: radius of the first film turn, radial pitch
FILM_L = 1600.0                                # 36 exposures
R_OUT = math.sqrt(R0 * R0 + PITCH * FILM_L / math.pi)      # outer turn when all the film is on (36.3)
RIB, RIB_W = 1.0, 1.2                          # spiral ribs: stand this far in from each flange, radial width
ZF = 96.0                                      # film line from the cassette mouth to the guide
CAN = (-57.0, ZF - M2.K.FILM_Y)                # cassette axis (x, z), along y; mouth up, film leaves to +x at z = ZF
PIN_X = (-37.0, -30.5); PIN_R = 1.5; PIN_Z = ZF + 0.07 + 0.25 + PIN_R
BLADE_XC, BLADE_T = -33.75, 0.8; BLADE_PARK, BLADE_CUT = ZF - 3.0, ZF + 2.6      # blade top edge
HOLD_X = -9.0                                  # hold-down stubs above the film margins, same place as the round lip of machine_v3 (9 mm before the tank wall)
HOOK_X = -12.0                                 # the film head is clipped here (open bay between the pins and the tank)
COLLAR = 2.5                                   # edge collars on the guide pivot: the film bends over them
PIV = (9.0, ZF - COLLAR); ARM = 54.0           # film guide pivot (x, z); arm length
G_ROOT, G_TIP, G_WALL, G_TAPER = 17.7, 14.5, 2.0, 20.0     # guide cheeks: inner half width at the root / at the tip, wall, taper length
G_Z = (COLLAR, COLLAR + 12.0)                   # cheeks stand above the film line (film bows upward between them)
RIDE = 1.2                                     # film line at the guide tip rides this far above the outer turn
# edge channels in the guide (12-17, from simulation step 2; user approved): a ledge under each film margin and a lip above it
LEDGE_W, LEDGE_T = 2.2, 1.0                    # ledge: width under the film margin, thickness (top = film line)
LIP_W, LIP_H, LIP_T = 1.0, 1.2, 0.8            # lip: width over the margin, clear height above the ledge, thickness.  LIP_H: simulation passes 1.5 turns with
                                               # 0.7 / 0.9 / 1.0 / 1.2 / 1.3 and fails with 1.4 / 1.6.  1.0 was tried as "middle of the window" on 12-17 but its 3-turn run
                                               # (h30) lost one edge to the groove inside at 0.84 turn and jammed, while 1.2 passes 3 turns (v30) and four disturbances: back to 1.2
CH_X0, RAMP_DN, RAMP_UP = 7.0, 3.5, 4.0        # funnel entry: from here to G_TAPER the ledge rises by RAMP_DN and the lip comes down by RAMP_UP
TIE = (42.0, 48.0, 15.0, 16.5)                 # second bridge near the tip (x0, x1, z0, z1): ties the two 0.6 mm cheeks together so the bowed film cannot
                                               # spread them into the rib tips (0.25 mm away).  The film bow reaches z = 10.2 in the simulation
LIP_END = 6.0                                  # the lip stops this far before the tip (the film must be free to narrow before it passes the rib tips)
LID_Z0, LID_Z1 = RIM - 12.0, RIM + 14.0        # lid: skirt bottom, top
KNOB_Y = (-(YH + 18.0), -(YH + 2.0)); DRIVE_Y1 = -8.0       # knob body; the drive shaft ends here, inside the hub
STUB_Y = (GAP / 2 + FL_T, YH - W - 0.6)        # back stub of the hub, lies in an open saddle on the back wall
LEVEL_HALF, LEVEL_FULL = REEL[1], REEL[1] + R_OUT + 1.5
AREA = (TX1 - 2 * W) * (2 * (YH - W))          # liquid surface (reel displacement ignored)
ML_HALF, ML_FULL = AREA * (LEVEL_HALF - W) / 1000.0, AREA * (LEVEL_FULL - W) / 1000.0

def shell(x0, x1, y0, y1, z0, z1, w=W):
    """open-top box"""
    return cut(bx(x0, x1, y0, y1, z0, z1), bx(x0 + w, x1 - w, y0 + w, y1 - w, z0 + w, z1 + 1))

WINDOW = bx(-W - 1, W + 1, -19.0, 19.0, ZF - 3.0, ZF + 4.5)        # film passage through the two walls between module and tank

def tank():
    I = []; A = lambda e, m: I.append((e, m))
    yb = YH - W
    A(cut(shell(TX0, TX1, -YH, YH, 0, RIM), WINDOW, cyly(SHAFT_R + 0.2, 8, (REEL[0], -YH + W / 2, REEL[1]))), "tank")
    sad = cut(bx(REEL[0] - 9, REEL[0] + 9, yb - 3.5, yb, REEL[1] - 9, REEL[1] + 9), cyly(SHAFT_R + 0.2, 5, (REEL[0], yb - 1.75, REEL[1])),
              bx(REEL[0] - SHAFT_R - 0.2, REEL[0] + SHAFT_R + 0.2, yb - 4.5, yb + 1, REEL[1], REEL[1] + 10))
    A(sad, "inner")                                                                                                                  # open saddle for the hub stub, back wall
    A(cut(cyly(8.5, 2.0, (REEL[0], -yb + 1.0, REEL[1])), cyly(SHAFT_R + 0.15, 3, (REEL[0], -yb + 1.0, REEL[1]))), "gasket")          # lip seal round the drive shaft, front wall
    for s in (-1, 1):                                                                                                                 # pivot bosses of the film guide
        y0, y1 = sorted((s * (yb - 3.0), s * yb)); c0, c1 = sorted((s * (yb - 3.6), s * (yb - 0.2)))                               # open-top slots: the guide drops in from above
        A(cut(bx(PIV[0] - 4, PIV[0] + 4, y0, y1, PIV[1] - 4, PIV[1] + 8), cyly(1.7, 3.4, (PIV[0], s * (yb - 1.9), PIV[1])),
              bx(PIV[0] - 1.7, PIV[0] + 1.7, c0, c1, PIV[1], PIV[1] + 9)), "inner")
    return I

def module():
    I = []; A = lambda e, m: I.append((e, m))
    slot = bx(BLADE_XC - 2.6, BLADE_XC + 2.6, YH - W - 1, YH + 1, 71.5, 86.5)                         # lever slot, back wall
    A(cut(shell(MX0, 0, -YH, YH, 0, RIM), WINDOW, slot), "module")
    A(cut(bx(CAN[0] - 13.5, CAN[0] + 13.5, -21, 21, 58, CAN[1]), cyly(M2.K.CAP_R + 0.35, 44, (CAN[0], 0, CAN[1]))), "inner")   # saddle the cassette lies in
    A(bx(CAN[0] - 13.5, CAN[0] + 13.5, -21, 21, W, 58), "inner")
    for x in PIN_X: A(cyly(PIN_R, 2 * (YH - W), (x, 0, PIN_Z)), "steel")                              # the two pins the film goes under (counter-blade)
    for s in (-1, 1):                                                                                 # hold-down pins 18 mm before the guide pivot (12-17): without them the film
        A(cyly(3.5, 8.0, (HOLD_X, s * (YH - W - 4.0), PIN_Z)), "inner")                               # hangs free for 40 mm and the simulation fails (h_box 31/134; with them
        A(cyly(PIN_R, YH - 9.0, (HOLD_X, s * (YH + 9.0) / 2, PIN_Z)), "steel")                        # h_box2 134/134).  Stubs over the film margins only: the clip (|y| < 6) passes between
    return I

def blade():
    """parked pose; moves +z by BLADE_CUT - BLADE_PARK.  Saw-tooth edge: it pierces the film that the two pins hold down"""
    I = []; A = lambda e, m: I.append((e, m))
    yb = YH - W; n = 13; hw = 19.5; xc = BLADE_XC; pts = [(-74.0, -hw)]
    for k in range(n + 1):
        y = -hw + 2 * hw * k / n; pts.append((-(BLADE_PARK - 2.4), y))
        if k < n: pts.append((-BLADE_PARK, y + hw / n))
    pts.append((-74.0, hw))
    A("extrude2d([" + ", ".join(f"({u:.3f}, {v:.3f})" for u, v in pts) + f"], {f(xc - BLADE_T / 2)}, {f(xc + BLADE_T / 2)}) | rot(0, 90, 0)", "blade")   # (u, v, w) -> (w, v, -u)
    A(bx(xc - 2, xc + 2, -19.5, yb - 1.4, 73, 79), "lever")                                           # carrier bar
    A(bx(xc - 6.25, xc + 6.25, yb - 1.4, yb - 0.4, 61, 90), "lever")                                  # shutter plate behind the slot (light)
    A(bx(xc - 2, xc + 2, yb - 0.4, YH + 1.5, 73, 79), "lever")                                        # through the slot
    A(bx(xc - 5, xc + 5, YH + 1.5, YH + 6.5, 70.5, 81.5), "lever")                                    # the lever outside, on the back
    return I

SLOT_Y = (-(YH - W) + 0.5, -(YH - W) + 7.5)       # pouring slot in the lid top, front
TRAY_Z = RIM + 2.0
def lid():
    """closed pose.  Light trap: slot -> tray under it -> over the back edge of the tray -> under a hanging baffle"""
    I = []; A = lambda e, m: I.append((e, m))
    g = 0.25
    A(cut(bx(MX0 - W - g, TX1 + W + g, -YH - W - g, YH + W + g, LID_Z0, LID_Z1),
          bx(MX0 - g, TX1 + g, -YH - g, YH + g, LID_Z0 - 1, LID_Z1 - W),
          bx(20, 100, SLOT_Y[0], SLOT_Y[1], LID_Z1 - W - 1, LID_Z1 + 1)), "lidc")
    yi = -(YH - W) + 0.4
    A(bx(14, 106, yi, yi + 13.0, TRAY_Z, TRAY_Z + 1.5), "lidc")                                       # tray (light from the slot lands here)
    A(bx(14, 106, yi + 16.0, yi + 17.2, RIM, LID_Z1 - W), "lidc")                                     # hanging baffle, 3 mm behind the tray edge
    for x in (12.8, 106.0): A(bx(x, x + 1.2, yi, yi + 17.2, RIM, LID_Z1 - W), "lidc")                 # end cheeks carry the tray
    return I

RIB_N = int(math.ceil((R_OUT + PITCH - R0) / PITCH * 48)) + 2       # variant B: the rib ends at the mouth (outer turn).  Was + 13 + 40 # points of the rib centre line, 48 per turn.  +40: the follower pins run ONE TURN
                                                                     # outside the film (see guide_pose), so the rib goes on for another 0.83 turn
def spiral_pts(t):
    """closed outline of one spiral rib (centre line r = R0 - PITCH/2 + PITCH * turns), width t; in (x, -z)"""
    n = RIB_N; rc0 = R0 - PITCH / 2
    def pt(k, off):
        a = 2 * math.pi * k / 48; r = rc0 + PITCH * k / 48 + off
        return (r * math.cos(a), -r * math.sin(a))
    lead = lambda k: -t / 2 + 0.08 + (t - 0.08) * min(1.0, k / 8.0)         # first 60 deg: the outer face rises from the hub (lead-in for the pins)
    return [pt(k, lead(k)) for k in range(n)] + [pt(k, -t / 2) for k in range(n - 1, -1, -1)]

STRAP_TH_DEG = math.degrees(STRAP_TH) % 360
def hub():
    """variant B: plain hub (no teeth, no strap slot).  Bore for the inner magnet stub in front, stub at the back"""
    h = cut(cyly(HUB_R, GAP + 2 * FL_T, (0, 0, 0)), cyly(SHAFT_R + 0.2, 14, (0, -(GAP / 2 + FL_T) + 6.0, 0)))
    return [(h, "hub"), (cyly(SHAFT_R, STUB_Y[1] - STUB_Y[0] + 0.5, (0, (STUB_Y[0] - 0.5 + STUB_Y[1]) / 2, 0)), "hub")]

MOUTH_DEG = math.degrees((R_OUT - R0) / (PITCH / (2 * math.pi)))          # reel-frame spiral angle of the mouth: the groove centre is at R_OUT there
def flange(s):
    """one half of the 135 reel (s = -1 front, +1 back): disc with flow windows, outer wings, spiral rib on the inner face.
    Going outward the spiral turns counter-clockwise seen from the front, so a reel turned clockwise winds the film outward"""
    I = []; A = lambda e, m: I.append((e, m))
    yc = s * (GAP / 2 + FL_T / 2)
    fl = cut(cyly(FL_R, FL_T, (0, yc, 0)), cyly(HUB_R + 0.01, FL_T + 2, (0, yc, 0)))
    for k in range(6): fl += f" | cut({roty(box(15, FL_T + 2, 11, (28.5, yc, 0)), 60 * k)})"          # flow windows
    A(fl, "reel")
    for k in range(6): A(roty(box(22, 1.8, 2.2, (29, s * (GAP / 2 + FL_T + 0.9), 0)), 60 * k + 30), "reel")   # outer wings stir the bath
    y0, y1 = sorted((s * (GAP / 2 - RIB), s * (GAP / 2 + 0.3)))
    A("extrude2d([" + ", ".join(f"({x:.3f}, {v:.3f})" for x, v in spiral_pts(RIB_W)) + f"], {f(y0)}, {f(y1)}) | rot(-90, 0, 0)", "reel")   # (x, v, w) -> (x, w, -v)
    # variant B: one-way ball at the mouth (steel ball in a ramp pocket, as in darkroom auto-load reels) + its release tab on the rim.
    # The ball lets the film edge go inward only; the fork on the tank roof presses the tab to lift the ball for unloading
    bd = MOUTH_DEG + 5.0                                     # just outside the mouth, where the film edge is still free of the outer rib
    br, by = R_OUT + 1.65, s * (GAP / 2 - 1.45)              # ball centre: it rests on the back of the film edge
    cage = cut(box(5.0, 2.7, 5.6, (R_OUT + 2.5, s * (GAP / 2 - 1.35), 0)), f"sphere(1.75, segs=20) | move{P(br, by, 0)}",
               f"box(3.6, 3.6, 3.6, at={P(br - 2.0, by, 0)})")                                                             # pocket open toward the film
    A(roty(cage, -bd), "reel")
    A(roty(f"sphere(1.5, segs=20) | move{P(br, by, 0)}", -bd), "steel")                                                    # the one-way ball
    A(roty(cyly(0.8, FL_T + 3.2, (br + 0.6, s * (GAP / 2 + FL_T / 2 + 0.4), 0)), -bd), "steel")                             # lifter pin through the flange
    A(roty(box(4.2, 1.2, 6.5, (FL_R - 0.3, s * (GAP / 2 + FL_T + 1.4), 0)), -bd), "servo")                                  # release paddle outside the flange
    return I

def reel(): return hub() + flange(-1) + flange(1)

def knob():
    """reel frame: knob outside the front wall with the drive shaft that goes through the seal into the hub"""
    I = []; A = lambda e, m: I.append((e, m))
    yc, ln = (KNOB_Y[0] + KNOB_Y[1]) / 2, KNOB_Y[1] - KNOB_Y[0]
    A(cyly(20, ln, (0, yc, 0)), "knob")
    A(cyly(SHAFT_R, DRIVE_Y1 - KNOB_Y[1] + 0.5, (0, (KNOB_Y[1] - 0.5 + DRIVE_Y1) / 2, 0)), "steel")
    for k in range(12): A(roty(box(3, ln, 3, (20.5, yc, 0)), 30 * k), "knob")
    A(box(3, 1.2, 12, (0, KNOB_Y[0] - 0.6, 11)), "inner")                                             # mark
    return I

def guide():
    """film guide in its own frame: pivot = origin, arm along +x, film line at z = COLLAR.  The film bends over two edge collars
    on the pivot, then runs between two cheeks that narrow from flat film width to a width that passes between the spiral ribs:
    the film bows across its width, and opens into the grooves behind the tip"""
    I = []; A = lambda e, m: I.append((e, m))
    yb = YH - W
    for s in (-1, 1):
        pts = [(0, s * G_ROOT), (G_TAPER, s * G_TIP), (ARM, s * G_TIP), (ARM, s * (G_TIP + G_WALL)), (G_TAPER, s * (G_TIP + G_WALL)), (0, s * (G_ROOT + G_WALL))]
        if s > 0: pts = pts[::-1]
        A("extrude2d([" + ", ".join(f"({f(float(x))}, {f(float(y))})" for x, y in pts) + f"], {f(G_Z[0] - LEDGE_T)}, {f(G_Z[1])})", "guide")
        # edge channel: ledge + lip along the straight part, both run out into a funnel along the taper.  ONE smooth surface each when
        # printed: in the simulation a 0.03 mm step facing the moving film was enough to jam it
        yw = lambda x: G_ROOT - (G_ROOT - G_TIP) * min(x, G_TAPER) / G_TAPER                           # inner face of the cheek
        def strip(x0, x1, w, z0, z1):
            q = [(x0, s * (yw(x0) - w)), (x1, s * (yw(x1) - w)), (x1, s * (yw(x1) + 0.3)), (x0, s * (yw(x0) + 0.3))]   # 0.3 into the cheek wall: one body
            if s < 0: q = q[::-1]
            return "extrude2d([" + ", ".join(f"({f(float(x))}, {f(float(y))})" for x, y in q) + f"], {f(float(z0))}, {f(float(z1))})"
        A(strip(G_TAPER, ARM, LEDGE_W, G_Z[0] - LEDGE_T, G_Z[0]), "guide")                             # ledge, straight part
        A(strip(G_TAPER, ARM - LIP_END, LIP_W, G_Z[0] + LIP_H, G_Z[0] + LIP_H + LIP_T), "guide")       # lip, straight part
        run = G_TAPER - CH_X0; a_dn, a_up = math.degrees(math.atan2(RAMP_DN, run)), math.degrees(math.atan2(RAMP_UP, run)); ym = s * (G_ROOT + G_TIP) / 2
        A(cut(strip(CH_X0, G_TAPER, LEDGE_W, G_Z[0] - RAMP_DN - LEDGE_T - 0.5, G_Z[0]),                # ledge funnel: sloping plate whose top rises to the ledge
              f"box(60, 12, 12, at={P(0, 0, 6)}) | rot(0, {-a_dn:.3f}, 0) | move{P(G_TAPER, ym, G_Z[0])}",
              f"box(60, 12, 12, at={P(0, 0, -6)}) | rot(0, {-a_dn:.3f}, 0) | move{P(G_TAPER, ym, G_Z[0] - LEDGE_T)}"), "guide")
        A(cut(strip(CH_X0, G_TAPER, LIP_W, G_Z[0] + LIP_H, G_Z[0] + LIP_H + RAMP_UP + LIP_T + 1.0),          # lip funnel: its underside comes down to the lip
              f"box(60, 12, 12, at={P(0, 0, -6)}) | rot(0, {a_up:.3f}, 0) | move{P(G_TAPER, ym, G_Z[0] + LIP_H)}",
              f"box(60, 12, 12, at={P(0, 0, 6)}) | rot(0, {a_up:.3f}, 0) | move{P(G_TAPER, ym, G_Z[0] + LIP_H + LIP_T)}"), "guide")
        y0, y1 = sorted((s * (G_ROOT + 0.3), s * (yb - 3.4)))                                          # 0.3 into the cheek wall: one printable body
        A(bx(-3, 3, y0, y1, -3, G_Z[1] + 1.5), "guide")                                               # pivot blocks beside the film
        c0, c1 = sorted((s * 14.0, s * (G_ROOT + G_WALL)))
        A(cyly(COLLAR, c1 - c0, (0, (c0 + c1) / 2, 0)), "guide")                                      # edge collar: touches the film margin only
    A(bx(-3, 9, -(yb - 3.4), yb - 3.4, G_Z[1], G_Z[1] + 1.5), "guide")                                # bridge over the film
    A(bx(TIE[0], TIE[1], -(G_TIP + G_WALL), G_TIP + G_WALL, TIE[2], TIE[3]), "guide")                 # tie bridge near the tip
    for s in (-1, 1): A(bx(TIE[0], TIE[1], *sorted((s * G_TIP, s * (G_TIP + G_WALL))), G_Z[1] - 0.2, TIE[2] + 0.2), "guide")
    for s in (-1, 1):                                                                                 # follower pins: run in the spiral groove
        y0, y1 = sorted((s * (G_TIP + G_WALL - 0.1), s * (GAP / 2 - 0.3)))
        A(cyly(PIN[2], y1 - y0, (PIN[0], (y0 + y1) / 2, PIN[1])), "steel")
        if PIN[1] - 0.6 < G_Z[0] - LEDGE_T: A(bx(PIN[0] - 2.5, PIN[0] + 0.6, *sorted((s * G_TIP, s * (G_TIP + G_WALL))), PIN[1] - 0.6, G_Z[0] + 0.5), "guide")   # the cheek reaches down to the pin
        if BOSS[0] > 0: A(bx(PIN[0] - BOSS[3], PIN[0] + BOSS[3], *sorted((s * (G_TIP - BOSS[0]), s * (G_TIP + 0.1))), BOSS[1], BOSS[2]), "guide")   # pin seat: cheek thickened inward at the pin (12-18, sim b08hi: all 8 cases pass)
    A(cyly(1.5, 2 * yb - 1.0, (0, 0, 0)), "steel")                                                    # pivot pin
    return I

BOSS = (0.0, 4.0, 6.0, 1.5)                     # pin seat on each cheek: inward thickness, z0, z1, half length along the arm (cheek 0.6 -> 1.4 at the pin)
PIN = (ARM - 1.2, 4.2, 1.0)                     # follower pins on both cheeks at the tip: guide-local (x, z), radius.  Groove width = PITCH - RIB_W = 1.4
LAND = 3.0                                      # the film opens into the groove this far (arc, mm) behind the tip
# 12-18 (user approved): the pins run ONE TURN OUTSIDE the groove the film is laid into (TURNS_LOAD = 1; that is where the start-up leaves
# them anyway) and sit 2.7 mm higher on the guide (z 4.2; was COLLAR - 1.0 = 1.5), so the tip stays 0.34-0.65 mm above the turn being laid.
# Simulation with the corrected start (film_mj.py, 12-17/18): 3 inner turns 306/306 (n_k42_30), 1.5 turns with 0.3 mm skew 134/134
# (n_k42_skew), mid turn r 24 76/76 (n_k42_m), outer turn r 33 94/94 (n_k42_o).  Usable tip height 0.35-0.65: 0.2 fails at the inner
# turns (n_i02_30), 0.8 fails at the outer turn (n_o08).  History: pins in the film's own groove (z 1.5, TURNS_LOAD 0) also wind, but
# the start-up cannot put them there; z 4.5 lets the tip sink to 0.18 mm after 2 turns and fails there (gk3_30)
PB = PITCH / (2 * math.pi)
A_END = 2 * math.pi * (RIB_N - 1) / 48          # spiral angle at which the rib ends (reel frame; the groove centre at angle b has radius R0 + PB * b)
RHO_A, DELTA = math.hypot(ARM, COLLAR), math.atan2(COLLAR, ARM)
def guide_angle(r_out):
    """arm direction (deg, in the x-z plane) so that the film line at the tip is RIDE above the turn of radius r_out, upper side.
    Only a starting value now: the real angle comes from the pins in the groove (guide_pose)"""
    dx, dz = REEL[0] - PIV[0], REEL[1] - PIV[1]; D = math.hypot(dx, dz); rho = r_out + RIDE
    c = (RHO_A * RHO_A + D * D - rho * rho) / (2 * RHO_A * D)
    return math.degrees(math.atan2(dz, dx) + math.acos(max(-1.0, min(1.0, c))) - DELTA)
def _tip(al):
    """guide at arm angle al (rad): film line at the tip and pin centre, relative to the reel axis"""
    u, n = (math.cos(al), math.sin(al)), (-math.sin(al), math.cos(al))
    F = (PIV[0] + COLLAR * n[0] + ARM * u[0] - REEL[0], PIV[1] + COLLAR * n[1] + ARM * u[1] - REEL[1])
    Q = (PIV[0] + PIN[1] * n[0] + PIN[0] * u[0] - REEL[0], PIV[1] + PIN[1] * n[1] + PIN[0] * u[1] - REEL[1])
    return F, Q
def _bisect(g, a, b):
    ga = g(a)
    for _ in range(50):
        m = (a + b) / 2
        if (g(m) > 0) == (ga > 0): a = m
        else: b = m
    return (a + b) / 2
TURNS_LOAD, TURNS_UNLOAD = 1.0, 2.0   # load: pins one turn outside the groove the film is laid into (12-18).  Unload: the pins come back in from the rib end,
                                       # which is 2.1 turns past the film end (RIB_N), so they are two turns outside the film
A_LO = math.atan2(REEL[1] - PIV[1], REEL[0] - PIV[0]) - math.atan2(PIN[1], PIN[0])     # arm angle at which the pins point at the reel axis
def rib_out(a):
    """outer face of the spiral rib at spiral angle a >= 0 (with the lead-in of spiral_pts)"""
    return R0 - PITCH / 2 + PB * a - RIB_W / 2 + 0.08 + (RIB_W - 0.08) * min(1.0, a / (math.pi / 3))
def pin_r(b):
    """radius of the pin centre at spiral angle b: 0.2 above the rib it rides on = the middle of the groove (R0 + PB * b after the
    lead-in); before the rib starts it rests on the hub"""
    return rib_out(b) + PIN[2] + 0.1 if b >= 0 else HUB_R + PIN[2] + 0.25
def fold(b):
    """spiral angle of the pins when the reel has turned them past the rib end: they ride on the outside of the last rib turn and
    drop one pitch once per turn"""
    e = A_END - 0.03
    return b if b <= e else e - 2 * math.pi + (b - e) % (2 * math.pi)
def guide_pose(r, turns=TURNS_LOAD):
    """The guide does not rest on the film.  Its two pins run in the spiral groove, so the reel itself moves the tip out by one
    pitch per turn (a light spring holds the arm inward; not drawn).
    Which groove: the free strap between hub and slit is about one hub circumference long, so the pins pass the start of the rib
    once BEFORE the film arrives and climb onto it there.  They therefore run one full turn ahead of the film: in the groove
    just outside the one the film is being laid into (turns = 1).  After processing they are one turn further out (turns = 2).
    r = radius at which the film lies down (or lifts off).
    Returns (arm angle deg, reel angle for sculta rot deg, height of the film line at the tip above the film on the reel)"""
    def g(al):
        F, Q = _tip(al); d = math.atan2(Q[1], Q[0]) - math.atan2(F[1], F[0]); d = (d + math.pi) % (2 * math.pi) - math.pi
        return math.hypot(*Q) - pin_r((r - R0) / PB + d + LAND / r + 2 * math.pi * turns)
    al = _bisect(g, A_LO, A_LO + 0.8); F, Q = _tip(al)
    psi = math.atan2(F[1], F[0]) - LAND / r - (r - R0) / PB                        # reel rotation that puts the groove of radius r under the landing point
    return math.degrees(al), -math.degrees(psi), math.hypot(*F) - r
def guide_out(psi_deg=0.0):
    """while the reel spins on (processing): arm angle (deg) for the reel angle psi_deg (sculta sign), pins outside the last rib turn.
    When the reel turns back, the pins run into the groove again by themselves and follow it inward"""
    def g(al):
        F, Q = _tip(al); th = (math.atan2(Q[1], Q[0]) + math.radians(psi_deg)) % (2 * math.pi)
        return math.hypot(*Q) - pin_r(fold(th + 2 * math.pi * math.ceil((A_END - th) / (2 * math.pi))))
    return math.degrees(_bisect(g, A_LO + 0.3, A_LO + 0.8))

CAN_POST = " | rot(180, 0, 0) | rot(0, 0, -90)"          # cassette local (axis x, mouth down, film to -y) -> axis y, mouth up, film to +x
def canister():
    sh, sp = M2.canister_items()
    return [(e + CAN_POST, m) for e, m in sh], [(e + CAN_POST, m) for e, m in sp]

def clip():
    """metal clip at the end of the strap, own frame: film head at the origin, film runs to -x"""
    return [(bx(-7, 4, -6, 6, 0.3, 1.3), "clip"), (bx(-7, 4, -6, 6, -1.3, -0.3), "clip"), (bx(3, 5, -6, 6, -1.3, 1.3), "clip")]

def beaker():
    return [(cut(cylz(24, 70, (0, 0, 35)), cylz(22.5, 69, (0, 0, 36.5))), "glass")]

# ------------------------------------------------------------------ export
def export():
    G = {"tank": K.export_group("tank", tank()), "module": K.export_group("module", module()), "blade": K.export_group("blade", blade()),
         "lid": K.export_group("lid", lid()), "hub": K.export_group("hub", hub()), "flangeF": K.export_group("flangeF", flange(-1)),
         "flangeB": K.export_group("flangeB", flange(1)), "knob": K.export_group("knob", knob()),
         "guide": K.export_group("guide", guide()), "clip": K.export_group("clip", clip()), "beaker": K.export_group("beaker", beaker())}
    sh, sp = canister(); G["canister"] = K.export_group("canister", sh); G["spool"] = K.export_group("spool", sp)
    meta = dict(W=W, TX0=TX0, TX1=TX1, MX0=MX0, YH=YH, RIM=RIM, REEL=REEL, FL_R=FL_R, FL_T=FL_T, GAP=GAP, HUB_R=HUB_R, R0=R0, PITCH=PITCH, FILM_L=FILM_L,
                R_OUT=R_OUT, RIB=RIB, RIB_W=RIB_W, SLOT_Y=SLOT_Y, TRAY_Z=TRAY_Z, ZF=ZF, CAN=CAN, PIN_X=PIN_X, PIN_Z=PIN_Z, BLADE_XC=BLADE_XC,
                BLADE_TRAVEL=BLADE_CUT - BLADE_PARK, HOOK_X=HOOK_X, PIV=PIV, ARM=ARM, COLLAR=COLLAR, RIDE=RIDE, G_TIP=G_TIP, G_ROOT=G_ROOT, G_TAPER=G_TAPER, G_Z=G_Z,
                LID_Z0=LID_Z0, LID_Z1=LID_Z1, KNOB_Y=KNOB_Y, LEVEL_HALF=LEVEL_HALF, LEVEL_FULL=LEVEL_FULL, ML_HALF=round(ML_HALF), ML_FULL=round(ML_FULL),
                MOUTH=-M2.K.X_LIP, FILM_DY=M2.K.FILM_Y, SIZE=[TX1 - MX0 + 2 * W + 0.5, 2 * YH + 2 * W + 0.5, LID_Z1])
    K.write(G, meta)
    print("size", meta["SIZE"], "mL half/full", meta["ML_HALF"], meta["ML_FULL"], "outer film radius", round(R_OUT, 2),
          "guide angle start/full", round(guide_angle(R0), 1), round(guide_angle(R_OUT), 1))

# ------------------------------------------------------------------ checks
def pose(r_out=R0, blade_up=0.0, lid_up=0.0, can_up=0.0, reel_deg=None, guide_up=0.0, knob_out=0.0, reel_up=0.0, turns=TURNS_LOAD, out=None):
    ga, rd, _ = guide_pose(r_out, turns)
    if out is not None: ga, reel_deg = guide_out(out), out                 # reel spinning on with the film wound: pins outside the last rib turn
    if reel_deg is None: reel_deg = rd                                     # pins in the groove: the reel angle follows from the radius
    RP = f" | rot(0, {reel_deg:.2f}, 0) | move{P(REEL[0], 0, REEL[1] + reel_up)}"
    S = [K.solid("tank", tank()), K.solid("module", module()), K.solid("blade", blade(), f" | move{P(0, 0, blade_up)}"),
         K.solid("lid", lid(), f" | move{P(0, 0, lid_up)}"), K.solid("hub", hub(), RP), K.solid("flanges", flange(-1) + flange(1), RP),
         K.solid("knob", knob()[:2], f" | rot(0, {reel_deg:.2f}, 0) | move{P(REEL[0], -knob_out, REEL[1])}"),
         K.solid("guide", guide(), f" | rot(0, {-ga:.3f}, 0) | move{P(PIV[0], 0, PIV[1] + guide_up)}")]
    sh, sp = canister(); S.append(K.solid("can", sh + sp, f" | move{P(CAN[0], 0, CAN[1] + can_up)}"))
    return S

# mounting contacts only: the module hangs on the tank face to face; the flanges sit on the hub
EXPECT = {("tank", "module"), ("hub", "flanges")}
def checks():
    up = dict(lid_up=160, knob_out=45, guide_up=120.0, r_out=R_OUT, out=0.0)
    cases = [("empty", dict()), ("r_15", dict(r_out=15.0)), ("r_17", dict(r_out=17.3)), ("r_20", dict(r_out=20.1)), ("mid", dict(r_out=26.0)), ("r_31", dict(r_out=31.4)),
             *[(f"un_{r}", dict(r_out=float(r), turns=TURNS_UNLOAD)) for r in (36, 33, 27, 21, 15)], *[(f"spin_{a}", dict(r_out=R_OUT, out=float(a))) for a in (0, 70, 140, 210, 280, 350)], ("full", dict(r_out=R_OUT)),
             ("cut", dict(r_out=R_OUT, blade_up=BLADE_CUT - BLADE_PARK)), ("lid_5", dict(lid_up=5)), ("lid_30", dict(lid_up=30)),
             ("can_in_10", dict(lid_up=160, can_up=10)), ("can_in_30", dict(lid_up=160, can_up=30)),
             *[(f"guide_up_{h}", dict(lid_up=160, guide_up=float(h), r_out=R_OUT, out=0.0)) for h in (1, 2, 5, 30, 70)],     # the guide only lifts out when its pins are outside the rib
             ("knob_out", dict(lid_up=160, guide_up=120.0, knob_out=45, r_out=R_OUT, out=0.0)),
             ("reel_up_10", dict(reel_up=10, **up)), ("reel_up_40", dict(reel_up=40, **up)), ("reel_up_90", dict(reel_up=90, **up))]
    bad, tight, nq = [], {}, 0
    for tag, kw in cases:
        rows = K.clearances(pose(**kw), "chk_" + tag); nq += len(rows)
        for a, b, st, md in rows:
            if st != "CLEAR" and (a, b) not in EXPECT and (b, a) not in EXPECT: bad.append((tag, a, b, st))
            elif st == "CLEAR" and md is not None and md < tight.get((a, b), (9e9,))[0]: tight[(a, b)] = (md, tag)
        print(tag, len(rows), "queries", flush=True)
    json.dump(dict(cases=len(cases), queries=nq, problems=bad, tightest=sorted(([round(v[0], 3), v[1], a, b] for (a, b), v in tight.items()))[:25]),
              open(os.path.join(OUT, "checks.json"), "w"), indent=1)
    print("cases", len(cases), "queries", nq, "problems", len(bad))
    for b in bad: print("  PROBLEM", *b)
    for (a, b), v in sorted(tight.items(), key=lambda kv: kv[1][0])[:22]: print("  tight", v[1], a, b, round(v[0], 3))

if __name__ == "__main__":
    mode = sys.argv[1] if len(sys.argv) > 1 else "all"
    if mode in ("export", "all"): export()
    if mode in ("checks", "all"): checks()
