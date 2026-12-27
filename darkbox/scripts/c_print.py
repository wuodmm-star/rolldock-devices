"""Variant C, print set v2 (12-26, after the three-seat review; v1 is kept as c_print_c1_before_tribunal.py.bak and print/c1).
Every printed part of the dark box + drive box as ONE solid with real fits, exported as an STL in its printing position, plus the
same parts in their assembled place for the page and for the clearance check.
Frame = LS (tank roof z = 9..12, film line y = YS, reel axis along x at (RY, RZ), drive box on +x).
  python scripts/c_print.py           -> print/c2/*.stl, print/c2/parts.json, web/c/print.json
  python scripts/c_print.py check     -> clearance check of the assembled parts (all pairs, moved states included)
What changed against v1 (reasons in review/tribunal_1226/VERDICT.md):
  cassette on the other side of the film line (curl now leans toward the reel, the narrow leader lies on the driven side), seat drawn
  for the ISO 1007 cassette (body 43.4, long hub out by 4.3 on +x); ball cage rebuilt: stiff 10 deg wedge + printed leaf spring that
  pushes the ball to the tight end, funnel on both sides of the entry; flange r 50, ribs 1.5; back flange: ONE notch, lug + arc slot on
  the hub (stop for homing, drive while developing); 6 + 6 magnets 10 x 3 (268 mN.m > servo stall), inner ones behind a printed skin;
  only TWO servos: the holding pin drops by its own weight and the knife bar lifts it at the end of its travel; knife servo screwed by
  its ears, cranks sit on the stock servo horn; one hood over the whole roof (nothing moving crosses the light border); roof hooks,
  screws for cap / slit block / drive lid; port with baffle, barbs and a foot.
12-26 later: spiral pitch 3.4 -> 3.0 (groove 1813 mm instead of 1600; a standard 36-exposure film needs about 1620, see PITCH below).
12-27: put away, the leader retriever stands against the tank's -x side and the two must make ONE BLOCK (the user).  So the hood is 10 higher, and the
drive box is no small box on the wall any more: it is a slab as long and as tall as the tank and as thick as the retriever (tray + inner plate).
Bought parts are dummies here (two Feetech SCS0009, magnets, two 3 mm balls, M3 x 25 screw + washer, a single-edge razor blade)."""
import os, sys, math, json, struct
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import machine_v3 as M3, labbox as LB
from labkit import Kit, P, bx, box, cylx, cyly, cylz, roty

ROOT = os.path.dirname(HERE)
OUT = os.path.join(ROOT, "print", "c2"); os.makedirs(OUT, exist_ok=True)
WEB = os.path.join(ROOT, "web", "c")
K = Kit(OUT, M3.C)
sin, cos, rad = math.sin, math.cos, math.radians
YS = M3.YS; RY, RZ = M3.REEL_LS
PITCH = 3.0                                    # spiral pitch.  Up to 12-26 the library's 3.4 = 1600 mm of groove.  ISO 1007: a 36-exposure film is AT LEAST 1602 (1995) ..
#                                                1605.5 (1979) mm from the tongue end to the cassette lip, and the cut end comes to rest about 20 mm inside the mouth -> it did not fit
FILM_CAP = math.pi * (LB.R_OUT ** 2 - LB.R0 ** 2) / PITCH       # groove length from the mouth to its inner end: 1813 mm.  The mouth radius R_OUT stays 43.9
B_M = (LB.R_OUT - LB.R0) / (PITCH / (2 * math.pi))
RP = f" | rot(0, {-math.degrees(math.pi / 2 - B_M):.2f}, 0) | move{P(LB.REEL[0], 0, LB.REEL[1])}{M3.LBPOST}"      # reel-local (axis y, front = -y) -> its place in the tank
GAP, FL_T = LB.GAP, LB.FL_T
FL_R, RIB = 50.0, 1.5                          # flange radius (v1 49: room for the leaf spring), rib height (v1 1.0: the film edge sat only 0.74 deep)
CY, CZ = YS - 11.4, 42.5                       # cassette axis: on the reel side of the film line (v1: YS + 10.8).  11.4 = where the film really leaves a cassette
#                                                (outer lip face 12.45..12.65 from the axis, 0.25 steel + about 0.9 velvet inside it); ISO 1007 only says "not less than 10.2"
CAS = dict(x0=-21.5, x1=21.9, hub=4.3)         # ISO 1007 cassette: body 42.4..44.4 long, long hub 3.1..5.6 out; film centre 26.2 from the hub end
FIT = 0.2                                      # clearance of a sliding / drop-in fit on a home printer
PORT_Y = -34.0                                 # 12-27: the liquid port is on the drive-box side now and plugs straight into the box (the old printed nipple on -x could not even take a hose: its print foot ran along its whole length)
PORT_Z = -98.5
XD = 33.1                                      # drive box face (0.1 off the tank wall)
# 12-27, the user: the two small machines put together must make ONE BLOCK (the retriever lying across the hood looked wrong).  Put away, the
# leader retriever stands on its front end against the tank's -x side: it is 172.5 long and 119 wide, so the hood was made 10 higher (the dark
# box is 172.5 tall now) and the tank wall got two small pads with holding magnets (the user's kind of lock, as on the drive box).
HOOD_TOP = 68.5                                # top of the hood (58.5 before)
DOCK_X = -36.5                                 # plane the retriever's top face then lies in: 3.5 off the tank wall.  The hood's skirt (2.2 proud) passes it with 1.3 to spare,
                                               # so the hood still lifts off; the retriever's push button (flat metal head, 2 to 2.5 proud of its lid) stands in the same gap, 1 clear
SIDE_MAG = [(-18.25, -18.5), (-122.75, -18.5)] # (y, z) of the two magnets 8 x 2 on the -x wall; their partners sit in the retriever's lid
MAG = dict(n=6, r=14.0, d=10.0, t=3.0)         # coupling: 6 + 6 magnets 10 x 3, alternating poles, gap 3.3 -> 268 mN.m, 28 N (scratch mag3.py)
ROT_R = 20.5
# 12-27 later, the user: "舵机盒凸在另一侧不能接受".  The drive box is now a slab over the whole +x side: 119 long, 172.2 tall, 45 thick like the retriever
# on the other side.  Tray (outer shell, printed on its plain outer face, open toward the tank) + inner plate.  Like the retriever it stands 3.5 off the
# tank wall (the hood's skirt passes both), on four pads of the wall: two with lock magnets, two with studs.  It hangs on the studs, 0.3 off the table.
BOX_X, BOX_OUT, BOX_Z0, BW, PL_T = 36.5, 96.5, -103.7, 2.0, 3.6     # plane of the plate's face; outer face (12-28: 60 thick, was 45: room for a pump whose real size is not known); bottom; wall of the tray; plate
DOCK = list(SIDE_MAG)                                       # two lock magnets 8 x 2 (they only pull): the same places as on the other side
STUD = [(SIDE_MAG[0][0], -88.0), (SIDE_MAG[1][0], -88.0)]    # two diamond studs on pads of the tank wall, in sockets of the plate (they locate and take the servo's twist)
ROT_POCKET = 38.5                                           # floor of the plate's pocket behind the outer magnet disc (the disc's back face is at 37.7)
RIM = 36.0                                                  # the two slabs stand at +-36.5.  Low ribs at the tank's four corners, a brim along the hood's top and ribs at the hood's ends
#                                                             reach out to +-RIM: they close the two 3.5 mm slits (0.5 left) and the slabs cannot be squeezed against the hood
BPOST = [(y, z) for y in (-130 + BW + 4.0, -11 - BW - 4.0) for z in (BOX_Z0 + BW + 4.0, 40.0)]      # the four corner posts of the tray = the plate's screws
def diamond(h, l, x0, y, z): return f"box({l}, {h}, {h}, at=(0, 0, 0)) | rot(45, 0, 0) | move{P(x0 + l / 2, y, z)}"
KS = dict(y=-88.8, z=18.1, top=-1.6)           # knife servo: output axis along x, body top face at x = top, shaft toward -x
RS = dict(top=40.6)                            # reel servo in the drive box: output axis = reel axis, shaft toward -x
KN_R, KN_A = 9.0, 56.44                        # knife crank radius, half angle -> travel 15
KN_STROKE = 2 * KN_R * sin(rad(KN_A)); KN_CUT = 11.0         # 0..11 = cut, 11.5..15 = the bar lifts the holding pin
PIN_XY = (-19.0, -74.0); PIN_TOP = 23.0; PIN_SLOPE = 60.0                  # holding pin (M3 x 25 + washer 9): top of its guide = rest of the washer
CAR_TOP = 28.6                                                              # top face of the knife carrier (it lies on the bed when printed)
PIN_LIFT = min(3.5 * math.tan(rad(PIN_SLOPE)), CAR_TOP - PIN_TOP + 0.4) - 0.4    # lift at full knife travel (the last 3.5 mm of 15); the slope ends level with the carrier's top
A_M = math.degrees(B_M)                        # reel-local angle of the mouth
A_PIN = A_M + 90.0                             # reel-local angle that points straight up when the mouth is at the film line
A_LUG = A_M + 180.0; RHO = 34.5; LUG_W = 11.0  # hub lug in the back flange's arc slot: the hub can run RHO ahead of the back flange; half angle of the lug
SKEW, BL_DX = 5.6, 1.85                        # blade skew; shift so that the skewed edge covers the film on both sides (v1: 0.4 mm uncut)

def U(*es): return "union([" + ", ".join(es) + "])"
def C(e, *cs): return e + "".join(f" | cut({c})" for c in cs)
def poly(pts): return "[" + ", ".join(f"({a:.3f}, {b:.3f})" for a, b in pts) + "]"
def prism_xz(pts, y0, y1): return f"extrude2d({poly([(x, -z) for x, z in pts])}, {y0:.3f}, {y1:.3f}) | rot(-90, 0, 0)"
def prism_yz(pts, x0, x1): return f"extrude2d({poly(pts)}, {x0:.3f}, {x1:.3f}) | rot(0, 90, 0) | rot(90, 0, 0)"
def arc(r, d0, d1, step=2.0):
    n = max(2, int(abs(d1 - d0) / step) + 1)
    return [(r * cos(rad(d0 + (d1 - d0) * i / (n - 1))), r * sin(rad(d0 + (d1 - d0) * i / (n - 1)))) for i in range(n)]
def rect(a0, a1, b0, b1): return [(a0, b0), (a1, b0), (a1, b1), (a0, b1)]
def pol(r, d): return (r * cos(rad(d)), r * sin(rad(d)))
def sector(r0, r1, d0, d1): return arc(r1, d0, d1) + arc(r0, d1, d0)

# ---------------------------------------------------------------------------------------------------------------- tank
HOOK = [(-129.7, -30.0), (-133.6, -26.1), (-133.6, 6.3), (-136.4, 9.1), (-136.4, 11.7), (-129.6, 11.7), (-129.3, 11.4), (-129.3, 11.3),
        (-130.8, 9.8), (-130.8, -20.0), (-129.7, -21.1)]                                                 # (y, z): spring arm on the end wall (root grows out at 45 deg: no support), 45 deg nose over the roof edge, thumb tab
# Magnets 8 x 2 that hold the roof on the tank (12-28).  They sit in the four corners: there they are outside the path of the reel when it is lifted out
# (its side plates reach |x| 20.25, the film |x| 17.5).  A first try, one bracket 10 x 3 in the middle of each end, stood 3.4 mm in the way of a full film at the -y end.
MAGT = [(sx * 26.4, y) for y in (-122.4, -18.6) for sx in (-1, 1)]      # in the tank: on four small corner brackets under the roof
MAGO = [(sx * 24.9, y) for y in (-121.9, -19.1) for sx in (-1, 1)]      # in the roof: 1.6 further in (its groove for the tank rim ends at 29.8); about 0.3 kgf a pair
def mirror_y(pts): return [(-141.0 - y, z) for y, z in reversed(pts)]                                    # the other end of the tank (y -130 <-> -11)

def tub():
    body = U(bx(-33, 33, -130, -11, -104, 9), bx(-31.5, 31.5, -128.5, -12.5, 8.5, 10.9))                  # + tongue on the inner half of the rim
    s = U(C(body, bx(-30, 30, -127, -14, -101, 11.5)),
          bx(-30.2, -22.2, RY - 9, RY + 9, -101.2, RZ + 4),                                               # back saddle column
          bx(20.6, 23.6, RY - 9.5, RY + 9.5, -101.2, RZ + 4), bx(20.6, 30.2, RY - 1.5, RY + 1.5, -101.2, RZ - 22.5),   # front pillar (3 thick) + its foot rib
          bx(25.5, 27.0, PORT_Y - 12, PORT_Y + 12, -101.2, -92.5), bx(25.5, 30.2, PORT_Y - 12, PORT_Y + 12, -94.0, -92.5),         # light baffle in front of the port: a low tunnel 24 long, open at both ends
          prism_xz([(32.9, PORT_Z + 7.0), (BOX_X, PORT_Z + 7.0), (BOX_X, -104.0), (32.9, -104.0)], PORT_Y - 7.0, PORT_Y + 7.0),      # pad of the port: stands on the bed
          prism_xz([(-30.1, -101.1), (30.0, -101.1), (-30.1, -99.8)], -127.1, -13.9),                      # the floor falls toward the port: 1.2 across the tank ..
          prism_yz([(-127.1, -101.1), (PORT_Y, -101.1), (-127.1, -99.9)], -30.1, 30.1), prism_yz([(PORT_Y, -101.1), (-13.9, -101.1), (-13.9, -100.6)], -30.1, 30.1),      # .. and along it from both ends (the reel's side plates end at -98)
          cylx(2.2, 0.35, (29.825, RY, RZ)), cylx(1.2, 0.6, (29.7, RY, RZ)),                              # thrust button: the inner magnet disc runs on it
          *[prism_yz([(yw, 5.2 - 9.6), (yw, 8.8), (yw + sg * 9.6, 8.8), (yw + sg * 9.6, 5.2)], min(sx * 21.5, sx * 30.1), max(sx * 21.5, sx * 30.1)) for yw, sg in ((-127.1, 1), (-13.9, -1)) for sx in (-1, 1)],      # the four corner brackets (45 deg underneath: print without support, and a side plate that wanders is pushed clear instead of caught)
          *[prism_xz([(-32.9, z + 6.0), (DOCK_X, z + 6.0), (DOCK_X, z - 6.0), (-32.9, z - 6.0 + DOCK_X + 32.9)], y - 6.0, y + 6.0) for y, z in SIDE_MAG],     # pads for the retriever's holding magnets: 45 deg underneath, print without support
          *[prism_xz([(32.9, z + 6.0), (BOX_X, z + 6.0), (BOX_X, z - 6.0), (32.9, z - 6.0 - BOX_X + 32.9)], y - 6.0, y + 6.0) for y, z in DOCK + STUD],     # the same pads for the drive box: two with magnets, two with studs
          *[diamond(3.5, 1.7, BOX_X - 0.1, y, z) for y, z in STUD],
          *[bx(min(sx * 32.9, sx * RIM), max(sx * 32.9, sx * RIM), y0, y0 + 2.0, -104, 5.5) for sx in (-1, 1) for y0 in (-130.0, -13.0)])     # corner ribs: they close the slits between the tank and the two slabs, up to 0.5 under the hood's skirt
    cuts = [cylx(5.3, 8.3, (-26.15, RY, RZ)), bx(-30.3, -22.0, RY - 5.3, RY + 5.3, RZ, RZ + 6),           # open-top bearing of the back stub
            cylx(5.3, 3.4, (22.1, RY, RZ)), bx(20.2, 24.0, RY - 5.3, RY + 5.3, RZ, RZ + 6),               # open-top bearing of the front journal
            cylx(ROT_R + 1.0, 1.5, (32.35, RY, RZ)),                                                      # thin wall (1.6 left) between the two magnet discs
            cylx(2.5, 8.0, (33.0, PORT_Y, PORT_Z)),                                                       # port bore: its bottom is the tank floor
            cylx(4.8, 5.1, (BOX_X - 2.5, PORT_Y, PORT_Z))]                                                # socket for a 5 mm piece of 6 x 9 silicone hose: the box's spigot plugs into it
    cuts += [cylz(4.1, 2.4, (x, y, 7.65)) for x, y in MAGT]                                              # their pockets, open at the top; the magnet is sealed in with epoxy
    cuts += [cylx(4.1, 2.2, (DOCK_X + 1.0, y, z)) for y, z in SIDE_MAG]                                 # their pockets, open outward: the tank wall itself stays 3 thick
    cuts += [cylx(4.1, 2.2, (BOX_X - 1.0, y, z)) for y, z in DOCK]                                      # lock magnets 8 x 2 in their pads, open outward as on the other side
    return U(C(s, *cuts), cylx(4.0, 0.58, (31.79, RY, RZ)))                                                 # boss outside, opposite the thrust button: a steel washer is glued on it and the outer disc runs on that
def wall_washer(): return C(cylx(3.5, 0.5, (32.35, RY, RZ)), cylx(1.6, 1, (32.35, RY, RZ)))                # bought: M3 stainless flat washer 7 x 0.5

def top():
    I = [bx(-33, 33, -130, -11, 9, 12)]
    for s in (-1, 1):
        x0, x1 = sorted((s * 21.0, s * 30.8)); a0, a1 = sorted((s * 20.9, s * 23.0))
        I.append(C(bx(x0, x1, -64, -25, 11.8, 28.8), bx(a0, a1, -64.1, -24.9, 26.4, 29)))                  # side wall with the ledge the knife carrier rides on
        I.append(cylz(1.9, 2.0, (s * 26.5, -30.0, 29.7)))                                                 # peg for the cradle cap
        r0, r1 = sorted((s * 13.0, s * 19.5))
        I.append(prism_yz([(-30.8, 11.8), (-38.0, 25.0), (-39.5, 25.0), (-39.5, 11.8)], r0, r1))           # ramp under each film edge: brings a curled leader back to the slit
        I.append(prism_xz([(s * 30.6, 14.0), (s * 31.2, 14.6), (s * 30.6, 15.2)], -75, -65))               # snap ridge for the hood
    I += [prism_yz([(-31.5, 11.8), (-38.7, 25.0), (-39.5, 25.0), (-39.5, 11.8)], -13.1, 13.1),            # the same ramp between the edges, set back 0.7: a taut film never touches it
          bx(-21.2, 21.2, -29.4, -26.5, 11.8, 26.55),                                                     # anvil wall on the base side: the film is cut on its top edge
          bx(-30.7, -29.2, -127.7, -13.3, 11.8, 16), bx(-30.7, 30.7, -127.7, -126.2, 11.8, 16), bx(-30.7, 30.7, -14.8, -13.3, 11.8, 16),   # fence ring inside the hood wall
          bx(29.2, 30.7, -127.7, -121, 11.8, 16), bx(29.2, 30.7, -100, -13.3, 11.8, 16), bx(27.4, 30.7, -121, -119.5, 11.8, 16), bx(27.4, 30.7, -101.5, -100, 11.8, 16),
          bx(27.4, 28.9, -121, -106, 11.8, 16), bx(27.4, 28.9, -101, -100, 11.8, 16),                      # set-back piece with a gap: the cable makes two turns here
          cylz(4.0, 7.2, (PIN_XY[0], PIN_XY[1], 15.4)), cylz(2.6, PIN_TOP - 18.8, (PIN_XY[0], PIN_XY[1], (PIN_TOP + 18.8) / 2))]     # guide boss of the holding pin (top = its rest)
    kx = KS["top"] + 8.45 + FIT                                                                            # knife servo: screw blocks behind the two ears
    for y0, y1 in ((KS["y"] - 21.95, KS["y"] - 17.6), (KS["y"] + 6.2, KS["y"] + 10.65)): I.append(bx(kx, kx + 4.0, y0, y1, 11.8, 24.2))
    groove = C(bx(-31.7, 31.7, -128.7, -12.3, 8.9, 11.1), bx(-29.8, 29.8, -126.8, -14.2, 8, 12))
    cuts = [groove, bx(-13, 13, -31.5, -28.5, 8, 12.5), bx(-19, 19, -30.8, -29.2, 8, 12.5),               # slit: 3.0 wide over the picture, 1.6 at the two edges
            bx(-21.65, 21.65, -37.15, -26.05, 8.9, 9.6),                                                  # pocket that locates the slit block
            cylz(1.7, 22, (PIN_XY[0], PIN_XY[1], 16))]
    cuts += [cylz(0.85, 7, (s * 8.0, -34.3, 12.4)) for s in (-1, 1)]                                      # pilot holes for the slit block's screws (they end inside the ramp)
    cuts += [cylz(1.0, 8.5, (s * 26.5, -60.0, 25.0)) for s in (-1, 1)]                                    # pilot holes for the cap screws
    cuts += [cylx(0.85, 5, (kx + 2.0, KS["y"] - 5.7 + d, KS["z"])) for d in (-14.25, 14.25)]             # pilot holes for the servo ear screws (28.5 apart by the maker's drawing)
    cuts += [cylz(4.1, 2.25, (x, y, 10.025)) for x, y in MAGO]                                            # pockets from below for the roof's four magnets (sealed with epoxy); 0.85 of roof stays above them
    return C(U(*I), *cuts)
HOOK_REB = [(-130.1, 10.4), (-129.1, 11.4), (-129.1, 12.1), (-130.1, 12.1)]                               # (y, z) notch in the roof end the hook nose sits in
HOOK_LEAD = [(-130.1, 8.9), (-128.9, 8.9), (-130.1, 10.1)]                                                # lead-in: pushes the hook aside when the roof comes down

def cap():
    I = [bx(-30.8, 30.8, -64, -26.2, 28.8, 30.3)]
    for xs in (-15.0, 15.0): I.append(bx(xs - 3, xs + 3, CY - 11.5, CY + 9.0, 30.2, 36.0))                 # two saddles under the cassette body
    I += [bx(CAS["x0"] - 3.9, CAS["x0"] - 0.9, CY - 11.5, CY + 9.0, 30.2, CZ + 2),                        # end stop at the flat end
          bx(CAS["x1"] + CAS["hub"] + 0.6, CAS["x1"] + CAS["hub"] + 3.6, CY - 11.5, CY + 9.0, 30.2, CZ + 2)]                 # end stop in front of the long hub
    cuts = [bx(-19, 19, -31.7, -29.7, 28, 31), bx(-23.5, 24.5, CY + 9.6, CY + 13.2, 29.3, 31),            # film slot (its far wall stops 0.3 before the anvil face: a leader can never land on top of the anvil; takes a film plane 10.2..11.7 from the axis) + pocket for the cassette lip (ISO: lip 10.6..12.65 from the axis, tip 12.75 below it)
            cylx(12.9, CAS["x1"] + CAS["hub"] + 0.5 - (CAS["x0"] - 0.8), ((CAS["x1"] + CAS["hub"] + 0.5 + CAS["x0"] - 0.8) / 2, CY, CZ))]
    cuts += [cylz(1.9 + FIT, 2.6, (s * 26.5, -30.0, 29.5)) for s in (-1, 1)] + [cylz(1.5, 4, (s * 26.5, -60.0, 29.5)) for s in (-1, 1)]
    return C(U(*I), *cuts)

def slit_block():
    I = [bx(-21.5, 21.5, -37, -26.2, -13.5, 9.6)]
    for s in (-1, 1):
        x0, x1 = sorted((s * 13.5, s * 17.8)); e0, e1 = sorted((s * 17.8, s * 19.2))
        I += [bx(x0, x1, -31.8, -30.8, -20.5, -13.3), bx(x0, x1, -29.2, -28.2, -20.5, -13.3),             # rails on both faces of each film edge
              bx(e0, e1, -31.8, -28.2, -20.0, -13.3)]                                                     # end wall: keeps the film between the two flanges
    edge = [(-19, 10), (19, 10), (19, 9.0), (17.8, 0), (17.8, -30), (-17.8, -30), (-17.8, 0), (-19, 9.0)]
    cuts = [bx(-13, 13, -31.5, -28.5, -30, 10), prism_xz(edge, -30.8, -29.2)]
    for s in (-1, 1): cuts += [cylz(2.0, 18.7, (s * 8.0, -34.3, -4.35)), cylz(1.15, 6, (s * 8.0, -34.3, 7.5))]     # M2 x 10 from below, head sunk 18 mm deep
    return C(U(*I), *cuts)

GRIP = (-122.0, -58.0, 48.5)                   # sunk grip in the hood's top: from y, to y, floor z
def hood():
    """one cover over the whole roof.  Its skirt goes 6 mm down round the roof AND the tank rim: light has to turn three corners.  The bulge on the drive side
    is the way out for the servo cable (down, behind the skirt).  (The two bumps at the ends went with the tank hooks on 12-28: the roof is held by magnets.)"""
    fx = lambda sg: [(sg * 32.9, 13.4), (sg * 35.2, 13.4), (sg * 35.2, 13.5), (sg * 33.0, 15.7), (sg * 32.9, 15.7)]
    fy = lambda y0, sg, d: [(y0 - sg * 0.1, 13.4), (y0 + sg * d, 13.4), (y0 + sg * d, 13.5), (y0, 13.5 + d), (y0 - sg * 0.1, 13.5 + d)]      # 45 deg flare: prints upside down without support
    I = [bx(-33, 33, -130, -11, 12, HOOD_TOP), bx(-35.2, 35.2, -132.2, -8.8, 6, 13.5), prism_xz(fx(1), -132.2, -8.8), prism_xz(fx(-1), -132.2, -8.8),
         prism_yz(fy(-130.0, -1, 2.2), -35.2, 35.2), prism_yz(fy(-11.0, 1, 2.2), -35.2, 35.2),
         bx(33, 37.4, -120.5, -111.5, 6, 13.5), prism_xz([(32.9, 13.4), (37.4, 13.4), (37.4, 13.5), (33.0, 17.9), (32.9, 17.9)], -120.5, -111.5),
         bx(-RIM, RIM, -130, -11, HOOD_TOP - 2.0, HOOD_TOP)]                                              # brim along the top (lies on the bed when printed): closes the slits to the two slabs from above
    I += [bx(min(sx * 32.9, sx * RIM), max(sx * 32.9, sx * RIM), y0, y0 + 2.0, 13.5, HOOD_TOP - 1.9) for sx in (-1, 1) for y0 in (-130.0, -13.0)]     # .. and four ribs close them at the ends, from the skirt upward
    cuts = [bx(-31, 31, -128, -13, 11, HOOD_TOP - 2.0), bx(-33.2, 33.2, -130.2, -10.8, 5, 12.0),                    # room for the roof; the shoulder between the two sits on the roof's edge
            bx(30.5, 33.3, -119, -114, 11.9, 14.5), bx(33.0, 35.4, -119.5, -112.5, 5, 14.5),              # cable: through the wall, then down behind the skirt
            bx(30.95, 31.4, -76, -64, 14.1, 15.1), bx(-31.4, -30.95, -76, -64, 14.1, 15.1)]
    # 12-27, the user: "现在小暗盒的盖子取下有点麻烦" (between the two slabs there is nothing to take hold of).  A sunk grip in the top: two finger pockets
    # with a web between them; the web's top is 3 wider on each side, fingertips hook under it.  It sits over the half without the cassette (nothing there is
    # higher than z 31).  Printed upside down like the rest: the wide top lies on the bed, the pocket floors bridge 25 mm.
    y0, y1, zf = GRIP
    shell = bx(-31.1, 31.1, y0 - 2.0, y1 + 2.0, zf - 2.0, HOOD_TOP - 1.9)
    web = U(bx(-4.0, 4.0, y0 - 0.1, y1 + 0.1, zf - 0.1, HOOD_TOP - 1.9), bx(-7.0, 7.0, y0 - 0.1, y1 + 0.1, HOOD_TOP - 2.0, HOOD_TOP))
    return U(C(U(C(U(*I), *cuts), shell), bx(-29.0, 29.0, y0, y1, zf, HOOD_TOP + 1)), web)

def carrier(dy=0.0):
    yp = KS["y"] - KN_R * sin(rad(KN_A)); x0, x1 = KS["top"] - 12.4, KS["top"] - 8.0                      # crank pin at rest; yoke and bar
    I = [bx(-22.8, 22.8, -62, -40, 27.0, 28.6), bx(x0, x1, -64.6, -61.8, 26.5, 28.6),                     # plate that carries the blade; neck under the cap edge
         bx(x0, x1, yp + 2.65, -64.4, 20.0, 28.6),                                                        # bar to the crank: 8.6 tall outside the cap so that it does not bend
         bx(x0, x1, yp - 5.15, yp - 2.65, 18.2, 28.6), bx(x0, x1, yp + 2.65, yp + 5.15, 18.2, 28.6), bx(x0, x1, yp - 5.15, yp + 5.15, 18.2, 20.0)]      # yoke: the crank pin runs up and down in it
    for s in (-1, 1):
        a0, a1 = sorted((s * 21.2, s * 22.8)); I.append(bx(a0, a1, -62, -40, 26.5, 27.1))
    yt = PIN_XY[1] - math.sqrt(4.5 ** 2 - 3.0 ** 2) - 11.5; zt = PIN_TOP - 0.4; t60 = math.tan(rad(PIN_SLOPE))     # the two tines reach the washer rim after 11.5 mm of travel, 0.4 under it
    wedge = C(prism_yz([(yt, zt), (yt - (CAR_TOP - zt) / t60, CAR_TOP), (yt - 7.5, CAR_TOP), (yt - 7.5, zt - 2.0), (yt, zt - 2.0)], -24.0, x0 + 0.3),
              bx(PIN_XY[0] - 3.0, PIN_XY[0] + 3.0, yt - 5.2, yt + 1.0, 15, 40),                           # forked round the pin and its guide: the washer never reaches the end of the fork
              bx(x0 - 0.6, x1 + 0.1, yp - 2.65, yp + 2.65, 20.0, 40))                                     # the crank pin's slot stays open
    spine = f"box(39.6, 3.6, 1.2, at=(0, 0, 27.0)) | rot(0, 0, {SKEW:.2f}) | move({BL_DX}, -54.3, 0)"       # the blade's metal back sits in this slanted groove: that sets the skew
    return C(U(*I, wedge), spine) + (f" | move{P(0, dy, 0)}" if dy else "")
def blade(dy=0.0):
    """bought: stainless single-edge razor blade 38 x 19 x 0.23 mm with a folded metal back (about 3 x 1 mm)"""
    e = U("box(38.1, 19.0, 0.23, at=(0, 9.5, 26.885))", "box(38.1, 3.0, 1.0, at=(0, 1.5, 26.9))") + f" | rot(0, 0, {SKEW:.2f}) | move({BL_DX}, -55.8, 0)"
    return e + (f" | move{P(0, dy, 0)}" if dy else "")
HORN = dict(arm_w=4.6, arm_t=1.5, hub_r=3.7)   # stock SCS0009 horn as assumed (AmazingHand CAD: arm 4.2 wide, plate 1.3..1.5): slot the printed part sits on
CROSS, ARM1 = 25.0, 17.5                       # stock horns measured on the maker's product photo: cross about 21 across, single arm reaches about 17 from the shaft
def horn_knife(a=-KN_A):
    """stock single-arm horn in the crank's slot; it is longer than the crank (drawn 17.5 from the shaft)"""
    xb = KS["top"] - 2.9
    arm = f"box(1.4, {HORN['arm_w'] - 0.2}, {ARM1 + 3.5}, at=({xb - 0.75}, 0, {(ARM1 - 3.5) / 2})) | rot({-a:.2f}, 0, 0) | move{P(0, KS['y'], KS['z'])}"
    return C(U(arm, cylx(HORN["hub_r"] - 0.1, 2.6, (xb + 1.3, KS["y"], KS["z"]))), cylx(2.15, 9.0, (xb, KS["y"], KS["z"])))      # the socket for the spline, open through
def horn_reel():
    """stock cross horn in the slots of the outer magnet disc (reel-local frame)"""
    return C(U(box(HORN["arm_w"] - 0.2, 1.4, CROSS - 0.4, (0, -36.95, 0)), box(CROSS - 0.4, 1.4, HORN["arm_w"] - 0.2, (0, -36.95, 0)),
               cyly(HORN["hub_r"] - 0.1, 2.6, (0, -39.0, 0))), cyly(2.15, 9.0, (0, -37.0, 0)))
def crank_knife(a=-KN_A):
    ar = rad(a); yp, zp = KS["y"] + KN_R * sin(ar), KS["z"] + KN_R * cos(ar)
    xa, xb = KS["top"] - 7.0, KS["top"] - 2.9; xc = (xa + xb) / 2                                         # the horn's arm plate lies in the last 1.5 mm on the servo side; 1.0 between crank and yoke
    arm = lambda sx, sy, sz, x, z: f"box({sx}, {sy}, {sz}, at=({x}, 0, {z})) | rot({-a:.2f}, 0, 0) | move{P(0, KS['y'], KS['z'])}"
    s = U(cylx(5.5, xb - xa, (xc, KS["y"], KS["z"])), arm(xb - xa, 8.6, KN_R + 2.75, xc, (KN_R + 2.75) / 2), cylx(2.5, 5.0, (xa - 2.4, yp, zp)))     # arm 8.6 wide: 2 mm of wall each side of the horn
    return C(s, arm(HORN["arm_t"] + 0.1, HORN["arm_w"], 40, xb - HORN["arm_t"] / 2 + 0.05, 12), cylx(HORN["hub_r"], HORN["arm_t"] + 0.1, (xb - HORN["arm_t"] / 2 + 0.05, KS["y"], KS["z"])),
             cylx(1.15, 8, (xc, KS["y"], KS["z"])), cylx(2.1, 1.4, (xa + 0.65, KS["y"], KS["z"])))            # M2 x 6 machine screw through the crank and the horn into the shaft, head sunk

def pin_screw(up=0.0):
    x, y = PIN_XY
    return U(cylz(1.5, 25, (x, y, PIN_TOP + 0.8 - 12.5)), cylz(2.75, 3.0, (x, y, PIN_TOP + 2.3))) + (f" | move{P(0, 0, up)}" if up else "")
def pin_washer(up=0.0): return C(cylz(4.5, 0.8, (PIN_XY[0], PIN_XY[1], PIN_TOP + 0.4)), cylz(1.6, 2, (PIN_XY[0], PIN_XY[1], PIN_TOP + 0.4))) + (f" | move{P(0, 0, up)}" if up else "")

# ---------------------------------------------------------------------------------------------------------------- reel (reel-local: axis y, front = -y)
def keyed(r, y0, y1, flat):
    return f"{cyly(r, y1 - y0, (0, (y0 + y1) / 2, 0))} | intersect({box(4 * r, y1 - y0 + 1, 2 * flat, (0, (y0 + y1) / 2, 0))})"
def hub_front():
    h = GAP / 2
    s = U(cyly(LB.HUB_R, h, (0, -h / 2, 0)), keyed(8.0, -(h + FL_T), -h + 0.2, 6.5), cyly(5.0, 3.95, (0, -(h + FL_T) - 1.875, 0)),
          f"{cyly(4.0, 4.4, (0, -26.1, 0))} | intersect({box(10, 6, 7.0, (0, -26.1, -0.5))})")             # D shaft for the inner magnet disc
    return C(s, box(6.3, 8.2, 6.3, (0, -3.9, 0)))
def hub_back():
    h = GAP / 2; e = h + FL_T + 1.4                                                                        # the shoulder goes 1.4 past the flange: three bumps there keep the flange on
    lug = [pol(7.4, -LUG_W), pol(10.3, -LUG_W), pol(10.5, -LUG_W + 1.1), pol(10.5, LUG_W - 1.1), pol(10.3, LUG_W), pol(7.4, LUG_W)]
    s = U(cyly(LB.HUB_R, h, (0, h / 2, 0)), cyly(8.0, e - h + 0.2, (0, (e + h - 0.2) / 2, 0)), cyly(5.0, 29.4 - e + 0.2, (0, (29.4 + e - 0.2) / 2, 0)),
          roty(prism_xz(lug, h - 0.1, h + FL_T - 0.05), -A_LUG),                                           # lug: stop of the back flange (homing) and its drive while developing
          *[roty(f"sphere(0.6, segs=16, at={P(7.85, h + FL_T + 0.73, 0)})", -(A_LUG + 60 + 120 * k)) for k in range(3)])
    return C(s, box(6.3, 8.2, 6.3, (0, 3.9, 0)))
def dowel(): return box(6.0, 15.5, 6.0, (0, 0, 0))                                                         # square key: the back half must turn with the front half now

def rib_pts(t, a_end):
    """outline of the spiral rib (centre line r = R0 - PITCH/2 + PITCH * turns) up to the spiral angle a_end (deg); in (x, -z) like LB.spiral_pts"""
    rc0 = LB.R0 - PITCH / 2; A = [7.5 * k for k in range(int(a_end // 7.5) + 1)]
    if a_end - A[-1] > 0.5: A.append(a_end)
    def pt(a, off):
        r = rc0 + PITCH * a / 360.0 + off; return (r * cos(rad(a)), -r * sin(rad(a)))
    lead = lambda a: -t / 2 + 0.08 + (t - 0.08) * min(1.0, a / 60.0)
    return [pt(a, lead(a)) for a in A] + [pt(a, -t / 2) for a in reversed(A)]

# the ball cage, drawn in the "mouth frame": X = radial, Z = along the film (up = where the film comes from), origin angle = the mouth
PAD_X = 43.9                                   # the film (line X 44.0) lies on this face
WALL = lambda z: 47.017 - 0.1763 * (z - 5.26)  # stiff wedge wall, 10 deg: ball 3.0 on film 0.14 locks at Z 5.0, without film at Z 5.8
BALL_REST = (45.42, 5.22)                      # ball centre with the spring relaxed (drawn position)
def MF(e): return roty(e, -A_M)
def mprism(s, pts, h0, h1):
    """polygon in the mouth frame, from h0 to h1 above the inner face of flange s"""
    yi = s * GAP / 2; ya, yb = sorted((yi - s * h0, yi - s * h1)); return MF(prism_xz(pts, ya, yb))
def cage(s):
    lip = lambda d: [(WALL(4.75) - d, 4.75), (WALL(9.5) - d, 9.5), (WALL(9.5) + 0.3, 9.5), (WALL(4.75) + 0.3, 4.75)]
    return [mprism(s, [(PAD_X, -1.5), (PAD_X, 8.0), (39.86, 16.0)] + arc(42.6, 22.06, -2.02), -0.1, 2.5),      # pad under the film edge + ramp from the inner rib (funnel, inner side)
            mprism(s, [(WALL(4.75), 4.75), (WALL(9.5), 9.5)] + arc(49.6, 15.32, 5.49), -0.1, 4.0),          # wedge wall; its sloped top is the funnel on the outer side
            mprism(s, lip(0.38), 2.75, 4.0), mprism(s, lip(0.75), 3.15, 4.0),                              # two small steps over the ball: it cannot fall out sideways
            mprism(s, [(45.96, 1.6), (45.96, 3.69), (46.38, 4.04), (47.6, 4.04), (47.6, 0.9), (46.3, 0.9)], -0.1, 2.6)]   # finger on the spring: 50 deg face under the ball
def cage_slots(s):
    """cuts through the plate that leave a 1.0 mm leaf spring (r 47.05..48.05, 35 mm long) with a head under the finger"""
    h0, h1 = -(FL_T + 0.3), 0.02
    P5 = [arc(47.05, -38, 0.98) + arc(46.4, 0.98, -38), arc(49.15, -38, 5.55) + arc(48.05, 5.55, -38),
          rect(45.25, 49.15, 4.04, 4.70), rect(45.25, 45.9, 0.1, 4.70), rect(45.25, 46.5, 0.1, 0.8)]
    return [mprism(s, p, h0, h1) for p in P5]
def ball(s): return MF(f"sphere(1.5, segs=24, at={P(BALL_REST[0], s * GAP / 2 - s * 1.5, BALL_REST[1])})")

def flange(s):
    """s = -1 front (keyed to the hub, driven), +1 back (turns on the hub within the arc slot; held by the pin while loading)"""
    yc = s * (GAP / 2 + FL_T / 2); yi = s * GAP / 2
    y0, y1 = sorted((s * (GAP / 2 - RIB), s * (GAP / 2 + 0.3)))
    rib = f"extrude2d({poly(rib_pts(LB.RIB_W, A_M + 357.5))}, {y0:.3f}, {y1:.3f}) | rot(-90, 0, 0)"          # the outer rib stops 2 mm below the mouth: the cage takes over there
    cham = f"revolve({poly([(FL_R - 0.8, yi), (FL_R + 0.4, yi), (FL_R + 0.4, yi + s * 1.2), (FL_R - 0.8, yi)])}, segs=96) | rot(-90, 0, 0)"   # lead-in on the inner rim edge
    cham = f"{cham} | intersect({MF(prism_xz([(0, 0)] + arc(60, 12, 78, 11), -30, 30))})"
    cuts = cage_slots(s) + [cham, cyly(LB.HUB_R + 0.15, GAP, (0, 0, 0))] + [roty(box(15, FL_T + 2, 11, (28.5, yc, 0)), 60 * k) for k in range(6)]
    add = []
    if s < 0: cuts.append(keyed(8.0 + FIT, yc - 2, yc + 2, 6.5 + FIT))
    else:
        L = lambda e: roty(e, -A_LUG); N = lambda e: roty(e, -A_PIN); th = lambda pts: prism_xz(pts, yc - 2, yc + 2)
        cuts += [cyly(8.0 + FIT, 4, (0, yc, 0)),
                 L(th(arc(10.9, -58, LUG_W + 0.5) + arc(7.5, LUG_W + 0.5, -(RHO + LUG_W + 0.5)) + arc(10.3, -(RHO + LUG_W + 0.5), -58))),     # arc slot for the hub lug (stop at one end, RHO of travel) + the slit that frees the leaf's inner side
                 L(th(arc(12.5, -58, -3.5) + arc(10.8, -3.5, -5.0) + arc(11.7, -5.0, -58))),                 # relief outside the leaf + the cut across its free end: a leaf spring 0.8 thick, root at -58 deg, is the slot's outer wall
                 N(box(4.4, FL_T + 2, 3.4, (48.4, yc, 0))), N(th([(48.7, -1.7), (50.6, -4.0), (50.6, 4.0), (48.7, 1.7)]))]     # ONE rim notch for the holding pin, funnel on top
        ext = lambda p, q: (p[0] + (p[0] - q[0]) / 3, p[1] + (p[1] - q[1]) / 3)                           # the slope p-q carried on a third of its length INTO the leaf (r about 11.2): a corner that lies
        B1, B2, B3, B4 = pol(10.9, -9.05), pol(10.0, -12.54), pol(10.0, -15.4), pol(10.9, -23.0)             # exactly on the leaf's face gave edges shared by four faces
        add = [L(prism_xz([ext(B1, B2), B2, B3, ext(B4, B3)], yc - FL_T / 2, yc + FL_T / 2))]
        # ^ bump on the leaf: the lug has to push it out 0.5 mm to leave its rest -> the back flange turns WITH the hub unless the pin holds it
    base = C(U(cyly(FL_R, FL_T, (0, yc, 0)), rib, *cage(s)), *cuts)
    return U(base, *add) if add else base

def dbore(y0, y1): return f"{cyly(4.0 + FIT, y1 - y0, (0, (y0 + y1) / 2, 0))} | intersect({box(10, y1 - y0 + 1, 7.0 + FIT, (0, (y0 + y1) / 2, -0.5))})"
def mag_at(y, r=None, k=0, rr=None): a = rad(60 * k); return (MAG["r"] * cos(a), y, MAG["r"] * sin(a))
def rotor_in():
    cuts = [dbore(-28.4, -24.3)] + [cyly(MAG["d"] / 2 + 0.1, 4.6, mag_at(-26.6, k=k)) for k in range(MAG["n"])]
    return C(cyly(ROT_R, 4.95, (0, -26.875, 0)), *cuts)                                                    # y -29.35 .. -24.4: 0.5 mm skin toward the wall, pockets open at the back
def rotor_out():
    cross = [box(HORN["arm_w"], HORN["arm_t"] + 0.1, CROSS, (0, -36.9, 0)), box(CROSS, HORN["arm_t"] + 0.1, HORN["arm_w"], (0, -36.9, 0)), cyly(HORN["hub_r"], HORN["arm_t"] + 0.1, (0, -36.9, 0))]
    cuts = cross + [cyly(1.15, 8, (0, -35, 0)), cyly(2.1, 1.75, (0, -33.45, 0)), cyly(4.6, 0.55, (0, -32.35, 0))] + [cyly(MAG["d"] / 2 + 0.1, 3.3, mag_at(-33.7, k=k)) for k in range(MAG["n"])]
    return C(cyly(ROT_R, 5.6, (0, -34.9, 0)), *cuts)                                                       # y -37.7 .. -32.1: face 0.5 from the thinned wall; the floor of the middle pocket runs on the steel washer glued to the wall, the screw head is sunk below it

# ---------------------------------------------------------------------------------------------------------------- drive box
SVY0, SVY1 = RY - 5.95, RY + 17.35             # the reel servo's body along the tank (its shaft is at RY)
# 12-27, the user: "舵机盒兼顾药水控制盒子的功能".  The box now also holds the pump, the selector for six hoses, the board, a screen and three buttons.
XI = BOX_OUT - BW                                                # inner face of the outer wall
# the user, 12-27 evening: "显示屏搬到上面", and the three buttons with it -> all on the TOP face; the big outer face is plain again
ZI = HOOD_TOP - BW                                               # inner face of the top wall
SCR = dict(y0=-124.0, y1=-66.0, x0=49.0, x1=84.0, wy=(-115.9, -74.1), wx=(50.7, 82.3))      # 2 inch SPI screen (Waveshare 2inch LCD Module): board 58 x 35, picture 40.8 x 30.6
BTN = [(66.5, y) for y in (-54.0, -38.0, -22.0)]                 # (x, y) of three 12 mm flat push buttons beside the screen (the same kind as on the retriever)
HOSE_X, HOSE_Z = XI - 6.0, [-32.0 + 11.0 * i for i in range(6)]      # six hose connectors in a row on the end face y = -130, in a pocket 20 deep
REC = dict(x0=XI - 12.5, x1=XI, y1=-110.0, z0=HOSE_Z[0] - 6.5, z1=HOSE_Z[-1] + 6.5)      # that pocket: its outer side is the box's own outer wall
PUMP = dict(y0=-118.0, y1=-42.0, z=-81.0, x=67.0)                # 12 V gear pump that runs both ways (as in OpenAutoLab), lying under the reel servo
# Hose selector, 12-27 night (the user: "下一步继续").  Behind each connector a short silicone hose 5 x 7 runs to a common header.  A lever squeezes each hose
# flat against the frame; one camshaft on one more SCS0009 holds all six levers down and has, for each, a dip at its own angle: there that lever is let go and
# the hose opens by its own spring.  Nothing but hose touches the liquid.  My own mechanism, UNTESTED: print the block alone and try it with water first.
BEDX = XI - 2.5                                                   # face the hoses are squeezed against (the frame's back, which lies on the outer wall)
VC = dict(x=BEDX - 23.4, y=-80.0, r=10.5, dip=3.4, rest=0.9)            # camshaft: axis, radius that holds a lever down, depth of its dip, depth of the notch all six share (storage)
VA = [21.5 + 43.0 * i for i in range(6)]; VREST = 272.0          # shaft angle at which hose i is open (in between all are shut: 0, 43, 86 ..); angle of the storage notch
VP = (BEDX - 11.3, -62.5)                                               # pin the six levers turn on
VZ0, VZ1 = HOSE_Z[0] - 4.5, HOSE_Z[-1] + 7.0                     # inner faces of the frame's bottom and top plate
BRD = [(-54.0, 33.0), (-18.0, 33.0), (-18.0, -23.0)]             # posts of the 4 x 6 cm board (its fourth corner would stand on the header: left free)
VB = VZ1 + 5.3; VSZ = VB + 6.85                                  # selector servo (shaft down): top of its output boss; under face of its ears = top of the servo plate
HDR = dict(x0=BEDX - 7.5, x1=XI - 0.1, ya=-62.0, yb=-54.0, yc=-50.0, z0=VZ0 + 0.4, z1=VZ1 - 0.4, zo=-4.5)      # header: part A (six barbs) ya..yb, part B (lid with the outlet barb) yb..yc
def dbox():
    """drive box, the tray: outer shell printed on its plain outer face, open toward the tank.  The reel servo slides into a square tube (the tube takes the
    twist; its front end is the stop for the two ears, 0.7 behind them), four corner posts carry the plate."""
    xi = XI
    I = [C(bx(BOX_X, BOX_OUT, -130, -11, BOX_Z0, HOOD_TOP), bx(BOX_X - 1, xi, -130 + BW, -11 - BW, BOX_Z0 + BW, HOOD_TOP - BW)),
         C(bx(RS["top"] + 9.15, xi + 0.1, SVY0 - FIT - 2.5, SVY1 + FIT + 2.5, RZ - 6.05 - FIT - 2.5, RZ + 6.05 + FIT + 2.5),
           bx(RS["top"] + 8.0, xi, SVY0 - FIT, SVY1 + FIT, RZ - 6.05 - FIT, RZ + 6.05 + FIT)),             # the tube round the back half of the servo
         bx(REC["x0"] - 2.0, xi + 0.1, -130, REC["y1"] + 2.0, REC["z0"] - 2.0, REC["z1"] + 2.0),            # pocket for the hose connectors (its walls)
         bx(BEDX - 1.0, xi + 0.1, -100.8, -99.3, VZ0 - 3.8, VZ0 - 0.5), bx(BEDX - 1.0, xi + 0.1, -100.8, -99.3, VZ1, VZ1 + 4.0), bx(BEDX - 1.0, xi + 0.1, -97.0, -70.0, VZ0 - 3.8, VZ0 - 2.3), bx(BEDX - 1.0, xi + 0.1, -97.0, -80.0, VSZ + 0.3, VSZ + 1.8),      # low ribs the selector's frame sits between
         cylx(3.5, 7.1, (xi - 3.45, -46.0, 24.0)),                                                          # boss for the one screw of the header
         *[prism_xz([(xi + 0.1, BOX_Z0 + BW - 0.1), (PUMP["x"] - 13.0, BOX_Z0 + BW - 0.1)] + [(PUMP["x"] + d, PUMP["z"] - math.sqrt(max(0.0, 18.3 ** 2 - d ** 2))) for d in (-13.0, -11.0, -9.0, -7.0, -5.0, -2.5, 0.0, 2.5, 5.0, 7.0, 9.0, 11.0, 13.0, 14.5, 16.0)]
                    + [(xi + 0.1, PUMP["z"] - 9.0)], y0, y0 + 3.0) for y0 in (-112.0, -72.0)],                    # two saddles under the pump's motor (drawn for a 36 mm motor: measure the real pump first)
         *[C(bx(PUMP["x"] - 3.0, PUMP["x"] + 3.0, y0, y0 + 8.0, BOX_Z0 + BW - 0.1, -99.25), bx(PUMP["x"] - 3.1, PUMP["x"] + 3.1, y0 + 1.7, y0 + 6.3, BOX_Z0 + BW + 0.05, -100.45)) for y0 in (-104.0, -84.0)],      # two loops on the bottom wall for the cable ties that hold it down
         *[cylx(3.0, xi + 0.1 - 43.6, ((xi + 0.1 + 43.6) / 2, y, z)) for y, z in BRD],                      # three posts for the board
         bx(BOX_X + PL_T + 0.2, xi + 0.1, BTN[0][1] - 9.0, -11 - BW + 0.1, ZI - 2.2, ZI + 0.1),              # top wall 4.2 thick over the buttons: their heads sit flush
         bx(BOX_X + PL_T + 0.2, xi + 0.1, SCR["y0"] - 1.8, SCR["y0"] - 0.3, ZI - 5.0, ZI + 0.1), bx(BOX_X + PL_T + 0.2, xi + 0.1, SCR["y1"] + 0.3, SCR["y1"] + 1.8, ZI - 5.0, ZI + 0.1),
         bx(SCR["x1"] + 0.3, xi + 0.1, SCR["y0"] - 1.8, SCR["y1"] + 1.8, ZI - 5.0, ZI + 0.1)]                # two fins and a stop: the screen's board slides in between them from the open side
    I += [bx(BOX_X + PL_T, xi + 0.1, y - 4.1, y + 4.1, z - 4.1, z + 4.1) for y, z in BPOST]
    cuts = [cylx(1.0, 11, (BOX_X + PL_T + 5.0, y, z)) for y, z in BPOST]                                   # pilot holes for the plate's screws
    cuts += [bx(REC["x0"], xi, -131, REC["y1"], REC["z0"], REC["z1"]),                                      # the pocket itself, open at the end face
             cylx(1.0, 6.0, (xi - 3.9, -46.0, 24.0)), *[cylx(0.85, 8.0, (47.5, y, z)) for y, z in BRD],
             *[cyly(3.6, 6, (HOSE_X, REC["y1"] + 1.0, z)) for z in HOSE_Z],                                 # six holes in its back wall for the bought hose couplers
             bx(SCR["wx"][0], SCR["wx"][1], SCR["wy"][0], SCR["wy"][1], ZI - 0.1, HOOD_TOP + 1),               # window of the screen, in the top wall
             *[cylz(6.1, 8, (x, y, HOOD_TOP - 2)) for x, y in BTN], *[cylz(7.5, 2.2, (x, y, HOOD_TOP - 1.0)) for x, y in BTN],      # buttons: 12 mm hole, head sunk 2 mm
             cyly(4.1, 6, (67.0, -12.0, -74.0)), cyly(3.2, 6, (67.0, -12.0, -86.0)),                        # far end wall, low: 12 V supply socket, socket of the temperature probe
             bx(BOX_X - 1, BOX_X + 22.0, PORT_Y - 6.5, PORT_Y + 6.5, BOX_Z0 - 1, BOX_Z0 + BW + 1),          # opening in the bottom wall under the port spigot and its hose (they lie lower than the wall's inner face)
             bx(BOX_X - 1, BOX_X + 1.6, -122, -110, HOOD_TOP - BW - 1, HOOD_TOP + 1)]                      # the groove for the hood's bulge runs out through the top wall
    return C(U(*I), *cuts)
def dlid():
    """drive box, the inner plate (printed with its inside face down).  Behind the outer magnet disc it is closed but for a hole for the horn's hub: when the
    box is pulled off the tank (the coupling holds on with 28 N) this web takes the servo along; the servo's case cannot pass the hole."""
    x0, x1 = BOX_X, BOX_X + PL_T; (ys, zs), d = STUD[1], 3.9 / math.sqrt(2)
    s = bx(x0, x1, -130 + BW + FIT, -11 - BW - FIT, BOX_Z0 + BW + FIT, HOOD_TOP - BW - FIT)
    cuts = [cylx(ROT_R + 1.0, ROT_POCKET - x0 + 0.1, ((x0 - 0.1 + ROT_POCKET) / 2, RY, RZ)),             # pocket for the disc, 0.8 behind it (the ears stop the servo after 0.7)
            cylx(5.5, PL_T + 1, ((x0 + x1) / 2, RY, RZ)),                                                  # hole for the horn's hub; 1.6 of web round it
            *[cylx(4.1, PL_T - 0.4, (x1 - (PL_T - 0.5) / 2 + 0.05, y, z)) for y, z in DOCK],                # lock magnets go in from inside: 0.5 of printed skin toward the tank
            diamond(3.9, 1.9, x0 - 0.1, *STUD[0]),
            prism_yz([(ys + sy * 0.6 + sy * d * (1 - abs(k)), zs + k * d) for sy, ks in ((-1, (1, 0, -1)), (1, (-1, 0, 1))) for k in ks], x0 - 0.1, x0 + 1.8),      # the second socket is a slot along the tank (the same diamond, 1.2 longer): only the first stud sets the place lengthwise
            bx(x0 - 0.1, x0 + 1.6, -122, -110, 3, HOOD_TOP + 1),                                           # groove: the bulge of the hood (its cable way) passes here when the hood is lifted
            bx(x0 - 0.1, x1 + 0.1, -120.5, -111.5, -6, 3.5),                                               # the knife servo's cable comes in here, right under that bulge
            cylx(4.1, PL_T + 1, ((x0 + x1) / 2, PORT_Y, PORT_Z))]                                          # the port spigot sits in this hole
    for y, z in BPOST: cuts += [cylx(1.5, PL_T + 1, ((x0 + x1) / 2, y, z)), cylx(2.7, 2.1, (x0 + 0.95, y, z))]      # four screws, heads sunk 2 mm
    return C(s, *cuts)
def spigot():
    """port spigot (printed standing): a smooth nose that plugs into the silicone sleeve in the tank's pad, a collar behind the plate, a barb for the hose inside"""
    return C(U(cylx(2.99, 4.5, (BOX_X - 2.15, PORT_Y, PORT_Z)),      # drawn at the sleeve's bore; print the nose 0.6 bigger (6.6) so that it stretches the sleeve
                cylx(4.0, PL_T, (BOX_X + PL_T / 2, PORT_Y, PORT_Z)), cylx(5.5, 2.0, (BOX_X + PL_T + 1.0, PORT_Y, PORT_Z)),
               cylx(3.6, 10.0, (BOX_X + PL_T + 7.0, PORT_Y, PORT_Z)), cylx(4.1, 1.5, (BOX_X + PL_T + 8.0, PORT_Y, PORT_Z))), cylx(2.3, 30, (BOX_X + 5, PORT_Y, PORT_Z)))
# --- what is in the box besides the reel servo.  Bought parts are blocks of their real outer size
def pump():      # ZC-A210-type gear pump: motor 36 x 57, head with two 8.5 mm hose connectors (sellers disagree on its size: measure the real one first)
    y0, y1, z, x = PUMP["y0"], PUMP["y1"], PUMP["z"], PUMP["x"]
    return U(cyly(18.0, 57.0, (x, y0 + 28.5, z)), bx(x - 18, x + 18, y0 + 57, y1, z - 18, z + 18), cylz(4.25, 12, (x - 9, y1 - 4, z + 24)), cylz(4.25, 12, (x + 9, y1 - 4, z + 24)))
def screen(): return U(bx(SCR["x0"], SCR["x1"], SCR["y0"], SCR["y1"], ZI - 4.9, ZI - 3.3), bx(SCR["wx"][0] - 1.5, SCR["wx"][1] + 1.5, SCR["wy"][0] - 2, SCR["wy"][1] + 6, ZI - 3.3, ZI - 0.05),
                       bx(SCR["x0"] + 7.5, SCR["x0"] + 27.5, SCR["y0"] + 1.0, SCR["y0"] + 7.0, ZI - 9.5, ZI - 4.9))                # board, the glass on it, the plug on its back
def glass(): return bx(SCR["wx"][0] + 0.2, SCR["wx"][1] - 0.2, SCR["wy"][0] + 0.2, SCR["wy"][1] - 0.2, ZI - 0.05, HOOD_TOP - 0.3)
def buttons(): return U(*[U(cylz(7.0, 2.0, (x, y, HOOD_TOP - 1.0)), cylz(5.9, 20.0, (x, y, HOOD_TOP - 12.0))) for x, y in BTN])
def board(): return U(bx(42.0, 43.6, -56.0, -16.0, -25.0, 35.0), bx(43.6, 52.0, -50.0, -28.0, 6.0, 24.0), bx(43.6, 50.0, -50.0, -24.0, -19.0, 1.0))      # 4 x 6 cm perfboard with the controller and the drivers
def couplers(): return U(*[U(cyly(3.5, 36.0, (HOSE_X, REC["y1"] - 2.0, z)), cyly(5.2, 3.0, (HOSE_X, REC["y1"] + 3.5, z))) for z in HOSE_Z])      # bought straight hose couplers 6 mm, collar behind the pocket wall
def hoses(): return U(*[C(cyly(3.5, 23.9, (HOSE_X, -82.05, z)), cyly(2.5, 26, (HOSE_X, -82, z)), bx(BEDX - 9.0, BEDX - 0.68, -81.4, -78.6, z - 5, z + 5)) for z in HOSE_Z])      # six pieces of silicone hose 5 x 7 (drawn round, from the coupler to the header's barb)
def sockets(): return U(cyly(4.0, 14.0, (67.0, -18.0, -74.0)), cyly(3.1, 12.0, (67.0, -17.0, -86.0)))
def sensor(): return bx(XI - 14.85, XI - 0.15, -34.0, -22.4, -45.0, -10.6)                                      # XKC-Y26A: clips on the hose between header and pump, tells liquid from air through the hose wall (34.4 x 14.7 x 11.6)
def sleeve(): return C(cylx(4.5, 4.7, (BOX_X - 2.7, PORT_Y, PORT_Z)), cylx(3.0, 6, (BOX_X - 2.7, PORT_Y, PORT_Z)))
def servo_sel(): return SERVO + f" | rot(0, 0, -90) | rot(-90, 0, 0) | rot(0, -90, 0) | move{P(VC['x'], VC['y'], VB + 14.5)}"      # shaft pointing down into the camshaft's top

# --- hose selector: printed parts
def trap(a, flat, width): return 1.0 if a <= flat else 0.0 if a >= width else (width - a) / (width - flat)
def vcam_pts(i):
    """outline of the camshaft at hose i with the shaft at angle 0 (all six shut).  A lever's rib touches it on its +x side"""
    R = VC["r"]; fl = math.degrees(0.5 / R); wd = fl + math.degrees(VC["dip"] / R); pts = []         # 45 degree ramps
    for k in range(0, 360, 2):
        d = abs((k + VA[i] + 180.0) % 360.0 - 180.0); e = abs((k + VREST + 180.0) % 360.0 - 180.0)
        r = R - VC["dip"] * trap(d, fl, wd) - VC["rest"] * trap(e, 2.0, 7.0)
        pts.append((VC["x"] + r * cos(rad(k)), VC["y"] + r * sin(rad(k))))
    return pts
def vcam():
    """camshaft, printed standing on its top end.  Its body runs in the top plate's hole (that is also the way in), a stub in the bottom plate; the servo's stock cross horn lies in the slots of its top"""
    x, y, R = VC["x"], VC["y"], VC["r"]; zt = VZ1 + 4.8
    I = [f"extrude2d({poly(vcam_pts(i))}, {z - 4.2:.3f}, {z + 4.2:.3f})" for i, z in enumerate(HOSE_Z)]
    I += [cylz(R, HOSE_Z[i + 1] - HOSE_Z[i] - 8.4 + 0.2, (x, y, (HOSE_Z[i] + HOSE_Z[i + 1]) / 2)) for i in range(5)]
    I += [cylz(R, zt - (HOSE_Z[-1] + 4.2) + 0.1, (x, y, (zt + HOSE_Z[-1] + 4.2 - 0.1) / 2)), cylz(3.0, 2.4, (x, y, VZ0 - 0.8))]
    cuts = [cylz(3.9, 3.1, (x, y, zt - 1.45)), box(CROSS + 1, HORN["arm_w"] + 0.3, 1.9, (x, y, zt - 0.85)), box(HORN["arm_w"] + 0.3, CROSS + 1, 1.9, (x, y, zt - 0.85))]
    return C(U(*I), *cuts)
def vlever(z):
    """one lever, drawn shut.  Two arms grow from its hub side by side: the thicker one carries the rib that rides on the cam, the thin one (a leaf) the nose that
    squeezes the hose.  Together they give about 4 N per mm: with the nose set 1.1 past a shut hose that is about 4 N on the hose."""
    px, py = VP; fx = VC["x"] + VC["r"]
    hub = [(px + 3.3 * cos(rad(k)), py + 3.3 * sin(rad(k))) for k in range(-36, 217, 12)]
    B = BEDX
    pts = [(fx + 0.6, -83.0), (B - 10.4, -83.0), (B - 10.4, -67.5), (B - 9.4, -67.5), (B - 9.4, -81.2), (B - 7.8, -81.2), (B - 1.9, -81.2), (B - 0.7, -80.0), (B - 1.9, -78.8), (B - 7.8, -78.8), (B - 7.8, -64.5)] + hub + \
          [(fx + 0.6, -66.2), (fx + 0.6, -78.0), (fx, -79.4), (fx, -80.6), (fx + 0.6, -82.0)]
    return C(U(f"extrude2d({poly(pts)}, {z - 4.0:.3f}, {z + 4.0:.3f})", cylz(3.3, 10.8, (px, py, z + 1.4))), cylz(1.7, 12, (px, py, z + 1.4)))
def vlevers(): return U(*[vlever(z) for z in HOSE_Z])
def vframe():
    """frame, printed lying on its back.  Three plates stand on the back: bottom and top carry the camshaft and the levers' pin, the third one the servo"""
    x0, x1, y0, y1, cx, cy = BEDX - 36.4, BEDX + 0.1, -99.0, -59.5, VC["x"], VC["y"]; xb = BEDX + 2.3; xt = BOX_X + PL_T + 0.5
    I = [bx(BEDX, xb, -92.0, -63.0, VZ0 - 2.0, VZ1 + 2.5), bx(BEDX, xb, y0, -78.0, VZ1 + 2.4, VSZ),               # (between the plates the back starts behind the couplers' ends: the hoses pushed over them need the room)
         bx(BEDX, xb, y0, -91.9, VZ0 - 2.0, VZ0), bx(BEDX, xb, y0, -91.9, VZ1, VZ1 + 2.5),
         bx(BEDX, xb, -63.1, y1, VZ0 - 2.0, VZ0), bx(BEDX, xb, -63.1, y1, VZ1, VZ1 + 2.5),                 # (the back goes on under the two plates only: the header stands between them)
         bx(x0, x1, y0, y1, VZ0 - 2.0, VZ0), bx(x0, x1, y0, y1, VZ1, VZ1 + 2.5),
         bx(xt, x0 + 0.1, y0, y0 + 10.0, VZ0 - 2.0, VZ0), bx(xt, x0 + 0.1, y0, y0 + 10.0, VZ1, VZ1 + 2.5),      # two tongues reach the box's inner plate: with the plate on, the frame cannot leave its ribs
         f"extrude2d({poly([(x0, y0), (x1, y0), (x1, -78.0), (BEDX - 14.5, -63.4), (BEDX - 14.5, -57.0), (x0, -57.0)])}, {VSZ - 2.5:.3f}, {VSZ:.3f})"]
    cuts = [cylz(3.2, 3.0, (cx, cy, VZ0 - 1.0)), cylz(VC["r"] + 0.2, 3.5, (cx, cy, VZ1 + 1.25)),
            cylz(1.6, 3.0, (VP[0], VP[1], VZ0 - 1.0)), cylz(1.6, 3.5, (VP[0], VP[1], VZ1 + 1.25)),
            bx(cx - 6.25, cx + 6.25, cy - 6.15, cy + 17.55, VSZ - 3.0, VSZ + 0.5),
            *[cylz(0.8, 3.5, (cx, cy + 5.7 + d, VSZ - 1.25)) for d in (-14.25, 14.25)]]
    return C(U(*I), *cuts)
def vpin(): return C(U(cylz(1.5, VZ1 + 2.5 - (VZ0 - 2.0), (VP[0], VP[1], (VZ1 + 2.5 + VZ0 - 2.0) / 2)), cylz(3.0, 1.5, (VP[0], VP[1], VZ1 + 3.25))),
                      bx(VP[0] - 4, VP[0] + 4, VP[1] - 4, VP[1] - 1.2, VZ0 - 3, VZ1 + 5))      # one side flat: it is printed lying on it
def header_a():
    """header, part A: six barbs for the 5 mm hoses (printed pointing up) on a bar with a trough in its back"""
    h = HDR; x = HOSE_X
    I = [bx(h["x0"], h["x1"], h["ya"], h["yb"], h["z0"], h["z1"])]
    for z in HOSE_Z: I += [cyly(2.5, 8.1, (x, h["ya"] - 3.95, z)), f"cone(2.95, 2.3, 2.6, segs=48) | rot(90, 0, 0) | rot(0, 3.0, 0) | move{P(x, h['ya'] - 5.9, z)}"]
    cuts = [cyly(1.6, 16.0, (x, h["ya"] - 1.5, z)) for z in HOSE_Z] + [bx(x - 2.5, x + 2.5, h["yb"] - 3.5, h["yb"] + 0.1, HOSE_Z[0] - 2.5, HOSE_Z[-1] + 2.5)]
    return C(U(*I), *cuts)
def header_b():
    """header, part B: the lid, glued on with epoxy; its barb (for the 6 mm hose to the pump) points the other way; a lug takes the one screw"""
    h = HDR; x = HOSE_X
    I = [bx(h["x0"], h["x1"], h["yb"], h["yc"], h["z0"], h["z1"]),
         cyly(3.1, 12.1, (x, h["yc"] + 5.95, h["zo"])), f"cone(2.8, 3.7, 3.0, segs=48) | rot(90, 0, 0) | rot(0, 3.0, 0) | move{P(x, h['yc'] + 9.0, h['zo'])}",
         bx(h["x0"], h["x0"] + 3.0, h["yc"] - 0.1, -42.0, 20.0, 28.0)]
    cuts = [cyly(2.1, 18.0, (x, h["yc"] + 4.5, h["zo"])), cylx(1.5, 5.0, (h["x0"] + 1.5, -46.0, 24.0))]
    return C(U(*I), *cuts)

# ---------------------------------------------------------------------------------------------------------------- bought parts (dummies)
# Feetech SCS0009 by the maker's drawing (product specification 2020-11-23): body 23.3 x 12.1, 25.25 from the bottom to the top of the output boss, spline 3.2 beyond it;
# the shaft is 5.7 from the middle of the long side; ears 1.6 thick, 6.85..8.45 below the boss top, 32.5 over the tips, two 2 mm holes 28.5 apart; the lead leaves the end next to the shaft
SERVO = U(bx(-6.05, 6.05, -14.5, 10.75, -5.95, 17.35), bx(-6.05, 6.05, -7.65, -6.05, -10.55, 21.95), cyly(2.0, 3.2, (0, -16.1, 0)))
def servo_reel(): return SERVO + f" | rot(0, 0, -90) | rot(-90, 0, 0) | move{P(RS['top'] + 14.5, RY, RZ)}"
def servo_knife(): return SERVO + f" | rot(0, 0, -90) | rot(-90, 0, 0) | rot(180, 0, 0) | move{P(KS['top'] + 14.5, KS['y'], KS['z'])}"
def cassette():
    """ISO 1007 (figure 3, biggest allowed): body 25.3 x 43.4, lip 10.6..12.65 from the axis ending 12.75 below it, long hub 11 x 4.3 on +x, flat on -x"""
    x0, x1 = CAS["x0"], CAS["x1"]
    return U(cylx(12.65, x1 - x0, ((x0 + x1) / 2, CY, CZ)), bx(x0, x1, CY + 10.6, CY + 12.65, CZ - 12.75, CZ), cylx(5.5, CAS["hub"] + 0.1, (x1 + CAS["hub"] / 2 - 0.05, CY, CZ)))

REEL = lambda e: e + RP                                                                                   # reel-local -> assembled
# name: (title, expression in its assembled place, rotation that lays it on the bed, colour key, number, note)
PARTS = [
    ("01_tub",          "罐子下半（药水在这里）",      tub(),                "",                 "tank3",  1, "竖着打，不用支撑；要不漏水：壁打 4 圈、100% 填充；两头的卡扣一起打出来"),
    ("02_top",          "罐顶（带刀槽、舵机座）",      top(),                "",                 "cradle", 1, "底朝下打"),
    ("03_cap",          "片盒托板",                    cap(),                "",                 "frame2", 1, "平着打；两颗螺丝拧在罐顶的侧墙上"),
    ("04_slit_block",   "进片缝块（两颗螺丝拧在罐顶下面）", slit_block(),    "rot(180, 0, 0)",   "gray",   1, "倒着打"),
    ("05_hood",         "遮光罩（罩住整个罐顶）",      hood(),               "rot(180, 0, 0)",   "dark",   1, "倒着打；黑色"),
    ("06_knife_carrier", "刀架（带抬销子的斜块）",     carrier(),            "rot(180, 0, 0)",   "arrow",  1, "倒着打；刀片的金属背卡进下面的斜槽里粘住"),
    ("07_hub_front",    "转盘轴 前半",                 REEL(hub_front()),    None,               "hub",    1, "大头朝下"),
    ("08_hub_back",     "转盘轴 后半（带一个小凸块）", REEL(hub_back()),     None,               "hub",    1, "大头朝下"),
    ("09_dowel",        "轴的对接方销",                REEL(dowel()),        None,               "gray",   1, "平着打"),
    ("10_flange_front", "转盘侧板 前（跟轴一起转）",   REEL(flange(-1)),     None,               "reel",   1, "螺旋筋朝上，0.12 层高，不要开“填缝”"),
    ("11_flange_back",  "转盘侧板 后（装片时被销子顶住）", REEL(flange(1)),  None,               "reel",   1, "螺旋筋朝上，0.12 层高"),
    ("12_rotor_in",     "罐内磁铁盘",                  REEL(rotor_in()),     None,               "blade",  1, "光面朝下打；磁铁从背面放进去再灌胶封死"),
    ("13_rotor_out",    "罐外磁铁盘（装在舵机上）",    REEL(rotor_out()),    None,               "blade",  1, "十字槽朝下打"),
    ("14_drive_box",    "舵机盒 外壳（和罐子一样高一样长）", dbox(),          "rot(0, 90, 0)",    "shell",  1, "大平面朝下打，不用支撑"),
    ("15_drive_lid",    "舵机盒 内板（朝罐子的那一面）", dlid(),              "rot(0, 90, 0)",    "shell",  1, "朝罐子的一面朝上打；四颗螺丝"),
    ("17_port_spigot",  "药水口的插嘴",                spigot(),             "rot(0, 90, 0)",    "arrow",  1, "立着打，层高 0.12；100 % 填充"),
    ("18_valve_frame",  "选药阀的架子",                vframe(),             "rot(0, 90, 0)",    "frame2", 1, "背面朝下躺着打，不用支撑"),
    ("19_valve_cam",    "选药阀的凸轮轴",              vcam(),               "rot(180, 0, 0)",   "carousel", 1, "有十字槽的一头朝下立着打，0.12 层高"),
    ("20_valve_lever",  "夹管的压杆（一共 6 个）",     vlevers(),            "",                 "arrow",  6, "平着打；线条顺着长度方向"),
    ("21_header_a",     "汇合管座（六个小管嘴）",      header_a(),           "rot(-90, 0, 0)",   "tank3",  1, "管嘴朝上打，0.12 层高，壁 4 圈、100 % 填充"),
    ("22_header_b",     "汇合管座的盖（出口管嘴）",    header_b(),           "rot(90, 0, 0)",    "tank3",  1, "管嘴朝上打，0.12 层高；和管座用环氧胶粘死"),
    ("23_valve_pin",    "压杆的轴销",                  vpin(),               "rot(90, 0, 0)",    "gray",   1, "躺着打"),
    ("16_crank_knife",  "推刀摇臂（套在舵机自带的单臂上）", crank_knife(),   "rot(0, 90, 0)",    "servo",  1, "小柱朝上"),
]
REEL_BED = {"07_hub_front": "rot(-90, 0, 0)", "08_hub_back": "rot(90, 0, 0)", "09_dowel": "", "10_flange_front": "rot(90, 0, 0)",
            "11_flange_back": "rot(-90, 0, 0)", "12_rotor_in": "rot(90, 0, 0)", "13_rotor_out": "rot(90, 0, 0)"}
LOCAL = {"20_valve_lever": lambda: vlever(HOSE_Z[0]), "07_hub_front": hub_front, "08_hub_back": hub_back, "09_dowel": dowel, "10_flange_front": lambda: flange(-1), "11_flange_back": lambda: flange(1),
         "12_rotor_in": rotor_in, "13_rotor_out": rotor_out}
BOUGHT = [("servo_reel", servo_reel(), "servo"), ("servo_knife", servo_knife(), "servo"), ("cassette", cassette(), "can"),
          ("blade", blade(), "steel"), ("pin_screw", pin_screw(), "steel"), ("pin_washer", pin_washer(), "steel"),
          ("ball_front", REEL(ball(-1)), "steel"), ("ball_back", REEL(ball(1)), "steel"), ("wall_washer", wall_washer(), "steel"),
          ("horn_reel", REEL(horn_reel()), "gray"), ("horn_knife", horn_knife(), "gray"),
          ("pump", pump(), "pumps"), ("screen", screen(), "pcb"), ("glass", glass(), "screen"), ("buttons", buttons(), "steel"), ("board", board(), "pcb"), ("couplers", couplers(), "gray"),
          ("sockets", sockets(), "dark"), ("sleeve", sleeve(), "c_water"), ("servo_sel", servo_sel(), "servo"), ("hoses", hoses(), "c_water"), ("sensor", sensor(), "dark")]
def magnets():
    mg = [(cylx(4.0, 1.96, (BOX_X - 1.02, y, z)), "steel") for y, z in DOCK] + [(cylx(4.0, 1.96, (BOX_X + 1.5, y, z)), "steel") for y, z in DOCK]
    return mg + [(REEL(cyly(MAG["d"] / 2, MAG["t"], mag_at(yy, k=k))), "steel") for k in range(MAG["n"]) for yy in (-27.4, -33.7)]

def roof_magnets(): return [(cylz(4.0, 2.0, (x, y, 7.5)), "steel") for x, y in MAGT] + [(cylz(4.0, 2.0, (x, y, 10.1)), "steel") for x, y in MAGO]
def side_magnets(): return [(cylx(4.0, 1.96, (DOCK_X + 1.02, y, z)), "steel") for y, z in SIDE_MAG]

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

def export(only=None):
    parts = []; G = {}
    for name, title, expr, bed, col, n, note in PARTS:
        if only and name not in only: continue
        src = LOCAL[name]() if name in LOCAL else expr; rot = REEL_BED.get(name, bed)
        stl = os.path.join(OUT, name + ".stl")
        if os.path.exists(stl): os.remove(stl)
        K.run('units("mm")\npart = ' + src + (f" | {rot}" if rot else "") + " | align(z, min, 0) | align(x, center, 0) | align(y, center, 0)\n", name, stl, scene=False)
        tri = read_stl(stl); lo, hi = tri.reshape(-1, 3).min(0), tri.reshape(-1, 3).max(0); bad, vol, foot = mesh_report(tri)
        parts.append(dict(name=name, title=title, n=n, note=note, size=[round(float(v), 1) for v in hi - lo], tris=len(tri), open_edges=bad, cm3=round(vol / 1000, 1), bed_cm2=round(foot / 100, 1)))
        print(f"{name:18s} {parts[-1]['size']}  {len(tri):6d} tris  open edges {bad}  {parts[-1]['cm3']:6.1f} cm3  on bed {parts[-1]['bed_cm2']:5.1f} cm2", flush=True)
        G[name] = K.export_group(name + "_asm", [(expr, col)]); G[name + "@bed"] = K.export_group(name + "_bed", [(src + (f" | {rot}" if rot else "") + " | align(z, min, 0) | align(x, center, 0) | align(y, center, 0)", col)])
    if only: return parts
    for name, expr, col in BOUGHT: G["buy_" + name] = K.export_group("buy_" + name, [(expr, col)])
    mg = magnets()                                                                                        # lock magnets on the tank, on the drive box; coupling magnets inside, outside
    for key, part in (("buy_mag_tub", mg[:2]), ("buy_mag_box", mg[2:4]), ("buy_mag_in", mg[4::2]), ("buy_mag_out", mg[5::2]), ("buy_mag_side", side_magnets()), ("buy_mag_roof", roof_magnets())): G[key] = K.export_group(key, part)
    json.dump(parts, open(os.path.join(OUT, "parts.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    meta = dict(parts=parts, RY=RY, RZ=RZ, KN_STROKE=KN_STROKE, KN_CUT=KN_CUT, PIN_UP=PIN_LIFT, plastic_cm3=round(sum(p["cm3"] * p["n"] for p in parts), 1),
                YS=YS, CY=CY, CZ=CZ, XD=XD, KS=KS, KN_R=KN_R, KN_A=KN_A, PIN_XY=PIN_XY, PIN_TOP=PIN_TOP, RHO=RHO, R_OUT=LB.R_OUT, R0=LB.R0, PITCH=PITCH, FILM_CAP=round(FILM_CAP, 1), GAP=GAP,
                CAS=CAS, PORT_Y=PORT_Y, SIZE=[BOX_OUT + 36.5, 123.4, 104 + HOOD_TOP], HOOD_TOP=HOOD_TOP, DOCK_X=DOCK_X, SIDE_MAG=SIDE_MAG, BOX_X=BOX_X, BOX_OUT=BOX_OUT)
    json.dump(dict(meta=meta, groups=G), open(os.path.join(WEB, "print.json"), "w"))
    print("print.json", round(os.path.getsize(os.path.join(WEB, "print.json")) / 1e6, 2), "MB;  plastic", meta["plastic_cm3"], "cm3")
    return parts

# pairs that touch on purpose (looked at one by one; anything else that is not clear by 0.15 mm is reported as NEW)
EXPECT = {tuple(sorted(k)) for k in [
    ("01_tub", "02_top"), ("02_top", "05_hood"), ("02_top", "03_cap"), ("02_top", "04_slit_block"), ("14_drive_box", "15_drive_lid"),      # seats
    ("01_tub", "14_drive_box"), ("01_tub", "15_drive_lid"), ("01_tub", "mag_dock"), ("15_drive_lid", "mag_dock"), ("01_tub", "mag_side"), ("01_tub", "sleeve"), ("17_port_spigot", "sleeve"), ("15_drive_lid", "17_port_spigot"), ("14_drive_box", "couplers"), ("14_drive_box", "buttons"),
    ("14_drive_box", "sockets"), ("14_drive_box", "screen"), ("14_drive_box", "glass"), ("screen", "glass"), ("couplers", "hoses"), ("20_valve_lever", "hoses"), ("18_valve_frame", "hoses"), ("21_header_a", "hoses"), ("19_valve_cam", "20_valve_lever"), ("18_valve_frame", "23_valve_pin"),
    ("21_header_a", "22_header_b"), ("14_drive_box", "21_header_a"), ("14_drive_box", "22_header_b"), ("18_valve_frame", "servo_sel"), ("14_drive_box", "sensor"), ("14_drive_box", "board"), ("01_tub", "mag_roof"), ("02_top", "mag_roof"),                           # drive box on the tank wall
    ("01_tub", "12_rotor_in"), ("01_tub", "reel"), ("01_tub", "wall_washer"), ("13_rotor_out", "wall_washer"),                               # the two thrust faces of the coupling
    ("12_rotor_in", "mag_in"), ("13_rotor_out", "mag_out"), ("07_hub_front", "12_rotor_in"), ("07_hub_front", "08_hub_back"),
    ("07_hub_front", "10_flange_front"), ("08_hub_back", "11_flange_back"), ("10_flange_front", "ball_front"), ("11_flange_back", "ball_back"),
    ("02_top", "06_knife_carrier"), ("06_knife_carrier", "blade"), ("02_top", "servo_knife"), ("14_drive_box", "servo_reel"),               # slide on the ledges / lie on their seats
    ("02_top", "pin_washer"), ("pin_screw", "pin_washer"), ("06_knife_carrier", "pin_washer"),
    ("13_rotor_out", "horn_reel"), ("16_crank_knife", "horn_knife"), ("horn_reel", "servo_reel"), ("horn_knife", "servo_knife")]}   # each horn lies in its slot, on its shaft                                              # the washer rests on the guide or on the wedge
KNIFE = ("06_knife_carrier", "blade", "16_crank_knife", "horn_knife"); PINP = ("pin_screw", "pin_washer")
REELP = ("07_hub_front", "08_hub_back", "09_dowel", "10_flange_front", "11_flange_back", "12_rotor_in", "ball_front", "ball_back")
def solids():
    S = {n: e for n, _, e, *_ in PARTS}; S.update({n: e for n, e, _ in BOUGHT})
    S["mag_roof"] = U(*[e for e, _ in roof_magnets()])
    S["mag_side"] = U(*[e for e, _ in side_magnets()]); S["mag_dock"] = U(*[e for e, _ in magnets()[:4]]); S["mag_in"] = U(*[e for e, _ in magnets()[4::2]]); S["mag_out"] = U(*[e for e, _ in magnets()[5::2]])
    return S
def knife_at(dy):
    a = math.degrees(math.asin((dy - KN_STROKE / 2) / KN_R))
    return {"06_knife_carrier": carrier(dy), "blade": blade(dy), "16_crank_knife": crank_knife(a), "horn_knife": horn_knife(a)}
def states():
    """name -> (parts that are somewhere else in this state, the base parts they replace)"""
    T = {}
    T["cut"] = (knife_at(KN_CUT), KNIFE)                                                                  # knife at the end of the cut, pin still down
    T["mid"] = (knife_at(KN_STROKE / 2), KNIFE)                                                           # crank pin at the top of its arc
    for sx in (12.5, 13.5, 14.5):                                                                         # the wedge is lifting the pin
        up = max(0.0, (sx - 11.5) * math.tan(rad(PIN_SLOPE)) - 0.4); e = knife_at(sx); e.update({"pin_screw": pin_screw(up), "pin_washer": pin_washer(up)})
        T[f"lift{sx}"] = (e, KNIFE + PINP)
    e = knife_at(KN_STROKE); e.update({"pin_screw": pin_screw(PIN_LIFT), "pin_washer": pin_washer(PIN_LIFT)})
    T["end"] = (e, KNIFE + PINP)                                                                          # knife at full travel, pin lifted
    for th in (25, 100, 190, 280):                                                                        # developing: the whole reel turns, pin up
        d = dict(e); d["reel"] = REEL(U(flange(-1), flange(1), hub_front(), hub_back(), rotor_in()) + f" | rot(0, {th}, 0)")
        T[f"dev{th}"] = (d, KNIFE + PINP + REELP + ("mag_in",))
    fr = lambda q: REEL(q + f" | rot(0, {RHO:.1f}, 0)")                                                    # loading stroke: hub + front flange RHO ahead, back flange held by the pin
    T["stroke"] = ({"10_flange_front": fr(flange(-1)), "08_hub_back": fr(hub_back()), "07_hub_front": fr(hub_front()), "12_rotor_in": fr(rotor_in()), "ball_front": fr(ball(-1))},
                   ("10_flange_front", "08_hub_back", "07_hub_front", "12_rotor_in", "ball_front", "09_dowel", "mag_in"))
    return T

def overlap(ea, eb, tag="overlap", kit=None):
    """volume two solids share, mm3 (0 when they only touch): the clearance query calls some face-on-face seats INTERSECTING"""
    import subprocess, labkit
    k = kit or K; p = os.path.join(k.tmp, tag + ".sculta"); stl = os.path.join(k.tmp, tag + ".stl")
    if os.path.exists(stl): os.remove(stl)
    open(p, "w", encoding="utf-8").write('units("mm")\npart = ' + ea + " | intersect(" + eb + ")\n")
    subprocess.run(labkit.SCULTA + ["eval", "--unit", "mm", "--out", stl, p], cwd=labkit.ROOT, capture_output=True, text=True, encoding="utf-8", errors="replace")
    return mesh_report(read_stl(stl))[1] if os.path.exists(stl) else 0.0
def check(verbose=False):
    S = solids(); A = dict(S); jobs = [("rest", a, b) for i, a in enumerate(S) for b in list(S)[i + 1:]]
    for tag, (moved, gone) in states().items():
        M = {f"{k}@{tag}": v for k, v in moved.items()}; A.update(M); mk = list(M)
        jobs += [(tag, m, b) for m in mk for b in S if b not in gone]                                     # moved part against everything that stayed
        if not tag.startswith("dev"): jobs += [(tag, m, n) for i, m in enumerate(mk) for n in mk[i + 1:]]
        else: jobs += [(tag, f"reel@{tag}", n) for n in mk if not n.startswith("reel")]
    N = {k: "s%03d" % i for i, k in enumerate(A)}; R = {v: k for k, v in N.items()}
    seen = set(); rows = []
    jobs = [j for j in jobs if not ((j[1], j[2]) in seen or seen.add((j[1], j[2])))]
    for i in range(0, len(jobs), 500):                                                                    # sculta takes at most 4096 statements a run
        rows += K.clearances([f"{N[k]} = {e}" for k, e in A.items()], f"c_print_check{i // 500}", [(N[a], N[b]) for _, a, b in jobs[i:i + 500]])
    bad = 0; new = 0
    for a, b, st, md in rows:
        if st == "INTERSECTING":
            v = overlap(A[R[a]], A[R[b]])
            if v < 0.05: st = "CONTACT"                                                                   # they share no volume: a seat
            else: md = f"{v:.2f} mm3 shared"
        if st != "CLEAR" or (md is not None and md < 0.15):
            key = tuple(sorted((R[a].split("@")[0], R[b].split("@")[0]))); ok = key in EXPECT and st != "INTERSECTING"
            bad += st == "INTERSECTING"; new += not ok
            if verbose or not ok: print(f"  {'' if ok else 'NEW '}{R[a]:24s} {R[b]:24s} {st:13s} {'' if md is None else md if isinstance(md, str) else round(md, 2)}")
    print(len(rows), "pairs checked;", bad, "intersecting;", new, "not in the expected list")
    return rows

if __name__ == "__main__":
    a = sys.argv[1:]
    if a and a[0] == "check": check(len(a) > 1)
    elif a and a[0] == "only": export(set(a[1:]))
    else: export()
