"""Variant C (12-19): the dark box only, as small as it gets.  Frame = the old feed-head frame LS (tank roof z = 12, film goes down at y = YS).
Cassette (leader already out) lies on the tank roof straight above the roller well; hand knife under its mouth (Lab-Box style); closed tank,
ratchet reel, magnetic drive from B.  No tower, no extraction, no unloading, no drying / scanning / strip cutting.
  python scripts/c_box.py           -> web/c/geometry.json
  python scripts/c_box.py check     -> clearance check of the new parts"""
import os, sys, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import machine_v3 as M3, labbox as LB
from labkit import Kit, P, bx, cylx, cyly, cylz, cut

OUT = os.path.join(os.path.dirname(HERE), "web", "c"); os.makedirs(OUT, exist_ok=True)
K = Kit(OUT, M3.C)
YS, ZS = M3.YS, M3.ZS; RY, RZ = M3.REEL_LS
LIP_Z = 30.0                                   # cassette mouth (pointing down) 18 mm above the roof
CAN = (YS + 10.8, LIP_Z + 12.5)                # cassette axis (y, z): the film leaves the mouth on the line y = YS
KZ = 27.0                                      # knife plane
BODY = (-36.0, 75.0, -133.0, 3.0, -110.0, 14.0)   # outer case x0 x1 y0 y1 z0 z1
HOOD_Z = 62.0
B_M = (LB.R_OUT - LB.R0) / (LB.PITCH / (2 * math.pi))
RP = f" | rot(0, {-math.degrees(math.pi / 2 - B_M):.2f}, 0) | move{P(LB.REEL[0], 0, LB.REEL[1])}{M3.LBPOST} | move{P(0, -RY, -RZ)}"   # reel parts about their own axis

ZL = 9.0                                       # the tank splits here: everything above is one lift-off top (roof plate with all that sits on it)
def tank():
    """the tub: tank below the split, two OPEN-TOP saddles for the reel, side port, two clips for the top"""
    T = M3.tank3(); S = M3.tank_in()[0][0]
    return [(T[0][0] + f" | cut({bx(-40, 40, -140, 0, ZL, 40)})", T[0][1]), (S, "inner"), (S.replace("28.25", "-28.25"), "inner"), T[29],
            (bx(-8, 8, -130.9, -130.05, 0, 13), "arrow"), (bx(-8, 8, -10.9, -9.4, 0, 13), "arrow")]
def top():
    """the lift-off top: roof plate with a lip that drops into the tub, slot with edge rails, holding pin + its servo, vent, knife servo"""
    T = M3.tank3()
    lip = f"{bx(-29.8, 29.8, -126.8, -14.2, 5, ZL)} | cut({bx(-28.3, 28.3, -125.3, -15.7, 4, ZL + 1)})"
    return [(T[0][0] + f" | cut({bx(-40, 40, -140, 0, -110, ZL)})", T[0][1]), (lip, T[0][1])] + [T[i] for i in (1, 14, 15, 16, 17, 26, 30)] + [
        (bx(-33, -9.8, -105, -77.5, 13, 25), "servo"), (cyly(3, 2, (-15.8, -76.5, 19)), "steel"), (bx(-20.6, -14.3, -76.4, -75.0, 18, 20), "gray")]
def seat():
    """cassette cradle plate over the roof, knife with its two guide rails, anvil"""
    cy, cz = CAN; I = []
    slot = bx(-19, 19, YS - 2.2, YS + 2.2, 20, 40)
    I.append((f"{bx(-31, 31, YS - 2.5, -9, 28.6, 30.0)} | cut({slot}) | cut({cylx(12.9, 49, (0, cy, cz))})", "cradle"))          # floor under the cassette
    for s in (-1, 1):
        I.append((f"{bx(s * 27.5 - 2.5, s * 27.5 + 2.5, cy - 13, cy + 9.5, 30.0, cz + 2)} | cut({cylx(12.9, 49, (0, cy, cz))}) | cut({cylx(6.5, 70, (0, cy, cz))})", "cradle"))   # end cheeks
        I.append((bx(s * 31 - 2, s * 31 + 2, -13, -9, 12, 28.6), "cradle"))                                                # back posts on the roof
        x0, x1 = sorted((s * 19.6, s * 22.4))
        I.append((bx(x0, x1, -66, YS - 2.5, 26.2, 28.6), "frame2")); I.append((bx(x0, x1, -66, -62, 12, 26.2), "frame2"))  # knife rails + front posts
    I.append((bx(-19, 19, YS + 0.3, YS + 2.5, KZ - 0.6, 28.6), "frame2"))                                                  # anvil behind the film
    return I
def knife(): return [(bx(-19, 19, -60, YS - 6, KZ, KZ + 1.0), "blade"), (bx(-4, 4, -72, -60, KZ - 1.5, KZ + 2.5), "gray")]
def knob():
    """knife servo lying on the roof in front of the hood; its crank pushes the knife bar"""
    return [(bx(-2, 2, -84, -72, KZ - 1.5, KZ + 2.5), "gray"), (cylx(1, 5, (1.5, -82.8, KZ + 1.5)), "steel"), (bx(2.3, 4.3, -84.3, -81.3, 20, KZ + 3), "gray")]
def kservo(): return [(bx(4.5, 32, -100, -76.8, 14, 26), "servo"), (cylx(3, 2.2, (3.4, -82.8, 20)), "steel")]
def cassette():
    return [(f"{cylx(12.5, 47, (0, 0, 0))}", "can"), (bx(-23.5, 23.5, -10.8 - 1.2, -10.8 + 1.2, -12.5, 0), "can"),                 # own frame: axis x, mouth down
            (cylx(5.5, 4, (-25.5, 0, 0)), "dark"), (cylx(4, 2.5, (24.7, 0, 0)), "dark")]
XD = 33.4                                      # 12-19 user: the servo part is a box of its own, docked to the side of the dark box
def case():
    """dark box shell: ends at the tank's side wall (x = 33); that wall itself is the docking face"""
    x0, x1, y0, y1, z0, z1 = BODY; x1 = 33.0
    return [(f"{bx(x0, x1, y0, y1, z0, z1)} | cut({bx(x0 + 2, x1 - 2, y0 + 2, y1 - 2, z0 + 2, z1 + 1)}) | cut({bx(-3.5, 3.5, y0 - 1, y0 + 3, KZ - 2, KZ + 3)})"
             f" | cut({bx(x0 - 1, x0 + 4, -80, -68, -101, -89)}) | cut({bx(30, 34, -130.5, -10.5, -104.5, 14.5)})", "shell")]
DBOX = (RY - 26.0, RY + 26.0, RZ - 26.0, RZ + 26.0)           # the drive box is small now: y0 y1 z0 z1
def dcase():
    y0, y1, z0, z1 = DBOX; x0, x1 = XD, BODY[1]
    return [(f"{bx(x0, x1, y0, y1, z0, z1)} | cut({bx(x0 + 1, x1 - 2, y0 + 2, y1 - 2, z0 + 2, z1 - 2)}) | cut({cylx(20, 6, (x0, RY, RZ))})", "shell")]
def dock():
    """a low ring on the tank wall centres the drive box, four magnet pairs hold it; one cable goes to the chemistry controller box"""
    return [(f"pipe(19.8, 18.6, 1.0, segs=64, axis=x) | move{P(33.5, RY, RZ)}", "gray"), (cyly(3, 10, (62, DBOX[1] + 3, RZ + 14)), "dark")] + [(cylx(4, 2, (XD + 2.0, y, z)), "steel") for y, z in MAGS]
def hood():
    x0, x1, y0, y1 = BODY[:4]
    return [(f"{bx(x0, 36, -69, y1, 14, HOOD_Z)} | cut({bx(x0 + 2, 34, -67, y1 - 2, 13, HOOD_Z - 2)}) | cut({bx(-4.6, 4.6, -70, -66, KZ - 2.2, KZ + 3.2)})", "dark_glass")]
def inside(): return []                        # no board, pump, valve or heater here any more: the chemistry controller box is the only brain
def supply():
    """beside the box: warm water tub with four bottles, fresh water jug, waste jug"""
    I = [(f"{bx(-150, -44, -133, -8, -107, -25)} | cut({bx(-148, -46, -131, -10, -105, -24)})", "tray"), (bx(-148, -46, -131, -10, -105, -45), "tank_water")]
    for (x, y), m in zip(((-123, -100), (-71, -100), (-123, -41), (-71, -41)), ("c_dev", "c_bl", "c_fix", "c_stab")):
        I.append((cylz(22, 105, (x, y, -50.5)), m)); I.append((cylz(8, 10, (x, y, 7)), "gray"))
    I.append((cylz(36, 120, (-196, -100, -47)), "c_water")); I.append((cylz(36, 120, (-196, -41, -47)), "waste_glass"))
    return I
MAGS = [(RY - 19.0, RZ - 19.0), (RY - 19.0, RZ + 19.0), (RY + 19.0, RZ - 19.0), (RY + 19.0, RZ + 19.0)]      # magnetic lock: four pairs in the corners of the docking face (y, z)
def servo():
    """reel servo, coaxial with the reel: its output carries the outer magnet rotor directly (no gears, no knob)"""
    return [(bx(44, 71.5, RY - 6, RY + 17.2, RZ - 6, RZ + 6), "servo"), (cylx(3, 5, (41.5, RY, RZ)), "steel"),
            (bx(XD + 1.05, 60, RY + 17.3, RY + 20, RZ - 8, RZ + 8), "gray")]
def tank_mags(): return [(cylx(4, 2, (32.0, y, z)), "steel") for y, z in MAGS]
def liquid():
    return [(bx(-30, 30, M3.T_Y0 + 3, M3.T_Y1 - 3, M3.T_Z0 + 3, RZ), "liquid")]

def export():
    G = {}; g = lambda n, it: G.__setitem__(n, K.export_group(n, it))
    g("tank", tank() + tank_mags()); g("top", top() + seat() + kservo()); g("drive", servo() + dock()); g("case", case()); g("dcase", dcase()); g("hood", hood())
    g("knife", knife() + knob()); g("cassette", cassette()); g("supply", supply()); g("liquid", liquid())
    g("hub", [(e + RP, m) for e, m in LB.hub()]); g("flangeF", [(e + RP, m) for e, m in LB.flange(-1)]); g("flangeB", [(e + RP, m) for e, m in LB.flange(1)])
    out = lambda e: "-36." in e.split("at=")[1] or "-40.5" in e.split("at=")[1]
    g("rotor", [(e + RP, m) for e, m in M3.motor3() if not out(e)]); g("rotorOut", [(e + RP, m) for e, m in M3.motor3() if out(e)])
    meta = dict(YS=YS, ZS=ZS, RY=RY, RZ=RZ, R_M=LB.R_OUT, R0=LB.R0, PITCH=LB.PITCH, FILM_L=LB.FILM_L, B_M=B_M, CAN=CAN, LIP_Z=LIP_Z, KZ=KZ, NIP_Z=M3.NIP_Z, BODY=BODY, HOOD_Z=HOOD_Z,
                SIZE=[BODY[1] - BODY[0], BODY[3] - BODY[2], HOOD_Z - BODY[4]], XD=XD, W_DARK=33.0 - BODY[0], W_DRIVE=BODY[1] - XD, DBOX=DBOX)
    K.write(G, meta); print("box size mm", meta["SIZE"])

def check():
    cy, cz = CAN; sol = []; grp = {}
    def add(tag, items):
        grp[tag] = []
        for i, (e, m) in enumerate(items): sol.append(f"{tag}{i} = {e}"); grp[tag].append(f"{tag}{i}")
    add("tk", tank() + top() + kservo()); add("ti", []); add("se", seat()); add("kn", knife() + knob()); add("ca", [(e + f" | move{P(0, cy, cz)}", m) for e, m in cassette()])
    add("mo", servo()); add("in", inside()); add("cs", case()); add("dc", dcase()); add("dk", dock()); add("hd", hood())
    def cutpos(): return [(e + " | move(0, 6.2, 0)", m) for e, m in knife() + knob()]
    add("kc", cutpos())
    pr = [(a, b) for x, y in (("se", "tk"), ("se", "kn"), ("se", "kc"), ("se", "ca"), ("kn", "tk"), ("kc", "tk"), ("kc", "ca"), ("ca", "tk"), ("in", "tk"), ("in", "mo"), ("in", "ti"), ("mo", "tk"),
                              ("dc", "in"), ("dc", "mo"), ("dc", "tk"), ("dc", "cs"), ("dk", "tk"), ("dk", "in"), ("dk", "mo"), ("dc", "hd"), ("cs", "tk"), ("hd", "se"), ("hd", "ca"), ("hd", "kn"), ("hd", "tk"), ("cs", "kn"), ("hd", "cs")) for a in grp[x] for b in grp[y]]
    pr += [(a, b) for i, a in enumerate(grp["se"]) for b in grp["se"][i + 1:]] + [(a, b) for i, a in enumerate(grp["in"]) for b in grp["in"][i + 1:]]
    rows = K.clearances(sol, "c_check", pr); hit = [r for r in rows if r[2] != "CLEAR"]
    print(len(rows), "queries; not clear:", len(hit))
    for r in hit: print("  ", r[0], r[1], r[2])

if __name__ == "__main__":
    check() if len(sys.argv) > 1 and sys.argv[1] == "check" else export()
