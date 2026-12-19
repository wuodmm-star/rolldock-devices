"""Hand-held leader retriever, version B (12-20 user: "b" = a small copy of the lab machine: put the cassette in, press the button).
Sequence of the lab machine (Noritsu SB-3, working principle only, own geometry): lower tongue in -> spool turned backwards until the film
end snaps over the tongue (sensed) -> upper tongue in -> both tongues out together with the leader between them.
Frame: x = cassette axis, cassette centre at the origin, mouth pointing to -y, film line z = ZF; the body lies behind the mouth (-y).
Three Feetech SCS0009: A pushes the lower tongue, B the upper tongue (rack and 20-tooth pinion, 62 mm), C turns the spool.
Tongues = two 0.10 x 12.7 x 100 mm feeler-gauge blades, used as sold, driven by a pin in their own hole.
  python scripts/h_print.py           -> print/h1/*.stl, parts.json, web/print.json
  python scripts/h_print.py check     -> clearance check"""
import os, sys, math, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, "D:/RollDock_V3/variants/C_darkbox/scripts")
import machine_v3 as M3
from labkit import Kit, P, bx, box, cylx, cyly, cylz
from c_print import read_stl, mesh_report, U, C

ROOT = os.path.dirname(HERE)
OUT = os.path.join(ROOT, "print", "h1"); os.makedirs(OUT, exist_ok=True)
WEB = os.path.join(ROOT, "web")
K = Kit(OUT, M3.C)
ZF = -10.8
PY, PX = -85.0, 18.5                           # pinion axes: A at (-PX, PY), B at (+PX, PY)
STROKE = 62.0
PIN_L, PIN_U = -130.0, -136.0                  # drive pins at rest (the upper blade sits 6 mm further back, so the two pins never meet)
Z_FLOOR = -20.2; Z_TOP = 5.2                   # tray floor top, tray wall top (the deck lies on it)
SV_Z = 1.4                                     # top face of servos A and B (shaft pointing down)
C_TOP = 34.5                                   # top face of servo C (shaft pointing to -x, on the cassette axis)

def rack(side, y0, y1, z0, z1):
    """rack teeth module 1 on the face x = side * 7 of a carriage, pitch line 1.25 outside the face"""
    m = 1.0; p = math.pi * m; t20 = math.tan(math.radians(20)); pts = [(7.0 - 0.3, y0)]
    n = int((y1 - y0) / p); ya = y0 + ((y1 - y0) - n * p) / 2
    for k in range(n):
        yc = ya + (k + 0.5) * p; hr, ht = p / 4 + 1.25 * t20, p / 4 - 1.0 * t20
        pts += [(7.0, yc - hr), (9.25, yc - ht), (9.25, yc + ht), (7.0, yc + hr)]
    pts.append((7.0 - 0.3, y1))
    return "extrude2d([" + ", ".join(f"({side * x:.3f}, {y:.3f})" for x, y in (pts if side > 0 else pts[::-1])) + f"], {z0:.3f}, {z1:.3f})"

def tray():
    I = [bx(-33, 33, -158, -14, -22, Z_FLOOR), bx(-33, 62, -24, 14, -22, Z_FLOOR),                        # floor, floor under the cassette and servo C
         bx(-33, -31, -158, -14, -22, Z_TOP), bx(31, 33, -158, -24, -22, Z_TOP), bx(-33, 33, -158, -156, -22, Z_TOP), bx(-33, 33, -16, -14, -22, Z_TOP),
         bx(7.2, 11.5, -154, -16.2, Z_FLOOR - 0.2, -12.6), bx(-11.5, -9.5, -154, -99, Z_FLOOR - 0.2, -12.6), bx(-11.5, -9.5, -71, -16.2, Z_FLOOR - 0.2, -12.6),
         bx(18.6, 21, -30, -18, Z_FLOOR - 0.2, -9.1), bx(-21, -18.6, -30, -18, Z_FLOOR - 0.2, -9.1),      # two posts beside the film carry the front of the top plate   # rails: guide the lower carriage, carry the plates
         bx(-23.5, 23.5, -14.2, -3, Z_FLOOR - 0.2, -12.2),                                                # the cassette mouth lies on this ledge
         bx(-26.5, -23.7, -10, 10, Z_FLOOR - 0.2, 8), bx(24.2, 26.2, -13.8, 14, Z_FLOOR - 0.2, 14),       # left cheek (open slot), right cheek (hole for the spool end)
         bx(60, 62, -24, 14, -22, 8.2), bx(26, 62, 12, 14, -22, 8.2), bx(33.2, 62, -24, -22.3, -22, 8.2), bx(31, 33.2, -24, -22.3, -22, Z_TOP),  # walls round servo C
         bx(45.2, 58, -16, 4, Z_FLOOR - 0.2, -6.15)]                                                      # servo C lies on this block
    for y0, y1 in ((5.9, 10.9), (-22.1, -17.5)):
        for xa in (C_TOP + 6.8 - 1.8, C_TOP + 6.8 + 1.8): I.append(bx(xa, xa + 1.6, y0, y1, Z_FLOOR - 0.2, 6))     # ear slots of servo C
    for sx in (-1, 1):
        for y0, y1 in ((-156.2, -151), (-21, -15.8)):
            x0, x1 = sorted((sx * 31.2, sx * 26)); I.append(bx(x0, x1, y0, y1, Z_FLOOR - 0.2, Z_TOP))      # corner posts with the peg holes of the deck
    cuts = [bx(-18.5, 18.5, -16.1, -13.9, -11.3, -9.0),                                                         # slit for the two tongues
            cylx(4.5, 4, (-25.1, 0, 0)), bx(-27, -23, -4.5, 4.5, 0, 9), cylx(6.5, 3, (25.2, 0, 0)),
            bx(26.5, 30.8, -16.1, -13.9, 0, Z_TOP + 0.1)]                                                 # cable of servo C
    cuts += [cylz(2.1, 3.4, (sx * 28.6, y, Z_TOP - 1.5)) for sx in (-1, 1) for y in (-153.6, -18.4)]
    return C(U(*I), *cuts)

SLOT = bx(-2.6, 2.6, -140, -63, -30, 30)
def plate_bottom():
    I = [bx(-11.5, 11.5, -154, -16.2, -12.6, -11.1)]                                                      # in front of y = -45 there is no side ridge: the 35 mm film lies there
    for s in (-1, 1):
        x0, x1 = sorted((s * 6.65, s * 11.5)); I.append(bx(x0, x1, -154, -45, -11.3, -10.6))
    return C(U(*I), SLOT)
def plate_mid():
    I = [bx(-11.5, 11.5, -154, -45, -10.6, -9.6)]
    for s in (-1, 1):
        x0, x1 = sorted((s * 6.65, s * 11.5)); I.append(bx(x0, x1, -154, -45, -9.8, -9.1))
    return C(U(*I), SLOT)
def plate_top():
    I = [bx(-11.5, 11.5, -154, -16.2, -9.1, -7.6), bx(-9.2, -7.2, -154, -16.2, -7.8, -1.5), bx(9.5, 11.5, -154, -100, -7.8, -1.5), bx(9.5, 11.5, -70, -16.2, -7.8, -1.5),
         bx(-21, 21, -30, -18, -9.1, -7.6)]
    return C(U(*I), SLOT)
def carriage_low(dy=0.0):
    e = U(bx(-7, 7, -154, -80, -20.0, -12.9), rack(-1, -154, -80, -20.0, -12.9), cylz(2.2, 3.1, (0, PIN_L, -11.55)))
    return e + (f" | move{P(0, dy, 0)}" if dy else "")
def carriage_up(dy=0.0):
    e = U(bx(-7, 7, -154, -80, -7.4, -1.6), rack(1, -154, -80, -7.4, -1.6), cylz(2.2, 3.0, (0, PIN_U, -8.7)))
    return e + (f" | move{P(0, dy, 0)}" if dy else "")
def pinion_a():
    return C(U(f"gear(20, module=1, h=6.6, bore=0) | move{P(-PX, PY, -16.5)}", cylz(6.0, 11.5, (-PX, PY, -7.55))), cylz(1.3, 30, (-PX, PY, -10)))
def pinion_b():
    return C(f"gear(20, module=1, h=5.3, bore=0) | move{P(PX, PY, -4.55)}", cylz(1.3, 30, (PX, PY, -5)))
def deck():
    I = [bx(-33, 33, -158, -14, Z_TOP, 8.2), bx(-2, 2, -154, -17, -1.4, Z_TOP + 0.2), bx(-9.2, -7.2, -154, -17, -1.4, Z_TOP + 0.2)]      # the two ribs keep the upper carriage and the plates down
    I += [cylz(1.9, 3.0, (sx * 28.6, y, Z_TOP - 1.3)) for sx in (-1, 1) for y in (-153.6, -18.4)]
    cuts = []
    for sx in (-1, 1):
        cuts.append(bx(sx * PX - 6.3, sx * PX + 6.3, PY - 17.6, PY + 6.0, 4, 9))                          # the servo body hangs through, its ears lie on the deck
        cuts += [cylz(0.8, 5, (sx * PX, PY + 8.4, 6.7)), cylz(0.8, 5, (sx * PX, PY - 19.6, 6.7))]          # for 2 mm self-tapping screws
    return C(U(*I), *cuts)
def lid():
    outer = C(bx(-35.2, 35.2, -160.2, -14, 2.0, 29), bx(-31, 31, -156, -16, 1, 27.2), bx(-33.2, 33.2, -158.2, -13, 1, 8.3),
              bx(33, 36, -24.5, -13, 1, 8.3), bx(-36, 36, -16.2, -13, 1, 8.25))                             # no skirt in front (cassette) and beside servo C
    return C(outer, bx(-5.5, 5.5, -161, -155, 8.2, 14.0), cylz(6.3, 4, (0, -125, 28)))                      # USB-C at the back, 12 mm push button on top
def arm_cover():
    return U(bx(35.6, 64, -24, 16, 8.2, 10.0), bx(46, 58, -12, 2, 6.25, 8.3), bx(62.2, 64, -24, 16, 4, 8.3), bx(40, 64, 14.2, 16, 4, 8.3))      # two skirts outside the walls locate it
def key():
    return C(U(cylx(8.0, 2.5, (29.75, 0, 0)), cylx(3.4, 4.6, (26.3, 0, 0))), box(4.0, 1.8, 9, (25.4, 0, 0)), cylx(1.3, 10, (28, 0, 0)))

SERVO = U(bx(-6.05, 6.05, -14.5, 10.7, -5.8, 17.4), bx(-6.05, 6.05, -7.7, -6.1, -10.65, 21.85), cyly(2.0, 3.2, (0, -16.1, 0)))
def servo_ab(sx): return SERVO + f" | rot(90, 0, 0) | move{P(sx * PX, PY, SV_Z + 14.5)}"
def servo_c(): return SERVO + f" | rot(0, 0, -90) | rot(-90, 0, 0) | rot(180, 0, 0) | move{P(C_TOP + 14.5, 0, 0)}"
def cassette(): return U(cylx(12.5, 47, (0, 0, 0)), bx(-23.5, 23.5, -12.5, 0, ZF - 1.2, ZF + 1.2), cylx(5.5, 4, (25.5, 0, 0)), cylx(4, 2.5, (-24.7, 0, 0)))
def blade_low(dy=0.0): return f"box(12.7, 100, 0.1, at=(0, {-86 + dy}, -11.05))"
def blade_up(dy=0.0): return f"box(12.7, 100, 0.1, at=(0, {-92 + dy}, -9.55))"
def board(): return bx(-11.3, 11.3, -155.5, -137.5, 8.4, 12.5)
def button(): return U(cylz(6.0, 16, (0, -125, 21)), cylz(7.5, 2, (0, -125, 30)))

PARTS = [
    ("01_tray",          "底壳（片盒架、舵机位、导轨都在上面）", tray(),          "",               1, "底朝下打"),
    ("02_plate_bottom",  "舌头导板 下层",                         plate_bottom(),  "",               1, "平着打，0.12 层高"),
    ("03_plate_mid",     "舌头导板 中层",                         plate_mid(),     "",               1, "平着打，0.12 层高"),
    ("04_plate_top",     "舌头导板 上层",                         plate_top(),     "",               1, "平着打，0.12 层高"),
    ("05_carriage_low",  "下舌头滑块",                            carriage_low(),  "",               1, "小柱朝上"),
    ("06_carriage_up",   "上舌头滑块",                            carriage_up(),   "rot(180, 0, 0)", 1, "小柱朝上（倒着打）"),
    ("07_pinion_a",      "下舌头的齿轮（带长轴）",                pinion_a(),      "",               1, "齿轮朝下"),
    ("08_pinion_b",      "上舌头的齿轮",                          pinion_b(),      "",               1, "平着打"),
    ("09_deck",          "舵机板（两只舵机拧在上面）",            deck(),          "rot(180, 0, 0)", 1, "倒着打"),
    ("10_lid",           "上盖",                                  lid(),           "rot(180, 0, 0)", 1, "倒着打"),
    ("11_arm_cover",     "片轴舵机的小盖",                        arm_cover(),     "rot(180, 0, 0)", 1, "倒着打"),
    ("12_key",           "片轴拨叉（装在舵机上，插进片轴）",      key(),           "rot(0, 90, 0)",  1, "拨叉朝上"),
]
BOUGHT = [("servo_a", servo_ab(-1), "servo"), ("servo_b", servo_ab(1), "servo"), ("servo_c", servo_c(), "servo"), ("cassette", cassette(), "can"),
          ("blade_low", blade_low(), "steel"), ("blade_up", blade_up(), "steel"), ("board", board(), "pcb"), ("button", button(), "arrow")]

def export():
    parts = []; G = {}
    for name, title, expr, bed, n, note in PARTS:
        stl = os.path.join(OUT, name + ".stl")
        if os.path.exists(stl): os.remove(stl)
        laid = expr + (f" | {bed}" if bed else "") + " | align(z, min, 0) | align(x, center, 0) | align(y, center, 0)"
        K.run('units("mm")\npart = ' + laid + "\n", name, stl, scene=False)
        tri = read_stl(stl); lo, hi = tri.reshape(-1, 3).min(0), tri.reshape(-1, 3).max(0); bad, vol, foot = mesh_report(tri)
        parts.append(dict(name=name, title=title, n=n, note=note, size=[round(float(v), 1) for v in hi - lo], tris=len(tri), open_edges=bad, cm3=round(vol / 1000, 1), bed_cm2=round(foot / 100, 1)))
        print(f"{name:18s} {parts[-1]['size']}  {len(tri):6d} tris  open edges {bad}  {parts[-1]['cm3']:6.1f} cm3  on bed {parts[-1]['bed_cm2']:5.1f} cm2", flush=True)
        G[name] = K.export_group(name + "_asm", [(expr, "gray")]); G[name + "@bed"] = K.export_group(name + "_bed", [(laid, "gray")])
    for name, expr, col in BOUGHT: G["buy_" + name] = K.export_group("buy_" + name, [(expr, col)])
    json.dump(parts, open(os.path.join(OUT, "parts.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    meta = dict(parts=parts, PY=PY, PX=PX, STROKE=STROKE, SIZE=[97.2, 174.2, 51.0], plastic_cm3=round(sum(p["cm3"] * p["n"] for p in parts), 1))
    json.dump(dict(meta=meta, groups=G), open(os.path.join(WEB, "print.json"), "w"))
    print("print.json", round(os.path.getsize(os.path.join(WEB, "print.json")) / 1e6, 2), "MB;  plastic", meta["plastic_cm3"], "cm3")

def check():
    S = {n: e for n, _, e, *_ in PARTS}; S.update({n: e for n, e, _ in BOUGHT})
    S["low_in"] = carriage_low(STROKE); S["up_in"] = carriage_up(STROKE)
    names = list(S); N = {k: "s%02d" % i for i, k in enumerate(names)}; R = {v: k for k, v in N.items()}
    skip = {frozenset(p) for p in (("05_carriage_low", "07_pinion_a"), ("low_in", "07_pinion_a"), ("06_carriage_up", "08_pinion_b"), ("up_in", "08_pinion_b"),
                                   ("05_carriage_low", "low_in"), ("06_carriage_up", "up_in"), ("12_key", "cassette"), ("blade_low", "05_carriage_low"), ("blade_up", "06_carriage_up"),
                                   ("blade_low", "low_in"), ("blade_up", "up_in"), ("blade_up", "05_carriage_low"), ("blade_up", "low_in"), ("blade_low", "06_carriage_up"), ("blade_low", "up_in"))}
    pr = [(a, b) for i, a in enumerate(names) for b in names[i + 1:] if frozenset((a, b)) not in skip]
    rows = K.clearances([f"{N[k]} = {e}" for k, e in S.items()], "h_print_check", [(N[a], N[b]) for a, b in pr]); bad = 0
    for a, b, st, md in rows:
        if st != "CLEAR" or (md is not None and md < 0.15):
            bad += st == "INTERSECTING"; print(f"  {R[a]:18s} {R[b]:18s} {st:13s} {'' if md is None else round(md, 2)}")
    print(len(rows), "pairs checked;", bad, "intersecting")

if __name__ == "__main__":
    check() if len(sys.argv) > 1 and sys.argv[1] == "check" else export()
