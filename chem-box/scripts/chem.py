"""Chemistry controller (12-19 user correction: "a small box with many tubes and wires coming out of it that controls the chemistry", not a bath).
The box holds screen + knob, dosing pump, selector valve and the control board.  Out of it: a row of 7 tube connectors (4 chemicals, fresh water,
waste, to the dark box) and 3 leads (heater, temperature probe, small submersible circulation pump).  Bottles and basin are the user's own;
they are drawn only as surroundings.  Frame: x right, y back (front = y 0), z up, floor z = 0.
  python scripts/chem.py          -> web/geometry.json
  python scripts/chem.py check    -> clearance check"""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, "D:/RollDock_V3/variants/C_darkbox/scripts")
import machine_v3 as M3
from labkit import Kit, P, bx, cylx, cyly, cylz

OUT = os.path.join(os.path.dirname(HERE), "web"); K = Kit(OUT, M3.C)
BOX = (100.0, 220.0, 0.0, 80.0, 0.0, 70.0)
PORTS = [(115.0 + 15 * i, 66.0, 70.0) for i in range(7)]            # tube connectors on top, at the back edge
PMAT = ("c_dev", "c_bl", "c_fix", "c_stab", "c_water", "waste", "arrow")
LEADS = [(220.0, 20.0 + 20 * i, 30.0) for i in range(3)]            # cable outlets on the right side: heater, probe, circulation pump
OY = 130.0; N, PITCH, BR, BH = 4, 80.0, 36.0, 170.0
BXs = [45.0 + PITCH * i for i in range(N)]; BY = OY + 48.0; BZ = 6.0
HEAT = (18.0, OY + 82.0); PROBE = (318.0, OY + 82.0); CPUMP = (318.0, OY + 11.0)

def box():
    x0, x1, y0, y1, z0, z1 = BOX
    sh = f"{bx(x0, x1, y0, y1, z0, z1)} | cut({bx(x0 + 2, x1 - 2, y0 + 2, y1 - 2, z0 + 2, z1 - 2)}) | cut({bx(112, 172, -1, 3, 24, 60)}) | cut({cyly(4, 6, (196, 1, 42))})"
    for x, y, z in PORTS: sh += f" | cut({cylz(3.2, 6, (x, y, z - 1))})"
    for x, y, z in LEADS: sh += f" | cut({cylx(4.2, 6, (x - 1, y, z))})"
    return [(sh, "shell")]
def inside():
    I = [(bx(113, 171, 0.3, 2.0, 25, 59), "screen"), (cyly(9, 8, (196, -4.6, 42)), "arrow"), (cyly(3, 8, (196, 3, 42)), "steel"),
         (bx(106, 146, 30, 62, 4, 40), "pumps"), (cylz(17, 30, (176, 46, 19)), "carousel"), (bx(160, 192, 30, 62, 36, 50), "servo"),     # dosing pump, selector valve + its servo
         (bx(104, 216, 6, 9, 4, 64), "pcb")]
    for (x, y, z), m in zip(PORTS, PMAT): I.append((cylz(3, 16, (x, y, z + 3)), m))
    for x, y, z in LEADS: I.append((cylx(4, 8, (x + 1, y, z)), "dark"))
    return I
def ends():
    """the three things at the far end of the leads, standing in the user's basin"""
    return [(cylz(6, 130, (HEAT[0], HEAT[1], 75)), "heater"), (cylz(2.5, 90, (PROBE[0], PROBE[1], 95)), "sensor"),
            (bx(CPUMP[0] - 7, CPUMP[0] + 7, CPUMP[1] - 7, CPUMP[1] + 7, 6, 32), "pumps"), (cylx(3, 8, (CPUMP[0] - 10, CPUMP[1], 20)), "gray")]
def around():
    """NOT part of the device: the user's basin, bottles and jugs"""
    I = [(f"{bx(0, 330, OY, OY + 96, 0, 160)} | cut({bx(3, 327, OY + 3, OY + 93, 3, 161)})", "tray"), (bx(3.3, 326.7, OY + 3.3, OY + 92.7, 3.3, 130), "tank_water")]
    for x, m in zip(BXs, PMAT): I.append((cylz(BR, BH, (x, BY, BZ + BH / 2)), m)); I.append((cylz(14, 14, (x, BY, BZ + BH + 7)), "gray"))
    I.append((cylz(40, 150, (385, OY + 50, 75)), "c_water")); I.append((cylz(40, 150, (385, 45, 75)), "waste_glass"))
    return I

def export():
    G = {}; g = lambda n, it: G.__setitem__(n, K.export_group(n, it))
    g("box", box()); g("inside", inside()); g("ends", ends()); g("around", around())
    K.write(G, dict(BOX=BOX, PORTS=PORTS, LEADS=LEADS, BX=BXs, BY=BY, CAP_Z=BZ + BH + 14, HEAT=HEAT, PROBE=PROBE, CPUMP=CPUMP, OY=OY,
                    SIZE=[BOX[1] - BOX[0], BOX[3] - BOX[2], BOX[5] - BOX[4]]))
def check():
    sol = []; grp = {}
    def add(tag, items):
        grp[tag] = []
        for i, (e, m) in enumerate(items): sol.append(f"{tag}{i} = {e}"); grp[tag].append(f"{tag}{i}")
    add("bx", box()); add("in", inside()); add("en", ends()); add("ar", around())
    pr = [(a, b) for x, y in (("bx", "in"), ("en", "ar"), ("bx", "ar")) for a in grp[x] for b in grp[y]] + [(a, b) for i, a in enumerate(grp["in"]) for b in grp["in"][i + 1:]]
    rows = K.clearances(sol, "chem_check", pr); hit = [r for r in rows if r[2] == "INTERSECTING"]
    print(len(rows), "queries; intersecting:", len(hit))
    for r in hit: print("  ", r[0], r[1])
if __name__ == "__main__":
    check() if len(sys.argv) > 1 and sys.argv[1] == "check" else export()
