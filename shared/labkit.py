"""Small helpers shared by stand-alone sculta models: run sculta, STL -> base64 float32, export groups to geometry.json,
named solids and pairwise clearance checks.  (machine_v2.py has its own older copies; not touched.)"""
import os, re, json, base64, struct, subprocess
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCULTA = ["node", os.path.join("D:/RollDock_V3", "node_modules", "sculta-3d", "bin", "sculta.mjs")]

def f(v): return f"{v:.3f}".rstrip("0").rstrip(".") if isinstance(v, float) else str(v)
def P(*v): return "(" + ", ".join(f(float(x)) for x in v) + ")"
def box(sx, sy, sz, at): return f"box({f(float(sx))}, {f(float(sy))}, {f(float(sz))}, at={P(*at)})"
def bx(x0, x1, y0, y1, z0, z1): return box(x1 - x0, y1 - y0, z1 - z0, ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))
def cyl(r, h, at, axis="z", segs=64): return f"cyl({f(float(r))}, {f(float(h))}, axis={axis}, segs={segs}, at={P(*at)})"
def cylx(r, h, at, segs=64): return cyl(r, h, at, "x", segs)
def cyly(r, h, at, segs=64): return cyl(r, h, at, "y", segs)
def cylz(r, h, at, segs=64): return cyl(r, h, at, "z", segs)
def mv(e, dx, dy, dz): return f"{e} | move{P(dx, dy, dz)}"
def cut(e, *cs): return e + "".join(f" | cut({c})" for c in cs)
def union(*es): return "union([" + ", ".join(es) + "])"
def rotx(e, deg, py=0.0, pz=0.0): return f"{e} | move{P(0, -py, -pz)} | rot({deg:.3f}, 0, 0) | move{P(0, py, pz)}"
def roty(e, deg, px=0.0, pz=0.0): return f"{e} | move{P(-px, 0, -pz)} | rot(0, {deg:.3f}, 0) | move{P(px, 0, pz)}"
def rotz(e, deg, px=0.0, py=0.0): return f"{e} | move{P(-px, -py, 0)} | rot(0, 0, {deg:.3f}) | move{P(px, py, 0)}"

class Kit:
    def __init__(self, out, colors):
        self.out = out; self.tmp = os.path.join(out, "sculta"); os.makedirs(self.tmp, exist_ok=True); self.C = colors

    def mat(self, k):
        col, extra = self.C[k]; return f'mat("{k}", color={P(*col)}, {extra})'

    def run(self, text, tag, stl=None, scene=True):
        p = os.path.join(self.tmp, tag + ".sculta"); open(p, "w", encoding="utf-8").write(text)
        cmd = SCULTA + ["eval"] + (["--scene"] if scene else []) + ["--unit", "mm"] + (["--out", stl] if stl else []) + [p]
        r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, encoding="utf-8", errors="replace")
        if r.returncode != 0 or (stl and not os.path.exists(stl)): raise SystemExit(f"{tag}: {r.stdout[-1500:]} {r.stderr[-1500:]}")
        return r.stdout

    @staticmethod
    def stl_b64(path):
        b = open(path, "rb").read(); n = struct.unpack("<I", b[80:84])[0]; assert len(b) == 84 + 50 * n, path
        v = np.frombuffer(b[84:], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))["v"].astype("<f4")
        return base64.b64encode(v.reshape(-1).tobytes()).decode(), n, v.reshape(-1, 3).min(0).round(2).tolist(), v.reshape(-1, 3).max(0).round(2).tolist()

    def export_group(self, name, items):
        by = {}
        for e, m in items: by.setdefault(m, []).append(e)
        out = []
        for m, es in by.items():
            stl = os.path.join(self.tmp, f"{name}__{m}.stl")
            if os.path.exists(stl): os.remove(stl)
            self.run('units("mm")\n' + "\n".join(f"p{i:03d} = {e} | {self.mat(m)}" for i, e in enumerate(es)) + "\n", f"{name}__{m}", stl)
            b64, n, lo, hi = self.stl_b64(stl); col, extra = self.C[m]
            a = re.search(r"alpha=([0-9.]+)", extra); me = re.search(r"metallic=([0-9.]+)", extra)
            out.append(dict(mat=m, color=col, alpha=float(a.group(1)) if a else 1.0, emissive="emissive" in extra, metal=float(me.group(1)) if me else 0.1, tris=n, lo=lo, hi=hi, b64=b64))
        print(name, len(out), "materials", sum(o["tris"] for o in out), "tris", flush=True)
        return out

    def write(self, groups, meta):
        p = os.path.join(self.out, "geometry.json"); json.dump(dict(meta=meta, groups=groups), open(p, "w"))
        print("geometry.json", round(os.path.getsize(p) / 1e6, 2), "MB", len(groups), "groups")

    @staticmethod
    def solid(name, items, post=""):
        es = [e for e, m in items]
        return f"{name} = " + (es[0] if len(es) == 1 else "union([" + ", ".join(es) + "])") + post

    def clearances(self, solids, tag, pairs=None):
        """solids: list of 'name = expr' lines.  Returns rows (a, b, status, min_dist)"""
        names = [s.split(" = ")[0] for s in solids]
        if pairs is None: pairs = [(a, b) for i, a in enumerate(names) for b in names[i + 1:]]
        out = self.run('units("mm")\n' + "\n".join(solids) + "\n" + "\n".join(f"clearance({a}, {b})" for a, b in pairs) + "\n", tag)
        rows = []
        for l in out.splitlines():
            if l.startswith("query: clearance("):
                a, b = [x.strip() for x in l.split("clearance(")[1].split(")")[0].split(",")]
                st = l.split("):")[1].strip().split()[0]
                md = float(l.split("min_dist=")[1].split()[0].rstrip(",)")) if "min_dist=" in l else None
                rows.append((a, b, st, md))
        assert len(rows) == len(pairs), (len(rows), len(pairs))
        return rows
