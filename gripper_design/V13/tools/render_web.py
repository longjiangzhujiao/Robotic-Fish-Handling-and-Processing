"""Renders for the V13 web page: every printed part alone, the spring-pin module exploded, one pin unit, the whole tool exploded.
Output ../web/img/.   python render_web.py"""
import sys, os; HERE = os.path.dirname(os.path.abspath(__file__)); os.chdir(HERE); sys.path.insert(0, HERE)
import numpy as np, cadquery as cq, render_v5 as R, render_pretty as P
M = R.M; C = R.C; OUT = os.path.join(HERE, "..", "web", "img"); os.makedirs(OUT, exist_ok=True)
SZ = (1800, 1300)
def mesh(wp, off=(0, 0, 0)): return R.cq_mesh(wp, off)
def helix(p0, length, od=5.0, wire=0.6, coils=14, axis=0, seg=14, sides=6):
    """Tube swept along a helix starting at p0, running +axis for `length` (a compression spring)."""
    n = coils * seg + 1; t = np.linspace(0, 1, n); a = t * coils * 2 * np.pi; r = (od - wire) / 2
    c = np.c_[t * length, r * np.cos(a), r * np.sin(a)]; tan = np.gradient(c, axis=0); tan /= np.linalg.norm(tan, axis=1)[:, None]
    n1 = np.c_[np.zeros(n), np.cos(a), np.sin(a)]; n2 = np.cross(tan, n1); V = []; F = []
    for i in range(n):
        for k in range(sides):
            b = 2 * np.pi * k / sides; V.append(c[i] + wire / 2 * (np.cos(b) * n1[i] + np.sin(b) * n2[i]))
    for i in range(n - 1):
        for k in range(sides):
            p, q = i * sides + k, i * sides + (k + 1) % sides; F += [[p, q, p + sides], [q, q + sides, p + sides]]
    V = np.array(V); V = np.roll(V, axis, axis=1) if axis else V
    return V + np.array(p0), np.array(F)
def merge(ms):
    Vs, Fs, n = [], [], 0
    for V, F in ms: Vs.append(V); Fs.append(F + n); n += len(V)
    return np.vstack(Vs), np.vstack(Fs)

z0 = M.BAY_Z[0]; zc = z0 + M.BAY_H / 2; XR = M.ARM_IN - M.FIN_T
mod = M.bay_module("springpins", z0, -1); cov = M.bay_module("cover", M.BAY_Z[1], -1)
def springs(dx=0.0, length=None):
    L = length or (M.SP_CH - M.SP_HEAD_H)      # spring sits between the screw head and the rear cover
    return merge([helix((XR - M.SP_CH + dx, y, z), L) for (y, z) in M.sp_points(zc)])

# 1 single parts
P.render([(mesh(M.finger(-1)), C["finger"], 1)], f"{OUT}/part_finger.png", az=-60, el=18, size=(1500, 1700), zoom=0.95)
P.render([(mesh(M.finger(-1)), C["finger"], 1)], f"{OUT}/part_finger_back.png", az=120, el=18, size=(1500, 1700), zoom=0.95)
P.render([(mesh(M.adapter_plate()), C["adapter"], 1)], f"{OUT}/part_adapter.png", az=-35, el=35, size=SZ, zoom=1.2)
P.render([(mesh(M.adapter_plate()), C["adapter"], 1)], f"{OUT}/part_adapter_below.png", az=-35, el=-35, size=SZ, zoom=1.2, ground=False)
P.render([(mesh(mod["spfront"]), C["housing"], 1)], f"{OUT}/part_guide_plate.png", az=-60, el=20, size=SZ, zoom=0.8)
P.render([(mesh(mod["spbody"]), C["housing"], 1)], f"{OUT}/part_spring_body.png", az=-60, el=20, size=SZ, zoom=0.8)
P.render([(mesh(mod["spcover"]), C["plate"], 1)], f"{OUT}/part_rear_cover.png", az=-60, el=20, size=SZ, zoom=0.8)
P.render([(mesh(cov["cover"]), C["plate"], 1)], f"{OUT}/part_bay_cover.png", az=120, el=20, size=SZ, zoom=0.8)
P.render([(mesh(M.gripper_body()), C["body"], 1), (mesh(M.finger_plate(-1), (-M.GAP_OPEN / 2, 0, 0)), C["plate"], 1), (mesh(M.finger_plate(1), (M.GAP_OPEN / 2, 0, 0)), C["plate"], 1)],
         f"{OUT}/part_smc_body.png", az=-35, el=25, size=SZ, zoom=1.2)

# 2 one pin unit, exploded along the pin axis: cap | screw | spring
pt = [(0.0, 0.0)]
scr = cq.Workplane("YZ").circle(M.SP_D / 2).extrude(M.SP_LEN).union(cq.Workplane("YZ").circle(M.SP_HEAD_D / 2).extrude(-M.SP_HEAD_H))
cap = cq.Workplane("XY").sphere(2.6).union(cq.Workplane("YZ").circle(2.3).extrude(-6)).translate((M.SP_LEN + 14, 0, 0))
P.render([(mesh(scr), C["pins"], 1), (mesh(cap), C["fit"], 1), (helix((-M.SP_HEAD_H - 14 - 58, 0, 0), 58.0, coils=16), C["brake"], 1)], f"{OUT}/pin_unit.png", az=-20, el=14, size=(2200, 700), zoom=2.6, ground=False)

# 3 spring-pin module exploded out of the left finger (seen from outside-behind): caps, guide plate, screws, springs, body, cover
it = [(mesh(M.finger(-1)), C["finger"], 1), (mesh(cov["cover"]), C["plate"], 1),
      (mesh(mod["pincaps"], (40, 0, 0)), C["fit"], 1), (mesh(mod["spfront"], (-45, 0, 0)), C["housing"], 1), (mesh(mod["pins"], (-105, 0, 0)), C["pins"], 1),
      (springs(-175), C["brake"], 1), (mesh(mod["spbody"], (-235, 0, 0)), C["housing"], 1), (mesh(mod["spcover"], (-300, 0, 0)), C["plate"], 1)]
P.render(it, f"{OUT}/module_exploded.png", az=150, el=16, size=(2400, 1300), zoom=1.45, ground=False)
P.render(it, f"{OUT}/module_exploded_front.png", az=-35, el=16, size=(2400, 1300), zoom=1.45, ground=False)

# 4 module assembled, cut open on the centre plane (the half in front of the plane removed): pins in their pockets, at rest and pushed back unevenly
BOX = cq.Workplane("XY").box(400, 200, M.BAY_H + 44, centered=(True, False, False)).translate((0, 0, z0 - 30))
def cut(wp): return wp.intersect(BOX)
def section(push):
    pts = [p for p in M.sp_points(zc) if p[0] >= -0.1]; items = [(mesh(cut(M.finger(-1))), C["finger"], 1), (mesh(cut(mod["spfront"])), C["housing"], 1), (mesh(cut(mod["spbody"])), C["body"], 1), (mesh(cut(mod["spcover"])), C["plate"], 1)]
    rows = sorted(set(round(p[1], 2) for p in M.sp_points(zc))); scr_, cap_, spr_ = [], [], []
    for (y, z) in pts:
        ps = push * (0.2 + 0.8 * np.sin((rows.index(round(z, 2)) + 0.5) / len(rows) * np.pi) ** 1.5)        # uneven push, like a round fish section
        scr_.append(R.cq_mesh(scr, (XR - ps, y, z))); cap_.append(R.cq_mesh(cq.Workplane("XY").sphere(2.6), (XR + M.SP_LEN - ps, y, z)))
        spr_.append(helix((XR - M.SP_CH, y, z), M.SP_CH - M.SP_HEAD_H - ps, coils=12))
    return items + [(merge(scr_), C["pins"], 1), (merge(cap_), C["fit"], 1), (merge(spr_), C["brake"], 1)]
P.render(section(0.0), f"{OUT}/module_section_rest.png", az=0, el=4, size=(2000, 1100), zoom=1.75, ground=False)
P.render(section(34.0), f"{OUT}/module_section_pushed.png", az=0, el=4, size=(2000, 1100), zoom=1.75, ground=False)

# 5 whole tool exploded: flange stub, adapter, SMC body, finger plates, fingers, modules
g = M.GAP_OPEN; it = [(mesh(M.flange_stub(), (0, 0, 90)), C["flange"], 1), (mesh(M.adapter_plate(), (0, 0, 45)), C["adapter"], 1), (mesh(M.gripper_body()), C["body"], 1)]
ft = M.fittings(); it += [(mesh(ft["fit"]), C["fit"], 1), (mesh(ft["tube"]), C["tube"], 1)]
for s in (-1, 1):
    it += [(mesh(M.finger_plate(s), (s * g / 2, 0, 0)), C["plate"], 1), (mesh(M.finger(s), (s * (g / 2 + 70), 0, -60)), C["finger"], 1)]
    for k, v in M.modules(s, "springpins").items():
        key = k[:-1]; col = {"cover": C["plate"], "spfront": C["housing"], "spbody": C["housing"], "spcover": C["plate"], "pins": C["pins"], "pincaps": C["fit"]}.get(key)
        if col is not None: it.append((mesh(v, (s * (g / 2 + 70 + (0 if key in ("pins", "pincaps", "spfront") else 75)), 0, -60)), col, 1))
P.render(it, f"{OUT}/tool_exploded.png", az=-32, el=16, size=(2400, 1500), zoom=1.3, ground=False)
print("DONE")
