"""V13 engineering drawings: four A1 sheets (third angle, orthographic views 1:2, visible edges only), projected from the CAD solids.
Sheet 1 spring-pin module (main), 2 suction module, 3 bare (covers), 4 combined spring pins + suction.
Each sheet: six views + isometric + functional dimensions + detail A (section of the lower-bay module) + detail B (module face) +
parts list + key positions + pneumatic circuit + title block.
    python drawing_v13.py              -> all four sheets into ../drawings/
    python drawing_v13.py springpins   -> one sheet (springpins | suction | rails | both)"""
import os, sys, math, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "cad"))
import cadquery as cq, model as M
from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape
from OCP.HLRAlgo import HLRAlgo_Projector
from OCP.gp import gp_Ax2, gp_Pnt, gp_Dir
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, Polygon, FancyBboxPatch

DRAW = os.path.join(HERE, "..", "drawings"); os.makedirs(DRAW, exist_ok=True)
BL = "#1257a8"; GAP = M.GAP_OPEN; S = 0.5
ORDER = ["springpins", "suction", "rails", "both"]
TITLE = {"springpins": "SPRING-PIN MODULE  (main configuration)", "suction": "SUCTION MODULE", "rails": "BARE  (covers only)", "both": "SPRING PINS + SUCTION  (combined module)"}
NPIN = len(M.sp_points(0)); NCB = len(M.cb_points(0)); NCUP = M.SC_COLS * M.SC_ROWS
XR = M.ARM_IN - M.FIN_T; W = M.BAY_W; H = M.BAY_H
fm = M.finger(-1).val().Volume() / 1000 * 1.27


def vols(kind): return {k: s.val().Volume() / 1000 for k, s in M.bay_module(kind, M.BAY_Z[0], -1).items()}
def mod_mass(kind, pin_g=1.1):
    v = vols(kind)
    if kind == "cover": return v["cover"] * 1.27
    if kind == "springpins": return (v["spfront"] + v["spbody"] + v["spcover"]) * 1.27 + NPIN * (pin_g + 0.45)
    if kind == "suction": return v["sucplate"] * 1.27 + NCUP * 4 + 5
    return (v["cbfront"] + v["spbody"] + v["spcover"]) * 1.27 + NCB * (pin_g + 0.45) + 2 * 4 + 5
MM = {k: mod_mass(k) for k in ("cover", "springpins", "suction", "combo")}
MM_SS = {k: mod_mass(k, 3.1) for k in ("springpins", "combo")}
def tool_mass(cfg): lo, up = M.CONFIGS[cfg]; return 1520 + 216 + 2 * (fm + MM[lo] + MM[up])


# ------------------------------------------------------------------ drawing helpers
def project(shape, vd, xd):
    algo = HLRBRep_Algo(); algo.Add(shape.wrapped); algo.Projector(HLRAlgo_Projector(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(*vd), gp_Dir(*xd)))); algo.Update(); algo.Hide()
    hs = HLRBRep_HLRToShape(algo); segs = []
    for c in (hs.VCompound(), hs.OutLineVCompound()):
        if c.IsNull(): continue
        for e in cq.Shape.cast(c).Edges():
            n = 2 if e.geomType() == "LINE" else 16
            try: segs.append(np.array([[*e.positionAt(t).toTuple()] for t in np.linspace(0, 1, n)])[:, :2])
            except Exception: pass
    return segs

def sheet():
    fig = plt.figure(figsize=(841 / 25.4, 594 / 25.4), dpi=120); ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 841); ax.set_ylim(0, 594); ax.set_aspect("equal"); ax.axis("off")
    ax.add_patch(Rectangle((10, 10), 821, 574, fill=False, lw=1.6)); ax.add_patch(Rectangle((5, 5), 831, 584, fill=False, lw=0.5)); return fig, ax

def title_block(ax, line1, line2, n):
    tx, ty = 621, 10; ax.add_patch(Rectangle((tx, ty), 210, 44, fill=False, lw=1.2))
    for y in (ty + 15, ty + 30): ax.plot([tx, tx + 210], [y, y], color="k", lw=0.6)
    ax.plot([tx + 120, tx + 120], [ty, ty + 30], color="k", lw=0.6)
    ax.text(tx + 4, ty + 37, line1, fontsize=12, weight="bold", va="center"); ax.text(tx + 4, ty + 22.5, line2, fontsize=9, va="center"); ax.text(tx + 124, ty + 22.5, "views 1:2, details as noted", fontsize=9, va="center")
    ax.text(tx + 4, ty + 7.5, f"finger gap {GAP:g} mm (open)  -  A1  -  sheet {n} of 4", fontsize=9, va="center"); ax.text(tx + 124, ty + 7.5, "2026-12-05   robot: FAIRINO FR5", fontsize=9, va="center")

def place(ax, shape, name, vd, xd, cx, cy, scale=S, lw=0.55):
    segs = project(shape, vd, xd); A = np.vstack(segs); c0 = (A.min(0) + A.max(0)) / 2; T = lambda p: np.array([cx, cy]) + scale * (np.asarray(p, float) - c0)
    for P in segs: Q = T(P); ax.plot(Q[:, 0], Q[:, 1], color="k", lw=lw, solid_capstyle="round")
    lo, hi = T(A.min(0)), T(A.max(0)); ax.text(lo[0], hi[1] + 5, name, fontsize=11, weight="bold", va="bottom"); print("  view", name, len(segs), flush=True); return T, A.min(0), A.max(0)

ARR = dict(arrowstyle="<|-|>", lw=0.6, color=BL, shrinkA=0, shrinkB=0, mutation_scale=7)
def dim_h(ax, T, x0, x1, y, txt=None, off=0, fs=8.5):
    a, b = T((x0, y)), T((x1, y)); yy = a[1] + off; ax.annotate("", (a[0], yy), (b[0], yy), arrowprops=ARR)
    for p in (a, b): ax.plot([p[0], p[0]], [p[1], yy + np.sign(off or 1) * 1.5], color=BL, lw=0.35)
    ax.text((a[0] + b[0]) / 2, yy + 0.8, txt or f"{abs(x1 - x0):g}", ha="center", va="bottom", fontsize=fs, color=BL)
def dim_v(ax, T, y0, y1, x, txt=None, off=0, fs=8.5):
    a, b = T((x, y0)), T((x, y1)); xx = a[0] + off; ax.annotate("", (xx, a[1]), (xx, b[1]), arrowprops=ARR)
    for p in (a, b): ax.plot([p[0], xx + np.sign(off or 1) * 1.5], [p[1], p[1]], color=BL, lw=0.35)
    ax.text(xx - 0.8, (a[1] + b[1]) / 2, txt or f"{abs(y1 - y0):g}", ha="right", va="center", rotation=90, fontsize=fs, color=BL)
def pdim_h(ax, p0, p1, txt, up=1, fs=8.5):      # dimension between two PAPER points on a horizontal line
    ax.annotate("", p0, p1, arrowprops=ARR); ax.text((p0[0] + p1[0]) / 2, p0[1] + 1.0 * up, txt, ha="center", va="bottom" if up > 0 else "top", fontsize=fs, color=BL)
def pdim_v(ax, p0, p1, txt, fs=8.5):
    ax.annotate("", p0, p1, arrowprops=ARR); ax.text(p0[0] - 1.0, (p0[1] + p1[1]) / 2, txt, ha="right", va="center", rotation=90, fontsize=fs, color=BL)

def circuit(ax, px0, py0, vacuum, ncup):
    ax.text(px0, py0 + 104, "PNEUMATIC CIRCUIT", fontsize=11, weight="bold")
    def box(x, y, w, h, t, fc="white"): ax.add_patch(FancyBboxPatch((px0 + x, py0 + y), w, h, boxstyle="round,pad=0.6", fc=fc, ec="k", lw=0.8)); ax.text(px0 + x + w / 2, py0 + y + h / 2, t, ha="center", va="center", fontsize=7.5)
    def line(pts, c): ax.plot([px0 + p[0] for p in pts], [py0 + p[1] for p in pts], color=c, lw=1.8)
    box(0, 40, 24, 18, "compressor\n0.7 MPa"); box(31, 40, 24, 18, "filter +\nregulator\n0.6 MPa"); box(66, 72, 28, 18, "5/2 valve\nFR5 DO0"); box(104, 72, 52, 18, "gripper MHL2-20D2Z\nports A, B (M5), 6 mm tube\n~89 N per finger", fc="#dbe9ff")
    line([(24, 49), (31, 49)], "k"); line([(55, 49), (60, 49), (60, 81), (66, 81)], "#1a80f0"); line([(94, 85), (104, 85)], "#1a80f0"); line([(94, 77), (104, 77)], "#1a80f0")
    if vacuum:
        box(66, 8, 28, 18, "vacuum ejector\n+ water trap\n3/2 valve, DO1"); box(104, 8, 52, 18, f"{ncup} suction cups dia {M.SC_D:g}\nabout -60 kPa\n4 mm tube, Y-split to both fingers", fc="#d6f2e6")
        line([(60, 49), (60, 17), (66, 17)], "#22a06b"); line([(94, 17), (104, 17)], "#22a06b")
        ax.text(px0, py0 - 4, "blue: gripper air.  green: vacuum line to the module barbs." + ("\nThe spring pins in the same module are passive (no air)." if ncup == 4 else ""), fontsize=8, va="top")
    else:
        ax.text(px0, py0 + 30, "Only the gripper needs air: one 5/2 valve.\nSpring pins and covers are passive\n(no brake line, no vacuum, nothing to cast).", fontsize=8.5, va="top")


# ------------------------------------------------------------------ detail A: section of the lower-bay module
def spring_pin(ax, D, k, y, push, horiz=True):
    """One sprung pin in section. Local coords: x along the pin, y across. push = how far it is pressed in."""
    def rect(x, yy, w, h, **kw): ax.add_patch(Rectangle(D(x, yy), k * w, k * h, **kw))
    rect(XR - M.SP_CH, y - M.SP_POCKET / 2, M.SP_CH, M.SP_POCKET, fc="white", ec="k", lw=0.5)
    rect(XR - 0.2, y - M.SP_D / 2 - 0.2, M.FIN_T + 0.4, M.SP_D + 0.4, fc="white", ec="k", lw=0.3)
    hx = XR - M.SP_HEAD_H - push
    rect(hx, y - M.SP_HEAD_D / 2, M.SP_HEAD_H, M.SP_HEAD_D, fc="0.5", ec="k", lw=0.6); rect(hx + M.SP_HEAD_H, y - M.SP_D / 2, M.SP_LEN, M.SP_D, fc="0.82", ec="k", lw=0.6)
    ax.add_patch(Circle(D(hx + M.SP_HEAD_H + M.SP_LEN, y), k * 2.6, fc="0.1", ec="k", lw=0.4))
    x0, x1 = XR - M.SP_CH, hx; n = 9; P = [D(x0 + (x1 - x0) * i / (2 * n), y + (M.SP_POCKET / 2 - 0.7) * (1 if i % 2 else -1)) for i in range(2 * n + 1)]
    ax.plot([p[0] for p in P], [p[1] for p in P], color="#c0392b", lw=0.8)

def suction_cup(ax, D, k, y, squash=0.0):
    """One bellows cup in section: stem 8 long on the plate face, cone out to the lip."""
    x0 = M.ARM_IN; tip = x0 + M.SC_OUT - squash
    ax.add_patch(Rectangle(D(x0, y - 6), k * 8, k * 12, fc="#3aa890", ec="k", lw=0.6))
    ax.add_patch(Polygon([D(x0 + 8, y - 6), D(tip, y - M.SC_D / 2), D(tip, y + M.SC_D / 2), D(x0 + 8, y + 6)], closed=True, fc="#7fd1bd", ec="k", lw=0.6))
    ax.add_patch(Polygon([D(x0 + 8, y - 2.5), D(tip, y - M.SC_D / 2 + 2), D(tip, y + M.SC_D / 2 - 2), D(x0 + 8, y + 2.5)], closed=True, fc="white", ec="k", lw=0.3))
    ax.add_patch(Rectangle(D(XR - 5.5, y - 1.5), k * (x0 + 8 - XR + 5.5), k * 3, fc="white", ec="k", lw=0.3))      # vacuum bore through plug and stem

def labels(ax, items, lx, y0, dy, fs=8.5):
    items = sorted(items, key=lambda it: -it[1][1])          # top-to-bottom in the order of their anchor points, so the leaders do not cross
    for i, (t, p) in enumerate(items): ax.annotate(t, p, (lx, y0 - i * dy), fontsize=fs, va="center", arrowprops=dict(arrowstyle="-", lw=0.4, color="0.3"))

def detail_A(ax, cfg):
    kind = M.CONFIGS[cfg][0]; HAT = dict(fc="0.86", ec="k", lw=0.8, hatch="////")
    if kind == "springpins":
        k = 1.5; ox, oy = 626.0, 496.0; D = lambda x, y: (ox + k * x, oy + k * y)
        def rect(x, y, w, h, **kw): ax.add_patch(Rectangle(D(x, y), k * w, k * h, **kw))
        ax.text(558, 573, "DETAIL A   section along one pin row, scale 1.5:1   (left finger; the fish is on the right)", fontsize=10.5, weight="bold")
        rect(XR, -W / 2, M.FIN_T, W, **HAT); rect(XR - 3, -W / 2, 3, W, **HAT)
        rect(XR - M.SP_CH, -W / 2, M.SP_CH - 3, W, fc="0.93", ec="k", lw=0.8, hatch="\\\\\\\\"); rect(XR - M.SP_CH - M.SP_COVER, -W / 2, M.SP_COVER, W, fc="0.65", ec="k", lw=0.8)
        for sy in (-1, 1): rect(XR, (W / 2 + 0.3) if sy > 0 else -M.FIN_W / 2, M.FIN_T, M.FIN_W / 2 - W / 2 - 0.3, fc="0.3", ec="k", lw=0.6)
        ys = [(c - 3) * M.SP_PX for c in range(7)]
        for y, p in zip(ys, [0, 6, 22, 34, 22, 6, 0]): spring_pin(ax, D, k, y, p)
        yy = np.linspace(-27, 27, 80); ax.plot(ox + k * (XR + M.SP_LEN - 34 * np.exp(-(yy / 11.0) ** 2) + 3.4), oy + k * yy, color="#a8834a", lw=2.5)
        labels(ax, [("fish (tail stem): each pin gives way by itself,\ntogether they wrap it; they spring back when released", D(XR + M.SP_LEN - 27, 5)),
                    ("rubber / silicone cap on the screw tip", D(XR + M.SP_LEN, ys[-1])),
                    (f"pin = M3 x {M.SP_LEN:g} socket-head cap screw\n(aluminium ~1.1 g or stainless ~3.1 g)", D(XR + 28, ys[-2])),
                    (f"guide plate {M.FIN_T:g} thick, holes dia {M.SP_D + 0.4:g}; fills the bay,\nflush with the bar face; 3 mm screw flange behind", D(XR + 5, -20)),
                    (f"screw head dia {M.SP_HEAD_D:g} = end stop + spring seat", D(XR - 2, ys[0])),
                    (f"compression spring OD 5, {M.SP_RATE:g} N/mm:\n{M.SP_PRELOAD:g} N at rest, ~{M.SP_PRELOAD + M.SP_RATE * M.SP_TRAVEL:.1f} N fully pushed (SOFT - see note 7)", D(XR - 28, ys[1] + 2)),
                    (f"spring body: {NPIN} pockets dia {M.SP_POCKET:g}, walls ~1.1;\nrear cover {M.SP_COVER:g} mm, 4 x M3; springs are only trapped,\nnot fastened", D(XR - M.SP_CH + 4, -W / 2 + 3))], 731, 560, 17.5)
        pdim_h(ax, D(M.ARM_IN, W / 2 + 7), D(M.ARM_IN + M.SP_OUT, W / 2 + 7), f"{M.SP_OUT:g} proud"); pdim_h(ax, D(XR - M.SP_CH, W / 2 + 7), D(XR, W / 2 + 7), f"{M.SP_CH:g} spring chamber"); pdim_h(ax, D(XR, W / 2 + 7), D(M.ARM_IN, W / 2 + 7), f"{M.FIN_T:g}")
        pdim_h(ax, D(XR - M.SP_HEAD_H - M.SP_TRAVEL, -W / 2 - 6), D(XR - M.SP_HEAD_H, -W / 2 - 6), f"{M.SP_TRAVEL:g} travel", up=-1)
        pdim_h(ax, D(XR - M.SP_CH - M.SP_COVER, -W / 2 - 15), D(M.ARM_IN + M.SP_OUT, -W / 2 - 15), f"{M.SP_CH + M.SP_COVER + M.FIN_T + M.SP_OUT:g} overall", up=-1)
    elif kind == "suction":
        k = 1.7; ox, oy = 600.0, 496.0; D = lambda x, y: (ox + k * x, oy + k * y); xb = XR - 8
        def rect(x, y, w, h, **kw): ax.add_patch(Rectangle(D(x, y), k * w, k * h, **kw))
        ax.text(558, 573, "DETAIL A   section through one row of cups, scale 1.7:1   (left finger; the fish is on the right)", fontsize=10.5, weight="bold")
        rect(XR, -W / 2, M.FIN_T, W, **HAT); rect(XR - 3, -W / 2, 3, W, **HAT); rect(xb, -(W - 8) / 2, 8 - 3, W - 8, fc="0.93", ec="k", lw=0.8, hatch="\\\\\\\\")
        rect(xb + 1.5, -(W - 14) / 2, 3, W - 14, fc="white", ec="k", lw=0.4)                                             # vacuum channel inside the manifold
        for sy in (-1, 1): rect(XR, (W / 2 + 0.3) if sy > 0 else -M.FIN_W / 2, M.FIN_T, M.FIN_W / 2 - W / 2 - 0.3, fc="0.3", ec="k", lw=0.6)
        ys = [-M.SC_PITCH / 2, M.SC_PITCH / 2]
        for y in ys: suction_cup(ax, D, k, y, squash=4.0)
        rect(xb + 1.0, -W / 2 - 6, 4, 10, fc="0.55", ec="k", lw=0.6); rect(xb + 0.7, -W / 2 - 13, 4.6, 7, fc="#22a06b", ec="k", lw=0.4)          # barb + 4 mm tube
        ax.plot([ox + k * (M.ARM_IN + M.SC_OUT - 4 + 0.6)] * 2, [oy - k * 30, oy + k * 30], color="#a8834a", lw=2.5)
        labels(ax, [("fish skin (flank or the side of the head): the lip seals, the bellows\nshortens a few mm; catfish have no scales, which helps the seal", D(M.ARM_IN + M.SC_OUT - 3.4, 22)),
                    (f"bellows cup dia {M.SC_D:g}, silicone, 1.5 folds, {M.SC_OUT:g} proud;\npushes onto a barbed stem (bought part)", D(M.ARM_IN + 12, ys[1] + 7)),
                    ("vacuum bore dia 3 through stem and plug", D(XR + 4, ys[1])),
                    (f"plug {M.FIN_T:g} thick fills the bay, flush with the bar face;\n3 mm screw flange behind (same interface as every module)", D(XR + 4, -2)),
                    ("manifold: printed plate with one internal channel\nlinking all cups to the barb", D(xb + 3, -14)),
                    ("4 mm barb + vacuum tube (to the ejector);\nwater trap needed: the cups will suck in melt water and ice", D(xb + 3, -W / 2 - 9)),
                    (f"holding force: {math.pi * (M.SC_D / 2) ** 2 * 0.06:.0f} N per cup in theory at -60 kPa,\nplan with half of that on a wet fish", D(M.ARM_IN + M.SC_OUT - 6, ys[0]))], 700, 560, 17.5)
        pdim_h(ax, D(M.ARM_IN, W / 2 + 6), D(M.ARM_IN + M.SC_OUT, W / 2 + 6), f"{M.SC_OUT:g} proud"); pdim_h(ax, D(xb, W / 2 + 6), D(XR, W / 2 + 6), "8"); pdim_h(ax, D(XR, W / 2 + 6), D(M.ARM_IN, W / 2 + 6), f"{M.FIN_T:g}")
        pdim_v(ax, D(M.ARM_IN + M.SC_OUT + 6, ys[0]), D(M.ARM_IN + M.SC_OUT + 6, ys[1]), f"{M.SC_PITCH:g}")
    elif kind == "cover":
        k = 1.4; ox, oy = 610.0, 500.0; D = lambda x, z: (ox + k * x, oy + k * z)
        def rect(x, z, w, h, **kw): ax.add_patch(Rectangle(D(x, z), k * w, k * h, **kw))
        ax.text(558, 573, "DETAIL A   BAY INTERFACE: vertical section through a bay with its cover, scale 1.4:1", fontsize=10.5, weight="bold")
        rect(XR, H / 2 + 0.3, M.FIN_T, 9, fc="0.3", ec="k", lw=0.6); rect(XR, -H / 2 - 9.3, M.FIN_T, 9, fc="0.3", ec="k", lw=0.6)                       # bar above / below the window
        rect(M.ARM_IN - 3, -H / 2, 3, H, **HAT)                                                                                                         # skin
        rect(XR, -H / 2, M.FIN_T - 3, 2, **HAT); rect(XR, H / 2 - 2, M.FIN_T - 3, 2, **HAT)                                                              # tray walls
        rect(XR - 3, H / 2 - 2, 3, 8, **HAT); rect(XR - 3, -H / 2 - 6, 3, 8, **HAT)                                                                      # flange frame tabs
        for sz in (-1, 1):
            zc = sz * (H / 2 + 3); rect(XR - 3 - 2.5, zc - 2.75, 2.5, 5.5, fc="0.55", ec="k", lw=0.5); rect(XR - 3, zc - 1.5, 9, 3, fc="0.75", ec="k", lw=0.4)     # M3 screw
            rect(XR + 1, zc - 2.3, 5.5, 4.6, fill=False, ec="k", lw=0.5, ls=(0, (3, 2)))                                                                 # heat-set insert
        labels(ax, [("finger bar (cut), 10 thick; inner face = fish side (right)", D(M.ARM_IN - 4, H / 2 + 6)),
                    (f"4 x M3 x 8 into heat-set inserts in the bar,\n3 mm above and below the window, {W - 10:g} apart", D(XR - 4, H / 2 + 3)),
                    (f"bay = window {W:g} wide x {H:g} high through the bar.\nTwo identical bays per finger, {M.BAY_Z[1] - M.BAY_Z[0] - H:g} mm bridge between them", D(XR + 4, 10)),
                    ("cover: 3 mm skin flush with the bar face, 2 mm walls,\nframe flange outside; one printed piece", D(M.ARM_IN - 1.5, -12)),
                    ("every module (spring pins, suction, combined) uses this\nsame window + flange, so they swap with 4 screws", D(XR - 1.5, -H / 2 - 2))], 690, 556, 20)
        pdim_v(ax, D(M.ARM_IN + 8, -H / 2), D(M.ARM_IN + 8, H / 2), f"{H:g} window"); pdim_v(ax, D(XR - 12, -H / 2 - 3), D(XR - 12, H / 2 + 3), f"{H + 6:g} screw centres")
        pdim_h(ax, D(XR, -H / 2 - 13), D(M.ARM_IN, -H / 2 - 13), f"{M.FIN_T:g}", up=-1)
    else:   # combo: vertical section, pins below, a cup above
        k = 1.5; ox, oy = 626.0, 492.0; D = lambda x, z: (ox + k * x, oy + k * (z - H / 2)); xb = XR - 8          # z measured from the bay bottom
        def rect(x, z, w, h, **kw): ax.add_patch(Rectangle(D(x, z), k * w, k * h, **kw))
        ax.text(558, 573, "DETAIL A   vertical section of the combined module, scale 1.5:1   (left finger; the fish is on the right)", fontsize=10.5, weight="bold")
        rect(XR, 0, M.FIN_T, H, **HAT); rect(XR - 3, -6, 3, H + 12, **HAT)
        rect(XR - M.SP_CH, 0, M.SP_CH - 3, M.CB_PIN_H, fc="0.93", ec="k", lw=0.8, hatch="\\\\\\\\"); rect(XR - M.SP_CH - M.SP_COVER, 0, M.SP_COVER, M.CB_PIN_H, fc="0.65", ec="k", lw=0.8)
        rect(xb, M.CB_PIN_H + 2, 8 - 3, H - M.CB_PIN_H - 4, fc="0.93", ec="k", lw=0.8, hatch="\\\\\\\\"); rect(xb + 1.5, M.CB_PIN_H + 5, 3, H - M.CB_PIN_H - 10, fc="white", ec="k", lw=0.4)
        rect(XR, H + 0.3, M.FIN_T, 10, fc="0.3", ec="k", lw=0.6); rect(XR, -10.3, M.FIN_T, 10, fc="0.3", ec="k", lw=0.6)
        for r, p in zip(range(M.CB_ROWS), [30, 30, 28, 22, 12, 2]): spring_pin(ax, D, k, 5.5 + r * M.SP_PZ, p)
        suction_cup(ax, D, k, M.CB_CUP_Z, squash=5.0)
        ax.add_patch(Circle(D(xb + 4, H - 10), k * 2.0, fc="#22a06b", ec="k", lw=0.5))
        zz = np.linspace(-6, H + 6, 80); ax.plot(ox + k * (XR + M.SP_LEN - 30 + 17 / (1 + np.exp(-(zz - 40) / 5.0)) + 3.4), oy + k * (zz - H / 2), color="#a8834a", lw=2.5)
        labels(ax, [(f"2 bellows cups dia {M.SC_D:g} side by side ({M.SC_PITCH:g} apart),\n{M.SC_OUT:g} proud: they meet the wide part of the fish", D(M.ARM_IN + 10, M.CB_CUP_Z + 5)),
                    ("manifold with one channel; 4 mm barb on the\nside (green dot) to the vacuum ejector", D(xb + 3, M.CB_PIN_H + 14)),
                    ("fish: narrow where the pins are (tail stem),\nwide where the cups are (head side / body)", D(XR + M.SP_LEN - 14, 44)),
                    (f"{NCB} spring pins in {M.CB_ROWS} staggered rows:\nsame M3 x {M.SP_LEN:g} screws, springs and caps as sheet 1", D(XR + 30, 5.5 + 3 * M.SP_PZ)),
                    (f"spring body only behind the pin rows ({M.CB_PIN_H:g} high),\nrear cover {M.SP_COVER:g} mm", D(XR - 30, 3)),
                    ("one front piece: plug + flange + manifold;\nsame bay interface, 4 x M3", D(XR + 4, -3))], 731, 556, 18.5)
        xd = XR - M.SP_CH - M.SP_COVER - 5; pdim_v(ax, D(xd, 0), D(xd, M.CB_PIN_H), f"{M.CB_PIN_H:g} pin zone"); pdim_v(ax, D(xd, M.CB_PIN_H), D(xd, H), f"{H - M.CB_PIN_H:g} cup zone")
        pdim_h(ax, D(M.ARM_IN, -12), D(M.ARM_IN + M.SP_OUT, -12), f"{M.SP_OUT:g} pins proud", up=-1); pdim_h(ax, D(XR - M.SP_CH - M.SP_COVER, -12), D(XR, -12), f"{M.SP_CH + M.SP_COVER:g}", up=-1)


# ------------------------------------------------------------------ detail B: module face, 1:1
def detail_B(ax, cfg):
    kind = M.CONFIGS[cfg][0]; bx, by = 772.0, 330.0; P = lambda y, z: (bx + y, by + z - H / 2)       # z from the bay bottom
    ax.text(716, 396, "DETAIL B   module face seen from the fish, 1:1", fontsize=10.5, weight="bold")
    ax.add_patch(Rectangle(P(-W / 2, 0), W, H, fill=False, lw=1.0)); ax.add_patch(Rectangle(P(-W / 2, -6), W, H + 12, fill=False, lw=0.5, ls=(0, (5, 3))))
    for sy in (-1, 1):
        for z in (-3, H + 3): ax.add_patch(Circle(P(sy * (W / 2 - 5), z), 1.6, fill=False, ec="k", lw=0.5))
    def pin(y, z): ax.add_patch(Circle(P(y, z), M.SP_HEAD_D / 2, fill=False, ec="0.6", lw=0.4)); ax.add_patch(Circle(P(y, z), M.SP_D / 2, fc="0.2", ec="k", lw=0.4))
    def cup(y, z): ax.add_patch(Circle(P(y, z), M.SC_D / 2, fc="#bfe8de", ec="k", lw=0.6)); ax.add_patch(Circle(P(y, z), 6, fill=False, ec="k", lw=0.4)); ax.add_patch(Circle(P(y, z), 1.5, fc="white", ec="k", lw=0.4))
    note = ""
    if kind == "springpins":
        for (y, z) in M.sp_points(H / 2): pin(y, z)
        pdim_h(ax, P(-21, -11), P(21, -11), f"{(M.SP_COLS - 1) * M.SP_PX:g} = 6 x {M.SP_PX:g}", up=-1); pdim_v(ax, P(W / 2 + 9, H / 2 - 32.5), P(W / 2 + 9, H / 2 + 32.5), f"{(M.SP_ROWS - 1) * M.SP_PZ:g} = 10 x {M.SP_PZ:g}")
        note = f"{NPIN} pins, staggered: rows of 7 and 6 alternate, nearest\ncentres {math.hypot(M.SP_PX / 2, M.SP_PZ):.1f} apart (the dia {M.SP_HEAD_D:g} heads need it).\nGrey ring = screw head / pocket behind the plate."
    elif kind == "suction":
        for c in range(M.SC_COLS):
            for r in range(M.SC_ROWS): cup((c - (M.SC_COLS - 1) / 2) * M.SC_PITCH, H / 2 + (r - (M.SC_ROWS - 1) / 2) * M.SC_PITCH)
        pdim_h(ax, P(-M.SC_PITCH / 2, -11), P(M.SC_PITCH / 2, -11), f"{M.SC_PITCH:g}", up=-1); pdim_v(ax, P(W / 2 + 9, H / 2 - M.SC_PITCH), P(W / 2 + 9, H / 2 + M.SC_PITCH), f"{2 * M.SC_PITCH:g} = 2 x {M.SC_PITCH:g}")
        note = f"{NCUP} cups dia {M.SC_D:g} in {M.SC_COLS} x {M.SC_ROWS}, all on one manifold.\nBarb on the side of the manifold, behind the bar."
    elif kind == "cover":
        ax.text(bx, by, "cover\n(3 mm skin)", ha="center", va="center", fontsize=9, color="0.4")
        note = "Empty bay closed by a cover. Dashed = screw flange\noutside the bar; 4 x M3 at the corners."
    else:
        for (y, z) in M.cb_points(0): pin(y, z)
        for y in (-M.SC_PITCH / 2, M.SC_PITCH / 2): cup(y, M.CB_CUP_Z)
        ax.plot([P(-W / 2, M.CB_PIN_H)[0], P(W / 2, M.CB_PIN_H)[0]], [P(0, M.CB_PIN_H)[1]] * 2, color="0.5", lw=0.5, ls=(0, (2, 2)))
        pdim_h(ax, P(-21, -11), P(21, -11), f"{(M.SP_COLS - 1) * M.SP_PX:g} = 6 x {M.SP_PX:g}", up=-1); pdim_v(ax, P(W / 2 + 9, 5.5), P(W / 2 + 9, 5.5 + (M.CB_ROWS - 1) * M.SP_PZ), f"{(M.CB_ROWS - 1) * M.SP_PZ:g}")
        note = f"{NCB} pins below (rows of 7 and 6), 2 cups above.\nBoth sit in the 100 mm just above the rails,\nwhich is where the fish actually is."
    pdim_h(ax, P(-W / 2, H + 12), P(W / 2, H + 12), f"{W:g} bay"); pdim_v(ax, P(-W / 2 - 7, 0), P(-W / 2 - 7, H), f"{H:g} bay")
    ax.text(716, 270, note, fontsize=8.5, va="top", linespacing=1.45)


# ------------------------------------------------------------------ texts
def texts(cfg):
    lo_k, up_k = M.CONFIGS[cfg]; tm = tool_mass(cfg); has_pins = lo_k in ("springpins", "combo"); has_cups = lo_k in ("suction", "combo"); npin = NPIN if lo_k == "springpins" else NCB; ncup = NCUP if lo_k == "suction" else 2
    what = {"springpins": f"spring-pin module, {NPIN} sprung pins (details A, B)", "suction": f"suction module, {NCUP} bellows cups (details A, B)", "cover": "cover", "combo": f"combined module: {NCB} sprung pins + 2 suction cups (details A, B)"}
    notes = [f"NOTES", "1. Units mm. Third-angle projection, visible edges only. All views are projections of the CAD solid (cad/model.py).",
             f"2. Every finger bar has two identical bays ({W:g} x {H:g} window, 4 x M3). Any bay takes any module; modules swap with 4 screws.",
             f"3. This sheet - lower bay: {what[lo_k]}; upper bay: {what[up_k]}.",
             f"4. Rails: {M.RAIL_L:g} long, open ends, {M.FIN_T:g} thick; opening {M.RING_D:g} (closed) to {M.RING_D + M.GAP_OPEN - M.GAP_CLOSED:g} (open); guide wall {M.HOOK_UP:g} high, flare {M.FLARE:g}; 4 corner horns {M.HORN:g}.",
             f"5. Mass: finger {fm:.0f} g (PETG) + modules {MM[lo_k] + MM[up_k]:.0f} g per side; adapter 216 g; SMC MHL2-20D2Z 1520 g.",
             f"    Gripper {tm:.0f} g; with a 3.7 kg fish {(tm + 3700) / 1000:.2f} kg (FR5 rated 5 kg, max 7 kg).",
             "6. Gripper body, guide rods, fittings and tubes are simplified envelopes of the bought parts."]
    if has_pins: notes.append(f"7. Springs must be SOFT ({M.SP_RATE:g} N/mm). With 0.04 N/mm the pins together pushed almost as hard as the gripper closes (89 N per finger) and it could not close.")
    if cfg == "springpins": notes.append("8. Only this configuration has been simulated (as V12): tail-up, head-up and side grasps all held with the soft spring.")
    else: notes.append(f"{8 if has_pins else 7}. NOT simulated and NOT tested. " + ("Suction on a wet, icy fish (seal, marks, water intake) can only be judged on a real fish." if has_cups else "Without a module the tail-up grasp failed in the V12 simulation; head-up and side grasps held."))
    bom = ["PARTS FOR THE TWO FINGERS  (besides the gripper, adapter and fingers)"]
    if lo_k == "springpins":
        bom += [f"  {2 * NPIN:>3} x socket-head cap screw M3 x {M.SP_LEN:g}   aluminium (~1.1 g) or stainless (~3.1 g)", f"  {2 * NPIN:>3} x compression spring OD ~5, free length ~{M.SP_TRAVEL + M.SP_SOLID + 10:g}, {M.SP_RATE:g} N/mm   (pick from a catalogue)",
                f"  {2 * NPIN:>3} x rubber / silicone end cap for a 3 mm rod", "    2 x printed guide plate, 2 x spring body, 2 x rear cover (PETG); 8 x M3 x 8 + inserts",
                f"  module mass {MM['springpins']:.0f} g each with aluminium screws ({MM_SS['springpins']:.0f} g stainless); printed parts not yet lightened"]
    elif lo_k == "suction":
        bom += [f"  {2 * NCUP:>3} x bellows suction cup dia {M.SC_D:g}, silicone, with barbed stem", "    2 x printed plug + manifold (PETG), 2 x 4 mm barb; 8 x M3 x 8 + inserts",
                "    1 x vacuum ejector (runs on the same compressed air), 1 x water trap / filter, 1 x 3/2 valve, 4 mm tube + Y", f"  module mass {MM['suction']:.0f} g each"]
    elif lo_k == "combo":
        bom += [f"  {2 * NCB:>3} x socket-head cap screw M3 x {M.SP_LEN:g}, {2 * NCB} x soft spring ({M.SP_RATE:g} N/mm), {2 * NCB} x end cap", "    4 x bellows suction cup dia 20 with barbed stem, 2 x 4 mm barb",
                "    2 x printed front (plug + manifold), 2 x spring body, 2 x rear cover (PETG); 8 x M3 x 8 + inserts", "    1 x vacuum ejector, 1 x water trap / filter, 1 x 3/2 valve, 4 mm tube + Y",
                f"  module mass {MM['combo']:.0f} g each with aluminium screws ({MM_SS['combo']:.0f} g stainless)"]
    bom += [f"    4 x printed cover (upper bays{' and lower bays' if lo_k == 'cover' else ''}), {MM['cover']:.0f} g each" if lo_k == "cover" else f"    2 x printed cover (upper bays), {MM['cover']:.0f} g each"]
    pos = ["KEY POSITIONS  (distance between the left and right side, mm)", "  finger gap          bar faces" + ("   pin tips" if has_pins else "") + ("   cup lips" if has_cups else "")]
    for g, nm in ((162, "closed"), (192, "on a head"), (262, "open")):
        pos.append(f"  {g} ({nm})".ljust(22) + f"{g - 2 * M.ARM_IN:>6g}" + (f"{g - 2 * (M.ARM_IN + M.SP_OUT):>11g}" if has_pins else "") + (f"{g - 2 * (M.ARM_IN + M.SC_OUT):>11g}" if has_cups else ""))
    pos += ["", "  fish (75 % catfish): head 138 wide, neck 100, tail stem 43 high x 28 thick, tail fin 118, body lying on its side 150 x 97"]
    if has_pins: pos.append("  pins: closed, the tips are 42 apart -> they reach the 43 mm tail stem; on a head they are pushed back 33 of their 38 travel")
    if has_cups: pos.append("  cups: on a head (138) the lips would be 114 apart -> each bellows shortens about 12; closed, 86 apart -> they do not reach the tail stem")
    if not (has_pins or has_cups): pos.append("  nothing touches the fish above the rails: the fish is carried by the rails and the guide walls only")
    status = {"springpins": ["WHAT THIS CONFIGURATION IS FOR", "  the default: tail-up fish (pins wrap the tail stem and fin base),", "  and it does not disturb head-up or side grasps with the soft spring.",
                             "", "OPEN POINTS", "  spring choice (rate, length) from a real catalogue;", f"  printing {M.SP_POCKET:g} mm pockets with ~1.1 mm walls;", "  module sticks out 43 mm behind the bar: 348 wide when open (316 without)."],
              "suction": ["WHAT THIS CONFIGURATION IS FOR", "  fish that are barely exposed or lying flat: the cups hold the", "  side of the head / the body just above the rails.", "",
                          "OPEN POINTS", "  seal on wet, icy skin; marks on the skin;", "  water and ice sucked into the line (trap needed);", "  does nothing for the tail-up grasp (cups do not reach the stem)."],
              "rails": ["WHAT THIS CONFIGURATION IS FOR", "  lightest and simplest: head-up and side grasps,", "  where the rails alone carry the fish.", "",
                        "OPEN POINTS", "  tail-up fish cannot be lifted like this (failed in simulation);", "  finger strength with two bays has not been re-checked."],
              "both": ["WHAT THIS CONFIGURATION IS FOR", "  one module that covers everything: pins low for the tail stem,", "  cups above them for the head side / body.", "",
                       "OPEN POINTS", "  only 39 pins and 4 cups in total: each job has less than in the", "  dedicated module; heaviest and most parts; needs the vacuum line.", "  Not simulated."]}[cfg]
    return "\n".join(notes), "\n".join(bom), "\n".join(pos), "\n".join(status), has_cups, 2 * ncup


# ------------------------------------------------------------------ one sheet
def config_sheet(cfg):
    n = ORDER.index(cfg) + 1; print("sheet", n, cfg, flush=True); shape = M.assembly_v11(GAP, cfg).toCompound(); fig, ax = sheet(); lo_k, up_k = M.CONFIGS[cfg]
    g = GAP / 2; zb = -M.FIN_DROP; ztop = M.PLATE_H + M.AD_T + M.FL_BOSS_H; rin = M.RING_D / 2 + (GAP - M.GAP_CLOSED) / 2; CY = 330; z0 = M.BAY_Z[0]; zc = z0 + H / 2
    # FRONT (X, Z)
    T, lo, hi = place(ax, shape, "FRONT", (0, -1, 0), (1, 0, 0), 300, CY)
    dim_h(ax, T, -g, g, M.PLATE_H - 30, f"{GAP:g}  finger gap (stroke {M.GAP_CLOSED:g} to {M.GAP_OPEN:g})"); dim_h(ax, T, -rin, rin, zb, f"{2 * rin:g} between rails ({M.RING_D:g} closed)", off=-9)
    dim_h(ax, T, lo[0], hi[0], zb, f"{hi[0] - lo[0]:g} overall", off=-20)
    dim_v(ax, T, zb, 0, hi[0], f"{M.FIN_DROP:g} finger drop", off=10); dim_v(ax, T, zb, ztop, hi[0], f"{ztop - zb:g} overall height", off=20)
    dim_v(ax, T, zb, zb + M.FIN_T, lo[0], f"{M.FIN_T:g}", off=-8); dim_v(ax, T, zb + M.FIN_T, zb + M.FIN_T + M.HOOK_UP, lo[0], f"{M.HOOK_UP:g}", off=-8)
    if lo_k in ("springpins", "combo"):
        tip = g - M.ARM_IN - M.SP_OUT; zt = z0 + (H / 2 if lo_k == "springpins" else 22); dim_h(ax, T, -tip, tip, zt, f"{2 * tip:g} pin tips ({M.GAP_CLOSED - 2 * (M.ARM_IN + M.SP_OUT):g} closed)")
        dim_h(ax, T, -g - (M.SP_CH + M.SP_COVER - XR), -g + XR, z0, f"{M.SP_CH + M.SP_COVER:g}", off=-5, fs=8); dim_h(ax, T, -g + M.ARM_IN, -g + M.ARM_IN + M.SP_OUT, z0, f"{M.SP_OUT:g}", off=-5, fs=8)
    if lo_k in ("suction", "combo"):
        tip = g - M.ARM_IN - M.SC_OUT; zt = z0 + (H / 2 if lo_k == "suction" else M.CB_CUP_Z); dim_h(ax, T, -tip, tip, zt, f"{2 * tip:g} cup lips ({M.GAP_CLOSED - 2 * (M.ARM_IN + M.SC_OUT):g} closed)")
    # LEFT (-Y, Z)
    T, lo, hi = place(ax, shape, "LEFT", (-1, 0, 0), (0, -1, 0), 112, CY)
    dim_h(ax, T, -M.RAIL_L / 2, M.RAIL_L / 2, zb, f"{M.RAIL_L:g} rail", off=-9); dim_h(ax, T, -M.FIN_W / 2, M.FIN_W / 2, zb, f"{M.FIN_W:g} bar", off=-18); dim_h(ax, T, -W / 2, W / 2, M.BAY_Z[1] + H, f"{W:g} bay", off=5)
    xl = -M.RAIL_L / 2
    for a, b, t in ((zb + M.FIN_T, z0, f"{z0 - zb - M.FIN_T:g}"), (z0, z0 + H, f"{H:g} lower bay"), (z0 + H, M.BAY_Z[1], f"{M.BAY_Z[1] - z0 - H:g}"), (M.BAY_Z[1], M.BAY_Z[1] + H, f"{H:g} upper bay")): dim_v(ax, T, a, b, xl, t, off=-8, fs=8)
    place(ax, shape, "RIGHT", (1, 0, 0), (0, 1, 0), 468, CY); place(ax, shape, "BACK", (0, 1, 0), (-1, 0, 0), 612, CY)
    # TOP (X, Y) and BOTTOM (X, -Y)
    T, lo, hi = place(ax, shape, "TOP  (robot flange side)", (0, 0, 1), (1, 0, 0), 300, 492)
    dim_h(ax, T, -M.AD_L / 2, M.AD_L / 2, M.AD_W / 2, f"{M.AD_L:g} adapter", off=12); dim_v(ax, T, -M.AD_W / 2, M.AD_W / 2, M.AD_L / 2, f"{M.AD_W:g}", off=58)
    pc = T((0, 0)); ax.add_patch(Circle(pc, S * M.FL_PCD / 2, fill=False, ec=BL, lw=0.4, ls=(0, (6, 3))))
    ax.annotate(f"FR5 flange: 4 x M6 on dia {M.FL_PCD:g} at 45 deg, dia 6 pin, boss dia {M.FL_BOSS_D}", pc + [8, 8], (214, 448), fontsize=8, color=BL, arrowprops=dict(arrowstyle="-", lw=0.4, color=BL))
    T, lo, hi = place(ax, shape, "BOTTOM  (rails and corner horns)", (0, 0, -1), (1, 0, 0), 300, 150)
    dim_h(ax, T, -rin, rin, 0, f"{2 * rin:g}"); dim_v(ax, T, -M.RAIL_L / 2, M.RAIL_L / 2, lo[0], f"{M.RAIL_L:g}", off=-8)
    place(ax, shape, "ISOMETRIC  (1:2.8)", (1, -1, 0.7), (1, 1, 0), 470, 498, scale=0.36, lw=0.45)
    # details, texts, circuit
    detail_A(ax, cfg); detail_B(ax, cfg)
    notes, bom, pos, status, vac, ncup = texts(cfg)
    ax.text(18, 577, notes, fontsize=8, va="top", linespacing=1.42)
    ax.text(410, 244, bom, fontsize=7.6, va="top", family="monospace", linespacing=1.45)
    ax.text(410, 130, pos, fontsize=7.6, va="top", family="monospace", linespacing=1.45)
    ax.text(626, 240, status, fontsize=8.5, va="top", linespacing=1.5)
    circuit(ax, 24, 52, vac, ncup)
    title_block(ax, f"FISH GRIPPER V13  -  {n}  {TITLE[cfg]}", "SMC MHL2-20D2Z + open-rail fingers + 2 modular bays per finger", n)
    out = os.path.join(DRAW, f"V13_drawing_{n}_{cfg}"); fig.savefig(out + ".png"); fig.savefig(out + ".pdf"); plt.close(fig); print("wrote", out, flush=True)


if len(sys.argv) > 1: config_sheet(sys.argv[1])
else:
    for c in ORDER: config_sheet(c)
