"""Concept sketches for the web page: ways other pin-array grippers lock or augment their pins, drawn on the V13 spring-pin module
(section along one pin row, left finger, fish on the right). CONCEPTS ONLY: not dimensioned for V13, not simulated.
    python concept_locks.py   -> ../web/img/lock_<name>_<zh|en>.png"""
import os, numpy as np
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, Polygon, Ellipse, FancyArrowPatch
from matplotlib import font_manager as fm
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.join(HERE, "..", "web", "img"); os.makedirs(OUT, exist_ok=True)
CJK = next((p for p in ("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc") if os.path.exists(p)), None)
FP = {"zh": fm.FontProperties(fname=CJK) if CJK else None, "en": None}
XR, PLATE, CH, COVER, LEN, HEAD_D, HEAD_H, PIN_D, POCKET = 10.0, 10.0, 51.0, 2.0, 50.0, 5.5, 3.0, 3.0, 5.9      # V13 numbers (mm)
YS = [-14.0, -7.0, 0.0, 7.0, 14.0]; HALF = 20.0
def push_at(y): return 2.0 + 18.0 * np.exp(-(y / 8.5) ** 2)
HAT = dict(fc="0.86", ec="k", lw=0.7, hatch="////"); TEAL = "#9fd9cb"; BLUE = "#9cc3ee"; AIR = "#f08a24"; ACC = "#1257a8"

def rect(ax, x, y, w, h, **kw): ax.add_patch(Rectangle((x, y), w, h, **kw))
def base(ax, pushes, plate=True, fish=True):
    """Common parts: rear cover, spring body with pockets, springs, screws, caps, fish outline. plate=False leaves x 10..20 empty for a lock sandwich."""
    rect(ax, XR - CH - COVER, -HALF, COVER, 2 * HALF, fc="0.62", ec="k", lw=0.7)
    rect(ax, XR - CH, -HALF, CH - 3, 2 * HALF, fc="0.94", ec="k", lw=0.7, hatch="\\\\\\\\"); rect(ax, XR - 3, -HALF, 3, 2 * HALF, **HAT)
    if plate: rect(ax, XR, -HALF, PLATE, 2 * HALF, **HAT)
    for s in (-1, 1): rect(ax, XR, HALF if s > 0 else -HALF - 5, PLATE, 5, fc="0.3", ec="k", lw=0.6)
    for y, p in zip(YS, pushes):
        rect(ax, XR - CH, y - POCKET / 2, CH, POCKET, fc="white", ec="k", lw=0.4)
        if plate: rect(ax, XR - 0.1, y - PIN_D / 2 - 0.2, PLATE + 0.2, PIN_D + 0.4, fc="white", ec="k", lw=0.3)
        hx = XR - HEAD_H - p; n = 8; P = [(XR - CH + (hx - XR + CH) * i / (2 * n), y + (POCKET / 2 - 0.8) * (1 if i % 2 else -1)) for i in range(2 * n + 1)]
        ax.plot([q[0] for q in P], [q[1] for q in P], color="#c0392b", lw=0.8, zorder=3)
    if fish: y = np.linspace(-HALF - 4, HALF + 4, 120); ax.plot(XR + LEN + 2.6 - push_at(y) + 0.5, y, color="#a8834a", lw=2.6, zorder=2)
def pins(ax, pushes, z=6):
    for y, p in zip(YS, pushes):
        hx = XR - HEAD_H - p
        rect(ax, hx, y - HEAD_D / 2, HEAD_H, HEAD_D, fc="0.5", ec="k", lw=0.6, zorder=z); rect(ax, hx + HEAD_H, y - PIN_D / 2, LEN, PIN_D, fc="0.84", ec="k", lw=0.6, zorder=z)
        ax.add_patch(Circle((hx + HEAD_H + LEN, y), 2.6, fc="0.12", ec="k", lw=0.4, zorder=z + 1))
def arrow(ax, p0, p1, c=ACC, lw=1.4): ax.add_patch(FancyArrowPatch(p0, p1, arrowstyle="-|>", mutation_scale=9, color=c, lw=lw, zorder=12))
def note(ax, lang, txt, xy, xytext, ha="left"):
    ax.annotate(txt, xy, xytext, fontsize=9.2, fontproperties=FP[lang], ha=ha, va="center", zorder=20, arrowprops=dict(arrowstyle="-", lw=0.5, color="0.35"))
def frame(ax, lang, title):
    ax.set_xlim(-50, 100); ax.set_ylim(-36, 46); ax.set_aspect("equal"); ax.axis("off"); ax.text(-48, 42, title, fontsize=11.5, weight="bold", fontproperties=FP[lang], va="center")
def fig2(lang, t1, t2):
    f, (a, b) = plt.subplots(1, 2, figsize=(13.6, 6.3), dpi=170); f.subplots_adjust(left=0.01, right=0.99, top=0.99, bottom=0.01, wspace=0.02)
    frame(a, lang, t1); frame(b, lang, t2); return f, a, b
T = lambda lang, zh, en: zh if lang == "zh" else en
PUSH = [push_at(y) for y in YS]

def spring_only(lang):
    f, a, b = fig2(lang, T(lang, "① 没碰到鱼：针全部伸出", "① No fish: all pins fully out"), T(lang, "② 碰到鱼：针各自退回，弹簧一直顶着", "② On the fish: each pin retreats, its spring keeps pressing"))
    for ax, ps in ((a, [0] * 5), (b, PUSH)):
        base(ax, ps, fish=(ax is b)); pins(ax, ps)
    note(b, lang, T(lang, "弹簧 0.015 N/mm\n只管轻轻顶住，不锁", "spring 0.015 N/mm:\npresses lightly, no lock"), (-22, YS[3] + 1), (-46, -27))
    note(b, lang, T(lang, "鱼的重量由托轨承担，\n针是横着受力的", "the rails carry the fish;\nthe pins are loaded sideways"), (XR + LEN - 14, YS[1]), (52, -27))
    return f
def brake(lang):
    f, a, b = fig2(lang, T(lang, "① 放气：针自由滑动，贴合鱼", "① Vented: pins slide freely and conform"), T(lang, "② 充气：硅胶壁鼓起来把针箍住", "② Pressurised: the silicone walls bulge and clamp the pins"))
    for ax, on in ((a, False), (b, True)):
        base(ax, PUSH, plate=False); rect(ax, XR, -HALF, 2, 2 * HALF, **HAT); rect(ax, XR + 8, -HALF, 2, 2 * HALF, **HAT); rect(ax, XR + 2, -HALF, 6, 2 * HALF, fc=TEAL, ec="k", lw=0.6)
        gaps = [(-HALF + 0.8, YS[0] - 2.6)] + [(YS[i] + 2.6, YS[i + 1] - 2.6) for i in range(4)] + [(YS[-1] + 2.6, HALF - 0.8)]
        for g0, g1 in gaps: rect(ax, XR + 3, g0, 4, g1 - g0, fc=AIR if on else "white", ec="k", lw=0.4, zorder=4)
        for y in YS:
            for xx in (XR, XR + 8): rect(ax, xx - 0.05, y - 1.7, 2.1, 3.4, fc="white", ec="k", lw=0.3)
            rect(ax, XR + 2, y - (1.5 if on else 2.0), 6, 3.0 if on else 4.0, fc="white", ec="none", zorder=3)
            if on:
                for s in (-1, 1): arrow(ax, (XR + 5, y + s * 4.1), (XR + 5, y + s * 1.7), c="k", lw=0.9)
        ax.plot([XR + 5, XR + 5], [HALF - 0.8, HALF + 9], color=AIR, lw=2.2, zorder=5); pins(ax, PUSH)
    note(a, lang, T(lang, "硅胶层（软），针穿过它；\n针之间是气道", "soft silicone layer; the pins pass\nthrough it, air channels between them"), (XR + 5, YS[0] - 3.2), (30, -28))
    note(b, lang, T(lang, "气管，约 60 kPa", "air line, about 60 kPa"), (XR + 5, HALF + 8), (30, 30))
    note(b, lang, T(lang, "针被箍住，不再滑动\n（论文实测每根 2–6 N）", "pins clamped, no more sliding\n(2–6 N per pin in the paper)"), (XR + 5, YS[1] - 1.6), (30, -28))
    return f
def plate_lock(lang):
    f, a, b = fig2(lang, T(lang, "① 松开：三层板的孔对齐，针自由滑动", "① Released: holes of the three plates line up, pins slide"), T(lang, "② 锁住：中间那块板横向错开约 1 mm", "② Locked: the middle plate is shifted sideways by about 1 mm"))
    for ax, sh in ((a, 0.0), (b, -1.0)):
        base(ax, PUSH, plate=False); rect(ax, XR, -HALF, 3, 2 * HALF, **HAT); rect(ax, XR + 7, -HALF, 3, 2 * HALF, **HAT); rect(ax, XR + 3, -HALF + sh, 4, 2 * HALF + 7, fc=BLUE, ec="k", lw=0.6, zorder=4)
        for y in YS:
            for xx in (XR, XR + 7): rect(ax, xx - 0.05, y - 1.7, 3.1, 3.4, fc="white", ec="k", lw=0.3)
            rect(ax, XR + 3, y - 1.7 + sh, 4, 3.4, fc="white", ec="k", lw=0.3, zorder=5)
        rect(ax, XR - 1, HALF + 7.5 + sh, 12, 5, fc="0.75", ec="k", lw=0.7, zorder=5); pins(ax, PUSH, z=7)
        if sh:
            arrow(ax, (XR + 15, HALF + 12), (XR + 15, HALF + 5))
            for y in YS: ax.plot([XR + 3, XR + 7], [y + 1.5, y + 1.5], color="#d62728", lw=2.2, zorder=9)
    note(a, lang, T(lang, "锁板（蓝色），夹在两块固定板之间", "lock plate (blue) between two fixed plates"), (XR + 5, YS[0] - 3.4), (30, -28))
    note(a, lang, T(lang, "推锁板的东西：小气缸，\n或者让机械臂把拨杆蹭到挡柱上", "what moves it: a small air cylinder,\nor a lever the robot rubs on a fixed post"), (XR + 9, HALF + 10), (30, 30))
    note(b, lang, T(lang, "孔的边缘压住针（红线），\n靠摩擦卡死", "the hole edges press on the pins\n(red) and jam them by friction"), (XR + 5, YS[1] + 1.5), (30, -28))
    return f
def ball_wedge(lang):
    f, a, b = fig2(lang, T(lang, "① 解锁板顶开钢球：针自由滑动", "① Release plate holds the balls off: pins slide"), T(lang, "② 解锁板退开：钢球楔进窄缝，针被卡住", "② Release plate withdrawn: the balls wedge and hold the pins"))
    R = 0.95                                             # ball radius; the pocket above each pin narrows toward the rear (left): 1.2 high at x = XR+1, 3.0 high at x = XR+9
    for ax, on in ((a, False), (b, True)):
        base(ax, PUSH); pins(ax, PUSH)
        for y in YS:
            ax.add_patch(Polygon([(XR + 1, y + 1.55), (XR + 9, y + 1.55), (XR + 9, y + 4.55), (XR + 1, y + 2.75)], closed=True, fc="white", ec="k", lw=0.5, zorder=8))
            bx = XR + 4.1 if on else XR + 7.6; ax.add_patch(Circle((bx, y + 1.55 + R), R, fc="#d62728" if on else "0.6", ec="k", lw=0.4, zorder=10))
            if on: ax.plot([bx + R, XR + 8.9], [y + 2.5, y + 2.5], color="#c0392b", lw=0.7, zorder=9)
        xs = XR + 1.3 if on else XR + 5.9; rect(ax, xs, -HALF - 3.5, 0.7, 2 * HALF + 11, fc=BLUE, ec="k", lw=0.5, zorder=11); rect(ax, xs - 4, HALF + 7.5, 9, 5, fc="0.75", ec="k", lw=0.7, zorder=11)
        if on:
            for y in (YS[1], YS[3]): arrow(ax, (XR + LEN - 22, y + 5.4), (XR + LEN - 31, y + 5.4), c="k", lw=0.9)
    note(a, lang, T(lang, "每根针上面一条越往后越窄的斜槽，\n里面一颗小钢球", "above every pin a pocket that narrows toward\nthe rear, with a small steel ball in it"), (XR + 7.6, YS[0] + 2.6), (30, -28))
    note(a, lang, T(lang, "解锁板（蓝色）把钢球挡在宽的一头", "release plate (blue) keeps the balls at the wide end"), (XR + 6.2, HALF + 6), (30, 30))
    note(b, lang, T(lang, "鱼往回推针，钢球被带进窄缝，越楔越紧；\n不通气也一直锁着", "when the fish pushes a pin back the ball is dragged into\nthe narrow end and wedges; it stays locked without air"), (XR + 4.1, YS[1] + 2.6), (30, -28))
    return f
def balloon(lang):
    f, a, b = fig2(lang, T(lang, "① 放气：针先滑动贴合鱼", "① Vented: the pins first slide and conform"), T(lang, "② 充气：针上的气球鼓起来，填满空隙", "② Inflated: balloons on the pins swell and fill the gaps"))
    for ax, on in ((a, False), (b, True)):
        base(ax, PUSH); pins(ax, PUSH)
        for y, p in zip(YS, PUSH):
            tip = XR + LEN - p; ax.add_patch(Ellipse((tip - 9, y), 13, 6.6 if on else 3.9, fc=TEAL, ec="k", lw=0.5, zorder=8, alpha=0.95))
            ax.plot([XR - CH - 1, tip - 4], [y, y], color=AIR, lw=0.9, zorder=9)
        ax.plot([XR - CH - 3.2, XR - CH - 3.2], [-HALF, HALF + 8], color=AIR, lw=2.2, zorder=9)
    note(a, lang, T(lang, "每根针靠近针尖的地方套一个小气球", "a small balloon sleeve near the tip of every pin"), (XR + LEN - PUSH[0] - 9, YS[0] - 1.8), (30, -28))
    note(a, lang, T(lang, "针是空心的，气从后面进", "hollow pins, air enters from behind"), (XR - CH - 3.2, HALF + 7), (-30, 31))
    note(b, lang, T(lang, "气球互相挤住，也挤住鱼；\n这不是锁针，是把空隙填满", "the balloons press on each other and on the fish;\nthis fills the gaps rather than locking the pins"), (XR + LEN - PUSH[1] - 9, YS[1] - 3.2), (30, -28))
    return f

for name, fn in (("spring", spring_only), ("brake", brake), ("plate", plate_lock), ("ball", ball_wedge), ("balloon", balloon)):
    for lang in ("zh", "en"):
        p = os.path.join(OUT, f"lock_{name}_{lang}.png"); f = fn(lang); f.savefig(p, facecolor="white"); plt.close(f)
        from PIL import Image, ImageChops
        im = Image.open(p).convert("RGB"); bb = ImageChops.difference(im, Image.new("RGB", im.size, "white")).getbbox(); m = 28
        im.crop((max(0, bb[0] - m), max(0, bb[1] - m), min(im.width, bb[2] + m), min(im.height, bb[3] + m))).save(p, optimize=True)
    print("wrote", name, flush=True)
