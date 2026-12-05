"""Collect the page's images and animations from renders/ and results/ into web/img and web/media (JPEG stills, animated WebP)."""
import os, sys, glob
from PIL import Image
Image.MAX_IMAGE_PIXELS = None
HERE = os.path.dirname(os.path.abspath(__file__)); V = os.path.join(HERE, ".."); IMG = os.path.join(HERE, "img"); MED = os.path.join(HERE, "media"); os.makedirs(MED, exist_ok=True)
def jpg(src, dst, w=1600, q=86):
    im = Image.open(src).convert("RGB"); im.thumbnail((w, w * 2)); im.save(os.path.join(IMG, dst), quality=q, optimize=True, progressive=True)
def anim(src, dst, q=62, step=1, w=None):
    g = Image.open(src); fr = []; dur = g.info.get("duration", 60)
    for k in range(0, g.n_frames, step):
        g.seek(k); f = g.convert("RGB")
        if w and f.width > w: f = f.resize((w, round(f.height * w / f.width)), Image.LANCZOS)
        fr.append(f)
    out = os.path.join(MED, dst); fr[0].save(out, save_all=True, append_images=fr[1:], duration=dur * step, loop=0, quality=q, method=4)
    return os.path.getsize(out) // 1024
def grasp(run, tag, close=True):
    R = os.path.join(V, "results", run); print(tag, "full", anim(f"{R}/grasp.gif", f"{tag}_full.webp"), "KB")
    jpg(f"{R}/0_home_main.png", f"{tag}_start.jpg", 1280)
    if close and os.path.exists(f"{R}/closeup_A.gif"):
        for k in "AB": print(tag, "close", k, anim(f"{R}/closeup_{k}.gif", f"{tag}_close{k}.webp", q=70), "KB")
        for j in range(5): jpg(f"{R}/closing_A_{j}.png", f"{tag}_closing_A{j}.jpg", 960, 88)
        for st in ("2_seated", "3_closed", "4a_lift_axis", "4_lifted"):
            for cam in ("pinsA", "pinsB", "pinsC"):
                if os.path.exists(f"{R}/{st}_{cam}.png"): jpg(f"{R}/{st}_{cam}.png", f"{tag}_{st}_{cam}.jpg", 1400, 86)
if __name__ == "__main__":
    what = sys.argv[1:]
    if "static" in what:
        jpg(f"{V}/renders/V13_springpins_iso.png", "r_springpins_iso.jpg"); jpg(f"{V}/renders/V13_four_configs.png", "r_four_configs.jpg", 2000)
        jpg(f"{V}/renders/V13_springpins_inside.png", "r_springpins_inside.jpg"); jpg(f"{V}/renders/V13_springpins_back.png", "r_springpins_back.jpg")
        for p in glob.glob(f"{IMG}/part_*.png") + glob.glob(f"{IMG}/module_*.png") + glob.glob(f"{IMG}/pin_unit.png") + glob.glob(f"{IMG}/tool_exploded.png"):
            jpg(p, os.path.basename(p)[:-4] + ".jpg", 1800); os.remove(p)
    for a in what:
        if "=" in a: run, tag = a.split("="); grasp(run, tag)

def closeup_fast(run, tag, views="AB", dur=40, step=2, step_close=4):
    """Faster close-up animation: every 2nd frame, every 4th while the fingers close, 40 ms per frame (about 3x the speed of closeup_*.gif)."""
    R = os.path.join(V, "results", run); ph = [l.split(" ", 1)[1].strip() for l in open(f"{R}/closeup_phases.txt")]
    ic = ph.index("3 close"); i1 = max(i for i, p in enumerate(ph) if p.startswith(("4a", "3"))); i0 = max(0, ic - 60); i1 = min(len(ph) - 1, i1 + 50)
    for k in views:
        g = Image.open(f"{R}/closeup_{k}.gif"); assert g.n_frames == i1 - i0 + 1, (g.n_frames, i0, i1); fr = []; n = 0   # PIL merged the repeated hold frames at both ends into one each
        for j in range(i0, i1 + 1):
            st = step_close if ph[j] == "3 close" else step
            if n % st == 0: g.seek(j - i0); fr.append(g.convert("RGB"))
            n += 1
        fr = [fr[0]] * 5 + fr + [fr[-1]] * 10; out = os.path.join(MED, f"{tag}_close{k}.webp")
        fr[0].save(out, save_all=True, append_images=fr[1:], duration=dur, loop=0, quality=70, method=4)
        print(tag, k, len(fr), "frames,", round(len(fr) * dur / 1000, 1), "s,", os.path.getsize(out) // 1024, "KB")

def scene_fast(run, tag, dur=40, step=2, skip=8, q=66):
    """Faster whole-scene animation: drop most of the still opening frames, keep every 2nd frame, 40 ms per frame (about 3x the speed of grasp.gif)."""
    g = Image.open(os.path.join(V, "results", run, "grasp.gif")); fr = []
    for k in range(skip, g.n_frames, step): g.seek(k); fr.append(g.convert("RGB"))
    fr = fr + [fr[-1]] * 10; out = os.path.join(MED, f"{tag}_full.webp")
    fr[0].save(out, save_all=True, append_images=fr[1:], duration=dur, loop=0, quality=q, method=4)
    print(tag, "scene", len(fr), "frames,", round(len(fr) * dur / 1000, 1), "s,", os.path.getsize(out) // 1024, "KB")
