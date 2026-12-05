"""V13 renders: the four configurations, open, plus a 2x2 montage. Output ../renders/"""
import sys, os; HERE = os.path.dirname(os.path.abspath(__file__)); os.chdir(HERE); sys.path.insert(0, HERE)
import numpy as np, render_v5 as R, render_pretty as P
from PIL import Image, ImageDraw, ImageFont
M = R.M; C = R.C; RD = os.path.join(HERE, "..", "renders"); os.makedirs(RD, exist_ok=True)
COL = {"cover": C["plate"], "spfront": C["housing"], "spbody": C["housing"], "spcover": C["plate"], "cbfront": C["housing"], "pins": C["pins"], "pincaps": C["fit"], "sucplate": C["housing"], "cups": C["caps"]}
NAME = {"springpins": "1  spring-pin module (main)", "suction": "2  suction module", "rails": "3  bare (covers only)", "both": "4  spring pins + suction (combined)"}
def items(gap, cfg):
    it = [(R.cq_mesh(M.gripper_body()), C["body"], 1), (R.cq_mesh(M.adapter_plate()), C["adapter"], 1), (R.cq_mesh(M.flange_stub()), C["flange"], 1)]
    ft = M.fittings(); it += [(R.cq_mesh(ft["fit"]), C["fit"], 1), (R.cq_mesh(ft["tube"]), C["tube"], 1)]
    for s in (-1, 1):
        off = (s * gap / 2, 0, 0); it += [(R.cq_mesh(M.finger_plate(s), off), C["plate"], 1), (R.cq_mesh(M.finger(s), off), C["finger"], 1)]
        for k, v in M.modules(s, cfg).items():
            key = k[:-1]
            if key in COL: it.append((R.cq_mesh(v, off), COL[key], 1))
    ml = M.module_lines(gap, cfg)
    if ml is not None: it.append((R.cq_mesh(ml), C["brake"], 1))
    return it
tiles = []
for cfg in M.CONFIGS:
    it = items(M.GAP_OPEN, cfg)
    P.render(it, f"{RD}/V13_{cfg}_iso.png", az=-38, el=20, zoom=1.15); P.render(it, f"{RD}/V13_{cfg}_inside.png", az=-75, el=10, zoom=1.5); P.render(it, f"{RD}/V13_{cfg}_back.png", az=142, el=18, zoom=1.15)
    im = Image.open(f"{RD}/V13_{cfg}_iso.png").convert("RGB").resize((1200, 850)); d = ImageDraw.Draw(im)
    try: f = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 34)
    except Exception: f = ImageFont.load_default()
    d.text((30, 24), NAME[cfg], fill=(20, 20, 20), font=f); tiles.append(im)
mont = Image.new("RGB", (2400, 1700), "white")
for i, im in enumerate(tiles): mont.paste(im, ((i % 2) * 1200, (i // 2) * 850))
mont.save(f"{RD}/V13_four_configs.png"); print("DONE")
