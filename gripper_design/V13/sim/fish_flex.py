"""Tetrahedral soft fish for MuJoCo flex: slices along the body, each = centre node + NR rim nodes sampled from the real mesh outline
(pectoral/dorsal fins clipped to the fin-trimmed section size: a real fish folds them), prisms between slices split into 3 tets.
Writes assets/fish_flex.msh (gmsh 2.2) + assets/fish_flex_layout.txt (slice z, node index of the centre). Mesh frame as fish75.stl (metres)."""
import numpy as np, trimesh
A = "assets"; NR = 12; ZS = np.r_[0.004, np.arange(0.024, 0.585, 0.024), 0.589]
V = trimesh.load(f"{A}/fish75.stl", force="mesh").vertices; T = np.loadtxt(f"{A}/fish75_sections.txt")
ip = lambda z, k: np.interp(z, T[:, 0], T[:, k])
nodes = []; cidx = []
for z in ZS:
    cx, cy, w, h = ip(z, 1), ip(z, 2), ip(z, 3), ip(z, 4); P = V[np.abs(V[:, 2] - z) < 0.007][:, :2] - [cx, cy]
    ang = np.arctan2(P[:, 1], P[:, 0]); rad = np.hypot(P[:, 0], P[:, 1]); r = np.full(NR, np.nan)
    for j in range(NR):
        a0 = -np.pi + 2 * np.pi * j / NR; k = np.abs((ang - a0 + np.pi) % (2 * np.pi) - np.pi) < np.pi / NR
        if k.sum() >= 3:
            lim = 1.05 / np.sqrt((np.cos(a0) / (w / 2)) ** 2 + (np.sin(a0) / (h / 2)) ** 2)      # trimmed ellipse radius in this direction
            r[j] = min(np.percentile(rad[k], 90), lim)
    if np.isnan(r).all(): r[:] = 0.004
    for j in np.where(np.isnan(r))[0]: r[j] = np.nanmean(r)
    r = np.maximum(r, 0.004); cidx.append(len(nodes)); nodes.append([cx, cy, z])
    for j in range(NR):
        a0 = -np.pi + 2 * np.pi * j / NR; nodes.append([cx + r[j] * np.cos(a0), cy + r[j] * np.sin(a0), z])
N = np.array(nodes); tets = []
for i in range(len(ZS) - 1):
    c0, c1 = cidx[i], cidx[i + 1]
    for j in range(NR):
        a0, b0, a1, b1 = c0 + 1 + j, c0 + 1 + (j + 1) % NR, c1 + 1 + j, c1 + 1 + (j + 1) % NR
        for t in ((c0, a0, b0, c1), (a0, b0, c1, a1), (b0, c1, a1, b1)):
            p = N[list(t)]; vol = np.dot(np.cross(p[1] - p[0], p[2] - p[0]), p[3] - p[0])
            if abs(vol) < 1e-12: continue
            tets.append(t if vol > 0 else (t[1], t[0], t[2], t[3]))
tets = np.array(tets); vols = np.array([np.dot(np.cross(N[t[1]] - N[t[0]], N[t[2]] - N[t[0]]), N[t[3]] - N[t[0]]) / 6 for t in tets])
with open(f"{A}/fish_flex.msh", "w") as f:
    f.write("$MeshFormat\n2.2 0 8\n$EndMeshFormat\n$Nodes\n%d\n" % len(N))
    for i, p in enumerate(N): f.write("%d %.6f %.6f %.6f\n" % (i + 1, *p))
    f.write("$EndNodes\n$Elements\n%d\n" % len(tets))
    for i, t in enumerate(tets): f.write("%d 4 2 0 1 %d %d %d %d\n" % (i + 1, *(t + 1)))
    f.write("$EndElements\n")
np.savetxt(f"{A}/fish_flex_layout.txt", np.c_[ZS, cidx], fmt="%.4f %d", header=f"slice z (m), centre node index; each slice = centre + {NR} rim nodes")
np.save(f"{A}/fish_flex_nodes.npy", N)
print(f"{len(N)} nodes, {len(tets)} tets, volume {vols.sum()*1000:.2f} L (rigid mesh 3.70 L), min tet {vols.min()*1e9:.0f} mm3")
