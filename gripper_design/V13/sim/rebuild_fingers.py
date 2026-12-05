"""V12 finger meshes for the sim, one set per configuration (rails / springpins / pad):
visual = finger + the rigid parts of the lower-bay module + the upper cover; collision = finger with both bays filled (+ the spring body block), CoACD hulls."""
import os, sys, glob, numpy as np, trimesh, coacd
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "cad"))
import cadquery as cq, model as M
A = os.path.join(HERE, "assets")
def export(wp, name, tol=0.1, ang=0.1):
    p = f"{A}/{name}.stl"; cq.exporters.export(wp, p, tolerance=tol, angularTolerance=ang); m = trimesh.load(p, force="mesh"); m.apply_scale(0.001); m.export(p); return m
def redo(name, mesh):
    for p in glob.glob(f"{A}/{name}_c*.stl"): os.remove(p)
    parts = coacd.run_coacd(coacd.Mesh(mesh.vertices, mesh.faces), threshold=0.01, max_convex_hull=64, preprocess_mode="auto"); names = []
    for i, (v, f) in enumerate(parts): trimesh.Trimesh(v, f).export(f"{A}/{name}_c{i:02d}.stl"); names.append(f"{name}_c{i:02d}")
    open(f"{A}/{name}_hulls.txt", "w").write("\n".join(names)); print(name, len(names), "hulls", flush=True)
RIGID = ("cover", "spfront", "spbody", "spcover", "padback", "cbfront", "sucplate")
for cfg in (sys.argv[1:] or list(M.CONFIGS)):
    for s, nm in ((-1, "L"), (1, "R")):
        vis = M.finger(s); col = M.finger(s)
        for k, v in M.modules(s, cfg).items():
            if k[:-1] in RIGID: vis = vis.union(v)
        for i, kind in enumerate(M.CONFIGS[cfg]):                      # collision: bays filled solid, spring body as one block
            blk = cq.Workplane("XY").box(M.FIN_T, M.BAY_W, M.BAY_H, centered=(False, True, False)).translate((M.ARM_IN - M.FIN_T, 0, M.BAY_Z[i]))
            if kind in ("springpins", "combo"): blk = blk.union(cq.Workplane("XY").box(M.SP_CH + M.SP_COVER, M.BAY_W, M.BAY_H, centered=(False, True, False)).translate((M.ARM_IN - M.FIN_T - M.SP_CH - M.SP_COVER, 0, M.BAY_Z[i])))
            col = col.union(blk.mirror("YZ") if s > 0 else blk)
        export(vis, f"finger_{nm}_{cfg}"); c = export(col, f"fingercol_{nm}_{cfg}", 0.25, 0.3); redo(f"fc_{nm}_{cfg}", c); os.remove(f"{A}/fingercol_{nm}_{cfg}.stl")
print("DONE")
