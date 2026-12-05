"""Shaded renders of the v5 gripper (with pneumatics + FR5 adapter) and the real catfish at a given scale.
Run:  python tools/render_v5.py [scale=0.75]   -> cad/out/v5_*.png"""
import os, sys
import numpy as np, vtk
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, "..", "cad"))
import model as M
from mesh3mf import body as load3mf
S = float(sys.argv[1]) if len(sys.argv) > 1 else 0.75
PINS = False
OUT = M.OUT; MF = os.path.join(HERE, "..", "fish_model", "3mf")

def poly(V, F):
    pts = vtk.vtkPoints(); [pts.InsertNextPoint(*p) for p in V]
    cells = vtk.vtkCellArray()
    for f in F: cells.InsertNextCell(3, [int(i) for i in f])
    pd = vtk.vtkPolyData(); pd.SetPoints(pts); pd.SetPolys(cells)
    n = vtk.vtkPolyDataNormals(); n.SetInputData(pd); n.SetFeatureAngle(40); n.Update(); return n.GetOutput()

def cq_mesh(wp, off=(0, 0, 0)):
    vs, fs = wp.val().tessellate(0.15)
    return np.array([[v.x, v.y, v.z] for v in vs]) + off, np.array(fs)

def pca(V):
    c = V.mean(0); _, _, Wt = np.linalg.svd(V - c, full_matrices=False); P = (V - c) @ Wt.T; return P - P.min(0)

def tail_mesh():
    _, V, F = load3mf(MF + "/Catfish Tail.3mf"); P = pca(V)
    L = P[:, 0].max()
    if np.ptp(P[P[:, 0] < 30, 2]) > np.ptp(P[P[:, 0] > L - 30, 2]): P[:, 0] = L - P[:, 0]   # fin tip at 0
    # wrist = thinnest spread (axis 1) between fin and cut
    xs = np.arange(60, L - 20, 4.0); sp = [np.ptp(P[np.abs(P[:, 0] - x) < 3, 1]) for x in xs]
    w = xs[int(np.argmin(sp))]; m = np.abs(P[:, 0] - w) < 3
    print(f"tail @{S}: wrist {np.ptp(P[m,1])*S:.0f} x {np.ptp(P[m,2])*S:.0f} mm, fin above wrist {w*S:.0f} mm, fin spread {P[:,1].max()*S:.0f}")
    zr = -M.FIN_DROP + M.FIN_T / 2
    T = np.c_[(P[:, 2] - P[m, 2].mean()), (P[:, 1] - P[m, 1].mean()), -(P[:, 0] - w)] * S + [0, 0, zr]
    print(f"  fin tip z = {T[:,2].max():.0f} (body bottom z = {M.FOOT_H:.0f}, foot bottom 0)")
    return T, F

def head_mesh(gap, push):
    """Head piece, snout up. In the 3MF the cut face lies on the build plate, so the body axis is build Z
    (snout at the top), X is left-right (184 mm at the cut) and Y is back-belly."""
    _, V, F = load3mf(MF + "/Catfish Head.3mf")
    L = V[:, 2].max()
    H = np.c_[V[:, 0] - (V[:, 0].min() + V[:, 0].max()) / 2, V[:, 1] - (V[:, 1].min() + V[:, 1].max()) / 2, V[:, 2] - L] * S
    H[:, 2] += -5.0                                   # snout tip 5 mm below the finger-plate feet
    tip = gap - 2 * (M.ARM_IN + M.STANDOFF + M.BLOCK_T + M.PIN_OUT - push)
    ring = M.RING_D + (gap - M.GAP_CLOSED)
    print(f"head @{S}: length {L*S:.0f} mm, snout z = -5, cut z = {H[:,2].min():.0f}; gap {gap:.0f} -> pin tips {tip:.0f} apart (push {push}), ring opening {ring:.0f}")
    for z in np.arange(M.MOD_Z0 + 5, M.MOD_Z0 + M.MOD_H, 20.0):
        m = np.abs(H[:, 2] - z) < 2.5
        if m.sum() > 5: print(f"   z {z:5.0f}: head width {np.ptp(H[m,0]):4.0f}, depth {np.ptp(H[m,1]):4.0f}")
    return H, F

C = dict(brake=(1.0, .5, .1), body=(.72, .72, .76), plate=(.6, .6, .65), finger=(.2, .45, .85), housing=(.35, .35, .4), comb=(.8, .6, .2),
         pins=(.92, .92, .92), caps=(.1, .65, .55), adapter=(.95, .72, .15), fit=(.15, .15, .15), tube=(.1, .55, .95),
         flange=(.85, .85, .88), fish=(.9, .52, .38), keep=(1, .2, .2))

def scene(gap, push=0.0, fish=None, keep=True):
    it = [(cq_mesh(M.gripper_body()), C["body"], 1), (cq_mesh(M.adapter_plate()), C["adapter"], 1),
          (cq_mesh(M.flange_stub()), C["flange"], 1)]
    ft = M.fittings(); it += [(cq_mesh(ft["fit"]), C["fit"], 1), (cq_mesh(ft["tube"]), C["tube"], 1)]
    if keep: it.append((cq_mesh(M.keepout()), C["keep"], .25))
    for s in (-1, 1):
        off = (s * gap / 2, 0, 0)
        it += [(cq_mesh(M.finger_plate(s), off), C["plate"], 1), (cq_mesh(M.finger(s), off), C["finger"], 1)]
        if PINS:
            pm = M.pin_module(s, push=push)
            it += [(cq_mesh(pm[k], off), C[k], 1) for k in ("housing", "comb", "pins", "caps")]
        else:
            cg = M.pin_cage(s, push=push)
            it += [(cq_mesh(cg["housing"], off), C["housing"], 1), (cq_mesh(cg["pins"], off), C["pins"], 1), (cq_mesh(cg["caps"], off), C["fit"], 1)]
    it.append((cq_mesh(M.brake_lines(gap)), C["brake"], 1))
    if fish is not None: it.append((fish, C["fish"], 1))
    return it

def shot(items, path, views, size=(1500, 1100)):
    rw = vtk.vtkRenderWindow(); rw.SetOffScreenRendering(1); rw.SetSize(size[0] * len(views), size[1]); rw.SetMultiSamples(8)
    for i, (az, el) in enumerate(views):
        r = vtk.vtkRenderer(); r.SetBackground(1, 1, 1); r.SetViewport(i / len(views), 0, (i + 1) / len(views), 1); rw.AddRenderer(r)
        for (V, F), col, op in items:
            mp = vtk.vtkPolyDataMapper(); mp.SetInputData(poly(V, F)); a = vtk.vtkActor(); a.SetMapper(mp)
            p = a.GetProperty(); p.SetColor(*col); p.SetOpacity(op); p.SetAmbient(.25); p.SetDiffuse(.75); p.SetSpecular(.1)
            r.AddActor(a)
        cam = r.GetActiveCamera(); cam.SetViewUp(0, 0, 1); cam.SetFocalPoint(0, 0, 0)
        a_, e_ = np.radians(az), np.radians(el)
        cam.SetPosition(np.cos(e_) * np.sin(a_), -np.cos(e_) * np.cos(a_), np.sin(e_)); cam.ParallelProjectionOn()
        r.ResetCamera(); cam.Zoom(1.25)
    rw.Render(); w = vtk.vtkWindowToImageFilter(); w.SetInput(rw); w.Update()
    pw = vtk.vtkPNGWriter(); pw.SetFileName(path); pw.SetInputConnection(w.GetOutputPort()); pw.Write(); print("wrote", path)

V3 = [(-35, 25), (0, 0), (90, 0)]       # iso from the port side, front (X-Z), side (Y-Z)

# ---- whole fish (tools/assemble_fish.py), frame X = left-right, Y = back/belly, Z = snout -> tail
W = np.load(os.path.join(HERE, "..", "fish_model", "whole_catfish_100.npz")); WV, WF = W["V"] * S, W["F"]
LF = WV[:, 2].max()
def width(z, ax=0, tol=2.5):
    m = np.abs(WV[:, 2] - z) < tol; return np.ptp(WV[m, ax]) if m.sum() > 5 else 0
lip_z = -M.FIN_DROP + M.FIN_T + M.HOOK_UP            # funnel top
floor_z = -M.FIN_DROP + M.FIN_T                      # slot floor top

def head_up(gap, drop=0.0):
    """Snout up. The head (138 wide) is above the lip; the section behind it whose width equals the funnel-top
    opening rests on the lip. drop > 0 lowers the fish instead (approach pose: fish not yet seated)."""
    top_open = M.RING_D + 2 * M.FLARE + (gap - M.GAP_CLOSED)
    zs = np.arange(20, 0.5 * LF, 1.0); w = np.array([width(z) for z in zs])
    im = int(np.argmax(w)); j = im + int(np.argmax(w[im:] <= top_open)); z_seat = zs[j]; i = j   # narrowing behind the head
    floor_open = M.RING_D + (gap - M.GAP_CLOSED)
    zn = z_seat + (lip_z - floor_z)                   # section at the floor level
    print(f"head-up @gap {gap:.0f}: lip opening {top_open:.0f} x {M.SLOT_L + 2*M.FLARE:.0f}; seat {z_seat:.0f} mm behind the snout (width {w[i]:.0f}); "
          f"floor opening {floor_open:.0f} x {M.SLOT_L:.0f} vs body there {width(zn):.0f} x {width(zn,1):.0f}; snout top z = {lip_z + z_seat:.0f} (body bottom {M.FOOT_H:.0f})")
    V = np.c_[WV[:, 0], WV[:, 1], lip_z - (WV[:, 2] - z_seat) - drop]
    return V, WF

def tail_up():
    """Tail up, caudal fin across X (gripper yawed 90 deg to the fish). Wrist = thinnest height in the tail region."""
    zs = np.arange(0.7 * LF, LF - 30, 1.0); h = np.array([width(z, 1) for z in zs]); zw = zs[int(np.argmin(h))]
    print(f"tail-up: wrist {zw:.0f} mm from snout: {width(zw):.0f} wide x {h.min():.0f} high; fin spread {max(width(z,1) for z in np.arange(zw, LF, 2.0)):.0f} across the {M.RING_D:.0f} mm slot; "
          f"fin tip z = {floor_z + (LF - zw):.0f} (body bottom {M.FOOT_H:.0f})")
    V = np.c_[WV[:, 1], WV[:, 0], floor_z + (WV[:, 2] - zw)]     # x <- back/belly, y <- left/right
    return V, WF

if __name__ == "__main__":
    HG = M.GAP_CLOSED + (width(0, 0) and 40)      # floor edges stop on the 100 mm neck -> gap ~202
    shot(scene(M.GAP_OPEN), f"{OUT}/v6_open.png", V3)
    shot(scene(M.GAP_OPEN, keep=False, fish=head_up(202.0, drop=60)), f"{OUT}/v6_approach_open_fish{int(S*100)}.png", V3)
    shot(scene(202.0, push=6, keep=False, fish=head_up(202.0)), f"{OUT}/v6_head_up_fish{int(S*100)}.png", V3)
    shot(scene(M.GAP_CLOSED, keep=False, fish=tail_up()), f"{OUT}/v6_tail_up_fish{int(S*100)}.png", V3)
    shot(scene(202.0, push=6, keep=False, fish=head_up(202.0)), f"{OUT}/v6_head_up_closeup.png", [(-35, 20), (-35, -30)], size=(1200, 1600))
