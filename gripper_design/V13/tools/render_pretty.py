"""Presentation renders: PBR materials, shadows, SSAO, perspective camera, ground plane.
Run: python tools/render_pretty.py [scale=0.75]  -> cad/out/pretty_*.png"""
import os, sys, numpy as np, vtk
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import render_v5 as R
M, S, OUT = R.M, R.S, R.OUT

MAT = {  # colour, specular, specular power
    "body": ((0.78, 0.80, 0.84), 0.6, 40), "plate": ((0.66, 0.68, 0.72), 0.5, 30),
    "finger": ((0.13, 0.14, 0.16), 0.55, 40), "adapter": ((0.80, 0.82, 0.85), 0.7, 50), "brake": ((1.0, 0.5, 0.1), 0.4, 25),
    "fit": ((0.15, 0.15, 0.17), 0.3, 20), "tube": ((0.25, 0.60, 0.95), 0.3, 20),
    "flange": ((0.86, 0.87, 0.90), 0.5, 40), "fish": ((0.76, 0.72, 0.62), 0.15, 10),
    "caps": ((0.12, 0.55, 0.50), 0.1, 10), "housing": ((0.28, 0.29, 0.32), 0.2, 15),
    "pins": ((0.88, 0.89, 0.91), 0.8, 60), "keep": ((1, .2, .2), 0, 1), "table": ((0.94, 0.94, 0.93), 0.0, 1),
    "ice": ((0.88, 0.94, 0.98), 0.3, 10), "bin": ((0.62, 0.64, 0.68), 0.1, 10), "fish2": ((0.66, 0.63, 0.56), 0.15, 10),
}
COL2MAT = {tuple(np.round(v, 3)): k for k, v in R.C.items()}

def actor(V, F, mat, opacity=1.0):
    mp = vtk.vtkPolyDataMapper(); mp.SetInputData(R.poly(V, F)); a = vtk.vtkActor(); a.SetMapper(mp)
    col, spec, pw = MAT[mat]; p = a.GetProperty(); p.SetInterpolationToPhong(); p.SetColor(*col)
    p.SetAmbient(0.18); p.SetDiffuse(0.85); p.SetSpecular(spec); p.SetSpecularPower(pw); p.SetOpacity(opacity); return a

def render(items, path, az=-38, el=22, size=(2400, 1700), rot=None, ground=True, zoom=1.0, extra=(), focus_items=True):
    rw = vtk.vtkRenderWindow(); rw.SetOffScreenRendering(1); rw.SetSize(*size); rw.SetMultiSamples(8)
    r = vtk.vtkRenderer(); rw.AddRenderer(r)
    r.GradientBackgroundOn(); r.SetBackground(0.99, 0.99, 1.0); r.SetBackground2(0.80, 0.84, 0.90)
    r.SetUseSSAO(1); r.SetSSAORadius(30); r.SetSSAOBias(0.6); r.SetSSAOKernelSize(96); r.SSAOBlurOn()
    allV = []
    for (V, F), col, op in items:
        if rot is not None: V = V @ rot.T
        mat = COL2MAT.get(tuple(np.round(col, 3)), "finger")
        if mat == "keep": continue
        r.AddActor(actor(V, F, mat, op)); allV.append(V)
    A = np.vstack(allV); lo, hi = A.min(0), A.max(0)
    for e in extra:
        (V, F), mat = e[0], e[1]; op = e[2] if len(e) > 2 else 1.0
        r.AddActor(actor(V, F, mat, op))
    c = (lo + hi) / 2; d = np.linalg.norm(hi - lo)
    if ground:
        z = lo[2] - 2; g = np.array([[c[0]-3*d, c[1]-3*d, z], [c[0]+3*d, c[1]-3*d, z], [c[0]+3*d, c[1]+3*d, z], [c[0]-3*d, c[1]+3*d, z]])
        r.AddActor(actor(g, np.array([[0, 1, 2], [0, 2, 3]]), "table"))
    kit = vtk.vtkLightKit(); kit.SetKeyLightIntensity(1.0); kit.SetKeyToFillRatio(2.5); kit.SetKeyToHeadRatio(4); kit.SetKeyToBackRatio(3.5)
    kit.SetKeyLightElevation(45); kit.SetKeyLightAzimuth(-25); kit.AddLightsToRenderer(r)
    cam = r.GetActiveCamera(); cam.SetViewUp(0, 0, 1); cam.SetFocalPoint(*c)
    a_, e_ = np.radians(az), np.radians(el); dist = 2.8 * d
    cam.SetPosition(c[0] + dist*np.cos(e_)*np.sin(a_), c[1] - dist*np.cos(e_)*np.cos(a_), c[2] + dist*np.sin(e_)); cam.SetViewAngle(22)
    r.ResetCameraClippingRange(); cam.Zoom(zoom); r.ResetCameraClippingRange()
    rw.Render(); w = vtk.vtkWindowToImageFilter(); w.SetInput(rw); w.Update()
    pw = vtk.vtkPNGWriter(); pw.SetFileName(path); pw.SetInputConnection(w.GetOutputPort()); pw.Write(); print("wrote", path)

def table_slab(cx, cy, z, sx, sy, t=30):
    x0, x1, y0, y1, z0, z1 = cx - sx/2, cx + sx/2, cy - sy/2, cy + sy/2, z - t, z
    V = np.array([[x0,y0,z0],[x1,y0,z0],[x1,y1,z0],[x0,y1,z0],[x0,y0,z1],[x1,y0,z1],[x1,y1,z1],[x0,y1,z1]], float)
    F = np.array([[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]])
    return V, F

if __name__ == "__main__":
    # 1 empty gripper, open
    render(R.scene(M.GAP_OPEN), f"{OUT}/pretty_01_open.png")
    # 2 head-up, seated on the funnel, pin cage locked
    render(R.scene(202.0, push=10, keep=False, fish=R.head_up(202.0)), f"{OUT}/pretty_02_head_up.png", az=-32, el=14, zoom=1.15)
    render(R.scene(202.0, push=10, keep=False, fish=R.head_up(202.0)), f"{OUT}/pretty_03_head_up_low.png", az=-150, el=-18, zoom=1.3)
    # 3 tail-up, caged in the slot
    render(R.scene(M.GAP_CLOSED, keep=False, fish=R.tail_up()), f"{OUT}/pretty_04_tail_up.png", az=-32, el=14, zoom=1.15)
    # 4 fish lying flat on a table: gripper turned horizontal, collar slid over the head from the front
    rot = np.array([[0, 0, -1], [1, 0, 0], [0, -1, 0]], float)   # gripper x->world y, y->world -z, z->world -x
    items = R.scene(202.0, push=10, keep=False, fish=R.head_up(202.0))
    fishV = items[-1][0][0] @ rot.T; zt = fishV[:, 2].min()
    slab = table_slab(fishV[:, 0].mean(), fishV[:, 1].mean(), zt - 1, 1000, 500)
    render(items, f"{OUT}/pretty_05_lying_flat.png", az=-40, el=18, rot=rot, ground=False, zoom=1.1, extra=[(slab, "table")])
