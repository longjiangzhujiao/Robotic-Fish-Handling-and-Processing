"""Grasp test: FR5 + v6 gripper picks the 75 % catfish out of the bucket by the head (snout up).
Phases: home -> above fish -> descend (cup around the neck) -> close -> lift. Reports reach, contacts, joint limits, fish height.
Usage: MUJOCO_GL=egl python run_grasp.py  -> out/*.png, out/grasp.gif, printed report"""
import os, sys, numpy as np, mujoco
from build_scene import RIM_Z, WRIST_Z as WRIST, P_SUPPLY, GRIP_N
from PIL import Image
from scipy.spatial.transform import Rotation as Rot
POSE = sys.argv[1] if len(sys.argv) > 1 and sys.argv[1] in ("head", "tail", "side") else "head"   # head: snout up, cup around the neck; tail: tail up, cup around the wrist, fin caged
TAG = os.environ.get("SCENE_TAG", ""); OUTD = os.path.join("..", "results", f"{POSE}{TAG}"); os.makedirs(OUTD, exist_ok=True)
SCENE = os.environ.get("SCENE", "side" if POSE == "side" else "duo")   # duo: head-up and tail-up fish in the same bucket
CLOSE = os.environ.get("CLOSEUP", "0") == "1"      # extra cameras riding on the gripper, ice / bucket hidden in them: shows what the pins do
if CLOSE:
    _x = open(f"scene_{SCENE}{TAG}.xml").read(); _k = _x.index('<site name="tcp"')
    _x = _x[:_k] + '<body name="pinfocus" pos="0 0 -0.130"/><camera name="pinsA" pos="0 -0.43 -0.125" xyaxes="1 0 0 0 0 1" fovy="42"/><camera name="pinsB" pos="0.27 -0.33 -0.03" mode="targetbody" target="pinfocus" fovy="42"/><camera name="pinsC" pos="0.0 -0.30 -0.42" mode="targetbody" target="pinfocus" fovy="42"/>' + _x[_k:]
    _x = _x.replace('<site name="tcp"', '<body name="showfocus" pos="0 0 -0.35"/><site name="tcp"', 1)      # "show": a closer world camera that follows the gripper (for the page's whole-scene animations)
    _x = _x.replace('<camera name="main"', '<camera name="show" pos="1.22 -0.85 0.28" fovy="42" mode="targetbody" target="showfocus"/><camera name="main"', 1)
    m = mujoco.MjModel.from_xml_string(_x)
else: m = mujoco.MjModel.from_xml_path(f"scene_{SCENE}{TAG}.xml")
GIFCAM = os.environ.get("GIF_CAM", "main") if CLOSE else "main"; GW, GH = (800, 500) if GIFCAM == "main" else (960, 600)
d = mujoco.MjData(m)
OPT_ALL = mujoco.MjvOption(); OPT_ALL.geomgroup[3] = 1; OPT_CUT = mujoco.MjvOption(); CL = []; PH = ["start"]; CL_EVERY = [25]
if CLOSE:
    for g in range(m.ngeom):
        b = m.geom_bodyid[g]
        if b == 0 or m.body(b).name.startswith("ice"): m.geom_group[g] = 3     # world (floor, bucket, pedestal, packed ice) and loose ice: hidden in the close-up cameras only
TR = []; TRACE_FN = [None]          # (phase, sim time, grasp point in the gripper frame) every 50 ms once the fingers start closing: shows WHEN the fish slips
def trace():
    if TRACE_FN[0] is not None: TR.append((PH[0], d.time, TRACE_FN[0]()))
def clframe():
    CL.append((PH[0], frame("pinsA", 960, 600), frame("pinsB", 960, 600)))
FISH = f"fish_{POSE}"; ST = lambda n: f"{POSE}_{n}"
def nm_(b): return "ice" if b.startswith("ice") else ("pins_" + b[3] if b.startswith("pin") else ("fish" if b == FISH else b))
ARM = [m.joint(f"j{i}").id for i in range(1, 7)]; QA = [m.jnt_qposadr[j] for j in ARM]; DA = [m.jnt_dofadr[j] for j in ARM]
FX = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_FLEX, FISH); V0 = m.flex_vertadr[FX]; NV = m.flex_vertnum[FX]; LAY = np.loadtxt("assets/fish_flex_layout.txt"); ZSL = LAY[:, 0]; CI = LAY[:, 1].astype(int)
def fv(): return d.flexvert_xpos[V0:V0 + NV]                      # current node positions of the target (soft) fish
def cen(z):                                                         # body-centre point at distance z from the snout (interpolated centre nodes)
    X = fv()[CI]; return np.array([np.interp(z, ZSL, X[:, k]) for k in range(3)])
def frame_at(z):                                                    # local fish frame at z: columns = left-right, back->belly, snout->tail
    i = int(np.argmin(np.abs(ZSL - z))); X = fv(); c = CI[i]; ez = cen(z + 0.03) - cen(z - 0.03); ez /= np.linalg.norm(ez)
    ex = X[c + 1 + 6] - X[c + 1 + 0]; ex -= ez * (ex @ ez); ex /= np.linalg.norm(ex); return np.c_[ex, np.cross(ez, ex), ez]
def cside(c, k):                                                    # body name of contact side k (flex elements have geom id -1)
    if c.geom[k] >= 0: return "packed_ice" if (m.geom_contype[c.geom[k]] == 8 and m.geom_bodyid[c.geom[k]] == 0) else nm_(m.body(m.geom_bodyid[c.geom[k]]).name)
    return "fish" if c.flex[k] == FX else "otherfish"
GRIP = m.actuator("grip").id
PIN_DOFS = [m.jnt_dofadr[j] for j in range(m.njnt) if m.joint(j).name.startswith("pin")]
PIN_Q = [m.jnt_qposadr[j] for j in range(m.njnt) if m.joint(j).name.startswith("pin")]
LOG = []

def log(*a):
    s = " ".join(str(x) for x in a); print(s); LOG.append(s)

def reset():
    mujoco.mj_resetData(m, d)
    d.qpos[QA] = [0.0, -1.75, -1.0, -1.95, 1.57, -1.57]
    d.ctrl[:6] = d.qpos[QA]; d.ctrl[GRIP] = 0.05   # facing +x, tool pointing down; d.ctrl[:6] = d.qpos[QA]; d.ctrl[GRIP] = 0.05
    for a in ("fL", "fR"): d.qpos[m.jnt_qposadr[m.joint(a).id]] = 0.05
    m.dof_frictionloss[PIN_DOFS] = 0.0          # pin brake off: pins slide freely during the approach
    mujoco.mj_forward(m, d)

def ik(target_pos, target_R, iters=300, tol=1e-4):
    """Damped least squares on the tcp site, arm joints only. target_R: 3x3 rotation of the tcp frame."""
    sid = m.site("tcp").id; q = d.qpos[QA].copy()
    for it in range(iters):
        mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d)
        p = d.site_xpos[sid]; Rc = d.site_xmat[sid].reshape(3, 3)
        ep = target_pos - p; eR = Rot.from_matrix(target_R @ Rc.T).as_rotvec()        # exact axis-angle error (world frame); non-zero for a 180-deg flip
        e = np.r_[ep, eR]
        if np.linalg.norm(ep) < tol and np.linalg.norm(eR) < 1e-3: return True, it
        Jp = np.zeros((3, m.nv)); Jr = np.zeros((3, m.nv)); mujoco.mj_jacSite(m, d, Jp, Jr, sid)
        J = np.r_[Jp[:, DA], Jr[:, DA]]
        dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), np.r_[e[:3], 0.5 * e[3:]])
        q = d.qpos[QA] + np.clip(dq, -0.2, 0.2)
        lo, hi = m.jnt_range[ARM, 0], m.jnt_range[ARM, 1]; q = np.clip(q, lo + 0.02, hi - 0.02)
        d.qpos[QA] = q
    return False, iters

WATCH = {"eq": [], "z": 0.0, "on": False, "refrozen": False}
def guard():
    """The packed ice is rigid: the upright fish does not collide with the bed (it is frozen INTO it), so once its hold is released a fish that the
    gripper is not carrying would fall straight through. If the grasp point sinks 20 mm below where it was at release, the hold is switched back on."""
    if WATCH["on"] and cen(WATCH["gz"])[2] < WATCH["z"] - 0.020:
        for e in WATCH["eq"]: d.eq_active[e] = 1
        WATCH["on"] = False; WATCH["refrozen"] = True; log("  fish not carried (grasp point sank 20 mm): it stays frozen in the packed ice")
def settle(steps, grip=None, record=None, every=50):
    for k in range(steps):
        if grip is not None: d.ctrl[GRIP] = grip
        mujoco.mj_step(m, d)
        if k % 20 == 0: guard()
        if record is not None and k % every == 0: record.append(frame(GIFCAM, GW, GH))
        if k % 50 == 0: trace()
        if CLOSE and record is not None and k % CL_EVERY[0] == 0: clframe()

def frame(cam, w=1280, h=800):
    r = frame.r.get((w, h)) or mujoco.Renderer(m, h, w); frame.r[(w, h)] = r
    r.update_scene(d, camera=cam, scene_option=(OPT_CUT if cam.startswith("pins") else OPT_ALL)); return r.render()
frame.r = {}

def snap(name):
    for cam in ("main", "close", "side", "top"):
        Image.fromarray(frame(cam)).save(f"{OUTD}/{name}_{cam}.png")
    if CLOSE:
        for cam in ("pinsA", "pinsB", "pinsC", "show"): Image.fromarray(frame(cam, 1600, 1000)).save(f"{OUTD}/{name}_{cam}.png")

def contacts(tag):
    pairs = {}; Rg = d.xmat[m.body("gripper").id].reshape(3, 3); pg = d.xpos[m.body("gripper").id]; det = []
    for i in range(d.ncon):
        c = d.contact[i]; b1, b2 = cside(c, 0), cside(c, 1)
        if ({"ice", "packed_ice"} & {b1, b2}) and not ({b1, b2} & {"finger_L", "finger_R", "gripper", "pins_L", "pins_R"}): continue
        if b1 == b2: continue
        key = tuple(sorted((b1, b2))); pairs[key] = pairs.get(key, 0) + 1
        if ({b1, b2} & {"finger_L", "finger_R", "gripper"}) and "ice" not in (b1, b2) and len(det) < 6: det.append(f"      {b1} <-> {b2} at gripper-frame {np.round(Rg.T @ (c.pos - pg) * 1000).astype(int)} mm")
    log(f"  [{tag}] contacts: {pairs}")
    for s_ in det: log(s_)
    bad = {k: v for k, v in pairs.items() if "world" in k and ({"finger_L", "finger_R", "gripper"} & set(k) or any("link" in x for x in k))}
    if bad: log(f"  [{tag}] !! tool or arm touching the bucket wall / floor / pedestal: {bad}"); STAT["wall"].append(tag)
    return pairs

def joint_report(tag):
    q = d.qpos[QA]; lo, hi = m.jnt_range[ARM, 0], m.jnt_range[ARM, 1]
    marg = np.minimum(q - lo, hi - q); log(f"  [{tag}] joints deg {np.degrees(q).round(1)}, min margin to limit {np.degrees(marg.min()):.1f} deg")

def ik_best(pos, R, tries=30):
    """IK from the current pose; if it fails, random restarts and keep the solution closest to the current joints."""
    q0 = d.qpos[QA].copy(); ok, it = ik(pos, R, iters=400)
    if ok: return True, it, d.qpos[QA].copy()
    rng = np.random.default_rng(1); lo, hi = m.jnt_range[ARM, 0], m.jnt_range[ARM, 1]; best = None
    for flip in (1, -1):                      # the two fingers are symmetric: a 180 deg turn about the tool axis is the same grasp
        Rt = R @ np.diag([flip, flip, 1.0])
        for k in range(tries):
            d.qpos[QA] = q0 if k == 0 else rng.uniform(lo + 0.1, hi - 0.1); ok, it = ik(pos, Rt, iters=400)
            if ok:
                dist = np.abs(d.qpos[QA] - q0).sum()
                if best is None or dist < best[0]: best = (dist, d.qpos[QA].copy(), it)
    if best is None: d.qpos[QA] = q0; return False, 0, q0
    return True, best[2], best[1]

def move_to(pos, R, steps=600, grip=None, record=None, tag=""):
    PH[0] = tag
    q0 = d.qpos[QA].copy(); ok, it, qt = ik_best(pos, R); d.qpos[QA] = q0; mujoco.mj_forward(m, d)
    log(f"{tag}: IK {'ok' if ok else 'FAILED'} in {it} iters, target tcp {np.round(pos,3)}")
    for k in range(steps):
        a = min(1.0, k / (0.7 * steps)); d.ctrl[:6] = q0 + a * (qt - q0)
        if grip is not None: d.ctrl[GRIP] = grip
        mujoco.mj_step(m, d)
        if k % 20 == 0: guard()
        if record is not None and k % 50 == 0: record.append(frame(GIFCAM, GW, GH))
        if k % 50 == 0: trace()
        if CLOSE and record is not None and k % 25 == 0: clframe()
    err = np.linalg.norm(d.site("tcp").xpos - pos)
    # steady-state sag under the 3.7 kg fish: up to 3 correction passes, re-solving IK for the target shifted by the measured error
    for k in range(3):
        if err < 0.003 or not ok: break
        shift = pos - d.site("tcp").xpos; q1 = d.qpos[QA].copy(); okc, _, qc = ik_best(pos + shift, R); d.qpos[QA] = q1; mujoco.mj_forward(m, d)
        if not okc: break
        for s_ in range(300):
            a = min(1.0, s_ / 200); d.ctrl[:6] = q1 + a * (qc - q1)
            if grip is not None: d.ctrl[GRIP] = grip
            mujoco.mj_step(m, d)
            if record is not None and s_ % 50 == 0: record.append(frame(GIFCAM, GW, GH))
        err = np.linalg.norm(d.site("tcp").xpos - pos)
    log(f"  tcp error after move {err*1000:.1f} mm"); joint_report(tag); return ok

def tool_fish_force():
    """Sum of contact normal forces between the tool (gripper body / fingers, not the free pins) and the target fish, N."""
    f = np.zeros(6); tot = 0.0
    for i in range(d.ncon):
        c = d.contact[i]; b1, b2 = cside(c, 0), cside(c, 1)
        if "fish" in (b1, b2) and ({b1, b2} & {"finger_L", "finger_R", "gripper"}): mujoco.mj_contactForce(m, d, i, f); tot += abs(f[0])
    return tot

ICEBED = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "icebed"); ICE_BODIES = [b for b in range(m.nbody) if m.body(b).name.startswith("ice")]; STAT = {"ice_max": 0.0, "stop": None, "wall": []}
GB = [m.body(m.geom_bodyid[g]).name for g in range(m.ngeom)]; G_TOOL = np.array([x.startswith("finger") or x.startswith("pin") or x == "gripper" for x in GB])
G_ICE = np.array([x.startswith("ice") for x in GB]) | ((m.geom_contype == 8) & (m.geom_bodyid == 0))      # loose cubes + packed bed + packed ring
def tool_ice_force():
    """Sum of contact normal forces between the tool (fingers incl. module bodies, pins, gripper body) and the ice (loose cubes + packed bed + packed ring), N."""
    n = d.ncon
    if n == 0: return 0.0
    g = d.contact.geom[:n]; ok = (g[:, 0] >= 0) & (g[:, 1] >= 0); a = np.where(ok, g[:, 0], 0); b = np.where(ok, g[:, 1], 0)
    hit = ok & ((G_TOOL[a] & G_ICE[b]) | (G_TOOL[b] & G_ICE[a])); f = np.zeros(6); tot = 0.0
    for i in np.nonzero(hit)[0]: mujoco.mj_contactForce(m, d, int(i), f); tot += abs(f[0])
    return tot
def ice_surface(xy, r0=0.07, r1=0.24):
    Z = [d.xpos[b][2] for b in ICE_BODIES if r0 < np.hypot(*(d.xpos[b][:2] - xy)) < r1]
    return float(np.percentile(Z, 85) + 0.02) if Z else float("nan")
def near_axis(p0, p1, rad=0.12):
    """How many loose chunks sit within rad of the segment p0-p1 (the head axis)."""
    v = p1 - p0; L = np.linalg.norm(v); v = v / L; n = 0
    for b in ICE_BODIES:
        w = d.xpos[b] - p0; t = np.clip(w @ v, 0, L); n += np.linalg.norm(w - t * v) < rad
    return int(n)

def move_line(p1, R, steps_per_wp=20, grip=None, record=None, tag="", stop_force=None, stop_ice=None):
    """Straight tcp path from the current tcp position to p1 (orientation R held), incremental IK every 5 mm, then correction passes.
    stop_force: stop (and hold) as soon as the tool presses on the fish with more than this many N -- like a robot with collision/force limiting."""
    PH[0] = tag
    p0 = d.site("tcp").xpos.copy(); n = max(2, int(np.linalg.norm(p1 - p0) / 0.005)); log(f"{tag}: straight line {np.linalg.norm(p1-p0)*1000:.0f} mm in {n} waypoints")
    fails = 0; over = 0; over_i = 0; STAT["stop"] = None; FI = []
    for i in range(1, n + 1):
        p = p0 + (p1 - p0) * i / n; q_cur = d.qpos[QA].copy(); ok, it = ik(p, R, iters=400); qt = d.qpos[QA].copy(); d.qpos[QA] = q_cur; mujoco.mj_forward(m, d)
        if not ok: fails += 1
        for s_ in range(steps_per_wp):
            d.ctrl[:6] = qt
            if grip is not None: d.ctrl[GRIP] = grip
            mujoco.mj_step(m, d)
            if record is not None and (i * steps_per_wp + s_) % 50 == 0: record.append(frame(GIFCAM, GW, GH))
            if (i * steps_per_wp + s_) % 50 == 0: trace()
            if CLOSE and record is not None and (i * steps_per_wp + s_) % 25 == 0: clframe()
            if stop_ice is not None and s_ % 5 == 4:      # force "sensor": sampled every 5 ms, the stop trips on the 40 ms mean (was: 3 waypoints = 60 ms and 15 mm of extra travel, peaks of several hundred N)
                fi_ = tool_ice_force(); STAT["ice_max"] = max(STAT["ice_max"], fi_); FI.append(fi_)
                if len(FI) >= 8 and np.mean(FI[-8:]) > stop_ice: over_i = 3; break
        guard()
        over = over + 1 if (stop_force is not None and tool_fish_force() > stop_force) else 0
        fi = float(np.mean(FI[-8:])) if FI else 0.0
        if over == 1:
            Rg = d.xmat[m.body('gripper').id].reshape(3, 3); log(f"  first tool-fish force {tool_fish_force():.0f} N at waypoint {i}/{n}; tracking error in gripper frame {np.round(Rg.T @ (d.site('tcp').xpos - p)*1000).astype(int)} mm; tilt {np.degrees(np.arccos(np.clip(Rg[:,2]@R[:,2],-1,1))):.1f} deg"); contacts('first-touch')
        if (stop_force is not None and over >= 3) or over_i >= 3:
            STAT["stop"] = "fish" if (stop_force is not None and over >= 3) else "ice"
            # hold where we are (back the command off to the current tcp), do not press on the fish
            hold = d.site("tcp").xpos.copy(); q_cur = d.qpos[QA].copy(); ik(hold, R, iters=60); qt = d.qpos[QA].copy(); d.qpos[QA] = q_cur; mujoco.mj_forward(m, d)
            for s_ in range(300):
                d.ctrl[:6] = qt
                if grip is not None: d.ctrl[GRIP] = grip
                mujoco.mj_step(m, d)
            log(f"  contact stop ({STAT['stop']}) at waypoint {i}/{n}: tool-ice force was {fi:.0f} N, tool-fish force {tool_fish_force():.0f} N, tcp {((d.site('tcp').xpos - p1) @ R[:, 2])*1000:.0f} mm short of the target along the tool axis")
            joint_report(tag); return True
    for k in range(3):
        err = np.linalg.norm(d.site("tcp").xpos - p1)
        if err < 0.002: break
        q_cur = d.qpos[QA].copy(); ok, it = ik(p1 + (p1 - d.site("tcp").xpos), R, iters=60); qt = d.qpos[QA].copy(); d.qpos[QA] = q_cur; mujoco.mj_forward(m, d)
        for s_ in range(200):
            d.ctrl[:6] = qt
            if grip is not None: d.ctrl[GRIP] = grip
            mujoco.mj_step(m, d)
    err = np.linalg.norm(d.site("tcp").xpos - p1); Rc = d.site_xmat[m.site("tcp").id].reshape(3, 3); ang = [np.degrees(np.arccos(np.clip(Rc[:, k] @ R[:, k], -1, 1))) for k in range(3)]
    log(f"  tcp error after move {err*1000:.1f} mm, orientation error x/y/z {ang[0]:.1f}/{ang[1]:.1f}/{ang[2]:.1f} deg ({fails} waypoints without IK convergence)"); joint_report(tag); return fails == 0

# ---- approach directions (DIRECTION=<name>). Upright fish (head / tail): axial = along the fish axis, closing on the default faces;
#      axial90 = same, tool turned 90 deg (closes on the other pair of faces); vertical = straight down whatever the lean;
#      oblique30 / oblique60 / side90 = tool axis pitched that many deg away from the fish axis about the closing direction (90 = from the side).
#      Fish lying on its side: top = straight down just behind the head; mid = mid-body; tailstem = tail stem; yaw30 = tool turned 30 deg
#      about the vertical (misaligned); tilt25 = tool axis rolled 25 deg about the fish's long axis (one rail leads).
PRESET = {"axial": {}, "axial90": {"yaw": 90}, "vertical": {"maxt": 0}, "oblique30": {"pitch": 30}, "oblique60": {"pitch": 60}, "side90": {"pitch": 90},
          "top": {}, "mid": {"site": 0.33}, "tailstem": {"site": 0.45}, "yaw30": {"yaw": 30}, "tilt25": {"roll": 25}}
DIRN = os.environ.get("DIRECTION", ""); DP = PRESET[DIRN] if DIRN else {}

def still(max_steps=int(os.environ.get("STILL_MAX", "12000")), chunk=250, tol=0.0005):
    """Step until the target fish has stopped moving (largest node displacement over 0.25 s below tol = 2 mm/s), at least 2.5 s. Returns (steps, last movement)."""
    n = 0; prev = fv().copy(); mv = 1.0
    while n < max_steps:
        settle(chunk); n += chunk; cur = fv().copy(); mv = float(np.linalg.norm(cur - prev, axis=1).max()); prev = cur
        if n >= 2500 and mv < tol: break
    return n, mv

def reachable(p, R):
    q0 = d.qpos[QA].copy(); ok, it, q = ik_best(p, R); d.qpos[QA] = q0; mujoco.mj_forward(m, d); return ok

def main():
    reset(); frames = []
    nst, mv = still()                              # ice and soft fish at rest BEFORE recording and BEFORE the grasp target is read (the gif starts from a still scene)
    for _ in range(10): frames.append(frame(GIFCAM, GW, GH))
    snap("0_home"); log(f"[{POSE}{TAG}] scene {SCENE}: ice settled, soft fish at rest after {nst/1000:.1f} s (last movement {mv*1000:.2f} mm per 0.25 s); target {FISH}; direction {DIRN or 'default'}")
    up = np.array([0, 0, 1.0]); SHIFT = float(os.environ.get("GRASP_SHIFT", "0")) / 1000; TYAW = np.radians(float(os.environ.get("TOOL_YAW", DP.get("yaw", 0))))
    PITCH_T = float(os.environ.get("TOOL_PITCH", DP.get("pitch", 0))); ROLL_T = float(os.environ.get("TOOL_ROLL", DP.get("roll", 0)))
    STRAT = os.environ.get("STRATEGY", "direct"); ICE_LIM = float(os.environ.get("ICE_LIMIT_N", "80"))
    if POSE == "head":
        neck = cen(0.18 + SHIFT); ax = cen(0.10) - cen(0.18); ax /= np.linalg.norm(ax)      # gripper z = head centreline (as the soft head actually sits now)
        F = frame_at(0.18); lr = F[:, 0] - ax * (F[:, 0] @ ax); lr /= np.linalg.norm(lr)     # closing = fish left-right
        seat = neck + ax * 0.008; gz = 0.18 + SHIFT; carry = 0.50; log("  head-up: rails under the shoulders, head in the pin cage")
        zr, zp = 0.217 + SHIFT, 0.211 + SHIFT; SEG = (0.18, 0.0)          # fish-axis stations (from the snout) of the rail centre / of the pin-field centre for a side-type grasp
    elif POSE == "tail":
        gz = WRIST - 0.036 + SHIFT; ax = cen(0.56) - cen(WRIST); ax /= np.linalg.norm(ax)   # gripper z = tail centreline, pointing to the tail tip
        F = frame_at(WRIST); lr = F[:, 1] - ax * (F[:, 1] @ ax); lr /= np.linalg.norm(lr)    # closing = fish back-belly
        seat = cen(gz) + ax * 0.040; carry = 0.62; log(f"  tail-up: rails on the body taper {(WRIST-gz)*1000:.0f} mm below the wrist (NOT on the fin), peduncle + fin in the pin cage")
        zr, zp = gz - 0.005, 0.500 + SHIFT; SEG = (WRIST - 0.036, 0.585)
    else:
        gz = float(DP.get("site", 0.195)) + SHIFT; ax = up.copy(); F = frame_at(gz); lr = F[:, 1] - up * (F[:, 1] @ up); lr /= np.linalg.norm(lr)   # closing = back-belly, horizontal
        fa = F[:, 2] - up * (F[:, 2] @ up); fa /= np.linalg.norm(fa)                                                                                # the fish's long axis, horizontal
        if ROLL_T:
            Rr = Rot.from_rotvec(fa * np.radians(ROLL_T))
            if Rr.apply(up)[0] > 0: Rr = Rr.inv()                      # lean the tool toward the robot side
            ax = Rr.apply(up); lr = Rr.apply(lr); log(f"  tool axis rolled {ROLL_T:.0f} deg about the fish's long axis (one rail leads)")
        c = cen(gz); DEPTH = float(os.environ.get("SIDE_DEPTH", "42")) / 1000; seat = c + ax * (0.040 - DEPTH); carry = 0.22; SEG = (gz - 0.06, gz + 0.06)
        log(f"  side grasp at {gz*1000:.0f} mm from the snout, rail top {DEPTH*1000:.0f} mm below the body mid-plane (rails plough through the loose ice under the fish)")
    axf = ax.copy()                                                    # the fish axis (upright poses) / the vertical (side pose): the pull-out direction
    if TYAW: lr = np.cos(TYAW) * lr + np.sin(TYAW) * np.cross(ax, lr); log(f"  tool turned {np.degrees(TYAW):.0f} deg about its axis (other faces / misalignment)")
    MAXT = np.radians(float(os.environ.get("TOOL_MAXTILT", DP.get("maxt", 90)))); tilt = np.arccos(np.clip(ax @ up, -1, 1))
    if POSE != "side" and tilt > MAXT:       # do NOT follow the fish's lean: come in at most MAXT from vertical, in the plane of the lean (0 = straight down)
        k = np.cross(up, ax); k /= np.linalg.norm(k); ax0 = ax; ax = Rot.from_rotvec(k * MAXT).apply(up); lr = lr - ax * (lr @ ax); lr /= np.linalg.norm(lr)
        seat = seat - ax0 * (0.008 if POSE == "head" else 0.040) + ax * (0.008 if POSE == "head" else 0.040)
        log(f"  fish leans {np.degrees(tilt):.0f} deg: approach direction limited to {np.degrees(MAXT):.0f} deg from vertical (tool {np.degrees(tilt-MAXT):.0f} deg off the fish axis)")
    if POSE != "side" and PITCH_T:           # tool axis pitched away from the fish axis about the closing direction (toward the fish's back or belly); 90 = from the side
        bb = np.cross(axf, lr); th = np.radians(PITCH_T); st_of = lambda v: (cen(zr) + v * 0.045) if PITCH_T < 45 else (cen(zp) - v * 0.027)
        cands = sorted([np.cos(th) * axf + np.sin(th) * s_ * bb for s_ in (1, -1)], key=lambda v: (-round(float(v[2]), 2), -float(v[1]))); pick = None
        for v in cands:
            Rc_ = np.c_[lr, np.cross(v, lr), v]
            if reachable(st_of(v) + v * 0.25, Rc_) and reachable(st_of(v), Rc_): pick = v; break
        ax = pick if pick is not None else cands[0]; seat = st_of(ax)
        log(f"  tool axis pitched {PITCH_T:.0f} deg off the fish axis about the closing direction -> {np.degrees(np.arccos(np.clip(ax @ up, -1, 1))):.0f} deg from vertical; "
            f"{'rail centre on the fish axis at ' + str(round(zr*1000)) if PITCH_T < 45 else 'pin-field centre on the fish axis at ' + str(round(zp*1000))} mm from the snout")
    yv = np.cross(ax, lr); R = np.c_[lr, yv, ax]; gp = lambda: cen(gz)
    X = fv()
    if POSE == "side":
        i_ = int(np.argmin(np.abs(ZSL - gz))); S_ = X[CI[i_]:CI[i_] + 13]; top_, bot_ = S_[:, 2].max() + 0.003, S_[:, 2].min() - 0.003; surf0 = ice_surface(cen(gz)[:2], 0.10, 0.26)
        EXPO_MM = (top_ - surf0) * 1000; EXPO_PCT = EXPO_MM / ((top_ - bot_) * 1000) * 100
        log(f"  EXPOSED before: {EXPO_MM:.0f} mm of the {(top_-bot_)*1000:.0f} mm body thickness at the grasp section is above the settled ice surface = {EXPO_PCT:.0f} % (fish top {top_-RIM_Z:+.3f}, ice surface {surf0-RIM_Z:+.3f} m rel. rim)")
    else:
        tipn = X[np.argmax(X[:, 2])].copy(); surf0 = ice_surface(tipn[:2]); EXPO_MM = (tipn[2] - surf0) / max(axf[2], 0.2) * 1000; EXPO_PCT = EXPO_MM / 5.92
        log(f"  EXPOSED before: {EXPO_MM:.0f} mm of the fish along its axis = {EXPO_PCT:.0f} % of its length (tip {tipn[2]-RIM_Z:+.3f}, settled ice surface {surf0-RIM_Z:+.3f} m rel. rim; fish axis {np.degrees(np.arccos(np.clip(axf @ up, -1, 1))):.0f} deg from vertical); chunks within 12 cm of the grasp axis: {near_axis(cen(SEG[0]), cen(SEG[1]))}")
    lrh = lr - up * (lr @ up); lrh /= np.linalg.norm(lrh); Rv = np.c_[lrh, np.cross(up, lrh), up] if not PITCH_T else R.copy()   # carry: fingers vertical (a pitched grasp keeps its orientation, the fish keeps hanging)
    pre = seat + ax * 0.25; lift1 = seat + (axf if PITCH_T else ax) * 0.22; lift2 = np.array([0.45, seat[1], RIM_Z + carry]); swing = np.array([0.30, seat[1], RIM_Z + carry])
    neck = gp().copy(); gsite = "grasp point"; REACH = {}
    for nm, (p_, R_) in {"pre-grasp": (pre, R), "seat": (seat, R), "lift-along-axis": (lift1, R), "lift-vertical": (lift2, Rv), "swing-in": (swing, Rv)}.items():
        REACH[nm] = reachable(p_, R_); log(f"  reach check {nm}: {'ok' if REACH[nm] else 'UNREACHABLE'} at {np.round(p_,3)}")
    if not (REACH["pre-grasp"] and REACH["seat"]):
        log(f"SUMMARY | pose {POSE} | direction {DIRN or 'default'} | exposed_mm {EXPO_MM:.0f} | exposed_pct {EXPO_PCT:.0f} | strategy {STRAT} | held False | reason unreachable")
        open(f"{OUTD}/report.txt", "w").write("\n".join(LOG)); return
    ok1 = move_to(pre, R, steps=800, grip=0.05, record=frames, tag="1 pre-grasp (25 cm above seat)"); snap("1_pregrasp"); contacts("pre")
    # the gripper is symmetric: ik_best may have reached the pre-grasp with the tool turned 180 deg about its axis. Keep THAT branch for the
    # straight-line moves (otherwise the incremental IK winds j6 toward the other branch and hits the +-175 deg limit: tail-up run, j6 = 173.6).
    Rc = d.site_xmat[m.site("tcp").id].reshape(3, 3)
    if Rc[:, 0] @ R[:, 0] < 0:
        R = R @ np.diag([-1.0, -1.0, 1.0]); Rv = Rv @ np.diag([-1.0, -1.0, 1.0]); log("  (using the 180-deg-turned tool branch found at the pre-grasp)")
    strokes = []
    if STRAT == "pound":      # push the loose ice down / aside around the head a few times before seating
        for i in range(int(os.environ.get("POUND_N", "3"))):
            move_line(seat, R, grip=0.05, record=frames, tag=f"2.{i+1} push down into the ice", stop_force=15.0, stop_ice=ICE_LIM)
            short = float((d.site("tcp").xpos - seat) @ ax); strokes.append(round(short * 1000)); log(f"  stroke {i+1}: tcp {short*1000:.0f} mm short of the seat (stopped by: {STAT['stop']}); chunks near the head {near_axis(cen(SEG[0]), cen(SEG[1]))}")
            if short < 0.004: break
            cur = d.site("tcp").xpos.copy()
            for dy in (0.03, -0.03, 0.0): move_line(cur + R[:, 1] * dy, R, grip=0.05, record=frames, tag="   wiggle along the rails", stop_force=40.0, stop_ice=2 * ICE_LIM)
            for dx in (0.012, -0.012, 0.0): move_line(cur + R[:, 0] * dx, R, grip=0.05, record=frames, tag="   wiggle across the rails", stop_force=40.0, stop_ice=2 * ICE_LIM)
            move_line(cur + ax * 0.07, R, grip=0.05, record=frames, tag="   lift 70 mm")
        if strokes[-1] >= 4: move_line(seat, R, grip=0.05, record=frames, tag="2 final descent to seat", stop_force=15.0, stop_ice=ICE_LIM)
    else:
        move_line(seat, R, grip=0.05, record=frames, tag="2 descend to seat", stop_force=15.0, stop_ice=ICE_LIM)
    SHORT = float((d.site("tcp").xpos - seat) @ ax); STOP = STAT["stop"]; strokes.append(round(SHORT * 1000))
    log(f"  SEATING: tcp {SHORT*1000:.0f} mm short of the seat (stopped by: {STOP}); depth after each stroke {strokes}; max tool-ice force {STAT['ice_max']:.0f} N; chunks near the grasp axis now {near_axis(cen(SEG[0]), cen(SEG[1]))}")
    snap("2_seated"); contacts("seated")
    Rc = d.site_xmat[m.site("tcp").id].reshape(3, 3); rel = Rc.T @ (gp() - d.site("tcp").xpos)
    log(f"  {gsite} relative to the lip, in gripper frame (x=closing, y=slot length, z=up): {np.round(rel*1000).astype(int)} mm")
    TRACE_FN[0] = lambda: d.site_xmat[m.site("tcp").id].reshape(3, 3).T @ (gp() - d.site("tcp").xpos)
    PH[0] = "3 close"; CL_EVERY[0] = 10
    settle(1200, grip=0.0, record=frames); CL_EVERY[0] = 25; PH[0] = "3b release"; snap("3_closed"); contacts("closed"); log(f"  tool-fish force after closing {tool_fish_force():.0f} N")
    gap = 0.162 + 2 * d.qpos[m.jnt_qposadr[m.joint('fL').id]]; log(f"  gripper gap after closing {gap*1000:.0f} mm (stops on the neck ~202-208 expected)")
    for e in range(m.neq):
        if m.equality(e).name.startswith(f"ice_{POSE}_"): d.eq_active[e] = 0; WATCH["eq"].append(e)
    WATCH.update(z=gp()[2], gz=gz, on=bool(WATCH["eq"]))
    log("  packed-ice hold of this fish released (fish now free, pins still free)")
    settle(400, grip=0.0, record=frames)
    log(f"  after release: fish {gsite} dropped {(neck[2]-gp()[2])*1000:.0f} mm (0 = held by the gripper); gap now {(0.162 + 2*d.qpos[m.jnt_qposadr[m.joint('fL').id]])*1000:.0f} mm")
    # pin brake ON only now: if the pins lock while the fish is still held by the ice, the braked pins + rigid fish lock the gap open and the
    # fingers cannot follow the fish as it settles (tail-up run: fish slid 150 mm). Real sequence: close -> let the fish hang -> brake.
    PB = float(os.environ.get("P_BRAKE_KPA", "0"))       # V12 modules are passive: no brake; BRAKE = float(os.environ.get("BRAKE_N_AT_63", "2.0")) * PB / 63   # N per pin. UCSC page: ~50 N full-lock clamping with 25 pins at 63 kPa -> ~2 N per pin (the earlier 30 N per pin was my over-estimate); m.dof_frictionloss[PIN_DOFS] = BRAKE; settle(200, grip=0.0); log(f"  AIR: brake bladders {PB:.0f} kPa -> {BRAKE:.0f} N per pin; gripper {P_SUPPLY} MPa -> {GRIP_N:.0f} N per finger")   # silicone brake at 60 kPa; UCSC paper ~50 N
    q = d.qpos[PIN_Q] if PIN_Q else np.zeros(1); log("  (NO PINS: ablation run)") if not PIN_Q else None; log(f"  pin brake on: {int((q > 0.002).sum())}/{len(PIN_Q)} pins pushed back (mean {q[q>0.002].mean()*1000 if (q>0.002).any() else 0:.0f} mm, max {q.max()*1000:.0f} mm)")
    LOCK = float(os.environ.get("PIN_LOCK_N", "0"))      # what-if: pins locked AFTER the fish hangs in the closed gripper (N of holding friction per pin; 0 = V13 as drawn, pins never lock)
    if LOCK and PIN_DOFS: m.dof_frictionloss[PIN_DOFS] = LOCK; log(f"  PIN LOCK on: {LOCK:g} N per pin (what-if, not part of the V13 drawings)")
    z0 = gp()[2]; Rc = d.site_xmat[m.site("tcp").id].reshape(3, 3); relc = Rc.T @ (gp() - d.site("tcp").xpos)   # grasp point in the gripper frame after closing (before the lift)
    LIFT_SPW = int(os.environ.get("LIFT_SPW", "20")); PAUSE = int(os.environ.get("LIFT_PAUSE_MS", "0")); TURN = int(os.environ.get("TURN_STEPS", "1500")); SWING_SPW = int(os.environ.get("SWING_SPW", "20"))
    log(f"  carry motion: lift {5.0 / LIFT_SPW:.3f} m/s, pause after the lift {PAUSE} ms, turn to vertical in about {0.7 * TURN / 1000:.1f} s, swing {5.0 / SWING_SPW:.3f} m/s")
    ok3 = move_line(lift1, R, steps_per_wp=LIFT_SPW, grip=0.0, record=frames, tag="4a lift 22 cm along the fish axis"); snap("4a_lift_axis"); contacts("lift-axis")
    if PAUSE: PH[0] = "4p pause after the lift"; settle(PAUSE, grip=0.0, record=frames)
    ok4 = move_to(lift2, Rv, steps=TURN, grip=0.0, record=frames, tag="4b to x=0.45 z=0.50, fingers vertical (fish bottom clears the rim)"); snap("4_lifted"); contacts("lifted")
    ok5 = move_line(swing, Rv, steps_per_wp=SWING_SPW, grip=0.0, record=frames, tag="5 swing in over the rim toward the robot"); snap("5_swung"); contacts("swung")
    PH[0] = "6 hold"; settle(800, grip=0.0, record=frames)
    dz = gp()[2] - z0; low = fv()[:, 2].min(); X = fv()[CI]; chord = np.linalg.norm(X[-1] - X[0])
    Rc = d.site_xmat[m.site("tcp").id].reshape(3, 3); rel = Rc.T @ (gp() - d.site("tcp").xpos)
    log(f"fish pitch at grasp: {np.degrees(np.arcsin(ax[2])):.0f} deg from horizontal; {gsite} below rim by {(RIM_Z-neck[2])*1000:.0f} mm")
    gap = 0.162 + 2 * d.qpos[m.jnt_qposadr[m.joint('fL').id]]
    log(f"  {gsite} relative to the lip at the end: {np.round(rel*1000).astype(int)} mm (slip = how far it moved from the seated value); final gap {gap*1000:.0f} mm")
    log(f"  soft fish: snout-to-tail chord {chord*1000:.0f} mm (rest 585) -> how much it bends in the grasp")
    log(f"RESULT: fish rose {dz*1000:.0f} mm with the gripper (lip rose {(swing[2]-seat[2])*1000:.0f}); fish lowest point {(low-RIM_Z)*1000:.0f} mm above the bucket rim; fish still held: {np.linalg.norm(rel) < 0.20 and dz > 0.2}")
    if TR:
        open(f"{OUTD}/slip_trace.csv", "w").write("phase,time_s,x_mm,y_mm,z_mm\n" + "\n".join(f"{p.split(':')[0][:40]},{t:.3f},{v[0]*1000:.1f},{v[1]*1000:.1f},{v[2]*1000:.1f}" for p, t, v in TR))
        order = []; [order.append(p) for p, _, _ in TR if p not in order]; prev = TR[0][2]
        log("SLIP by phase (grasp point in the gripper frame, mm: x = closing, y = along the rails, z = along the tool axis; move = change during the phase)")
        for p in order:
            seg = [v for q, _, v in TR if q == p]; e = seg[-1]; mv = (e - prev) * 1000; log(f"  SLIPPHASE | {p[:44]:44s} | end {np.round(e*1000).astype(int)} | move x {mv[0]:+.0f} y {mv[1]:+.0f} z {mv[2]:+.0f} | total {np.linalg.norm(mv):.0f}"); prev = e
    held = bool(np.linalg.norm(rel) < 0.20 and dz > 0.2)
    log(f"SUMMARY | pose {POSE} | direction {DIRN or 'default'} | exposed_mm {EXPO_MM:.0f} | exposed_pct {EXPO_PCT:.0f} | strategy {STRAT} | short_mm {SHORT*1000:.0f} | stop {STOP} | strokes {strokes} | ice_max_N {STAT['ice_max']:.0f} | held {held} | rose_mm {dz*1000:.0f} | off_mm {np.linalg.norm(rel)*1000:.0f} | slip_mm {np.linalg.norm(rel - relc)*1000:.0f} | low_above_rim_mm {(low-RIM_Z)*1000:.0f} | wall {'+'.join(STAT['wall']) or 'no'} | refrozen {WATCH['refrozen']} | settle_s {nst/1000:.1f}")
    snap("5_final")
    Image.fromarray(frames[0]).save(f"{OUTD}/grasp.gif", save_all=True, append_images=[Image.fromarray(f) for f in frames[1:]], duration=60, loop=0)
    open(f"{OUTD}/report.txt", "w").write("\n".join(LOG))
    if CLOSE and CL:
        ph = [c[0] for c in CL]; ic = next(i for i, p in enumerate(ph) if p == "3 close"); i1 = max(i for i, p in enumerate(ph) if p.startswith(("4a", "3")))
        i0 = max(0, ic - 60); i1 = min(len(CL) - 1, i1 + 50)
        for k, nm in ((1, "A"), (2, "B")):
            fr = [Image.fromarray(c[k]).resize((720, 450)) for c in CL[i0:i1 + 1]]
            fr = [fr[0]] * 12 + fr + [fr[-1]] * 12; fr[0].save(f"{OUTD}/closeup_{nm}.gif", save_all=True, append_images=fr[1:], duration=50, loop=0)
            cl = [c for c in CL if c[0] == "3 close"]
            for j, q in enumerate((0, 0.15, 0.3, 0.5, 1.0)): Image.fromarray(cl[min(len(cl) - 1, int(q * (len(cl) - 1)))][k]).save(f"{OUTD}/closing_{nm}_{j}.png")
        open(f"{OUTD}/closeup_phases.txt", "w").write("\n".join(f"{i} {p}" for i, p in enumerate(ph)))

if __name__ == "__main__":
    main()
