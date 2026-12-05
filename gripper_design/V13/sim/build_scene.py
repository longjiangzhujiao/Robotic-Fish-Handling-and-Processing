"""Build the MuJoCo scene: FR5 (from the FAIRINO URDF kinematics) + MHL2-20D2 gripper with v6 fingers + 75 % catfish in the DUCOO bucket.
Units: metres, kg. Writes scene.xml."""
import os, glob, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); A = "assets"
BUCKET_D, BUCKET_H = 0.760, 0.744          # v7: bigger bucket (dia 760) holding TWO fish (one head-up, one tail-up) + physical ice
ICE_LOOSE = float(os.environ.get("ICE_LOOSE", "0.16"))   # thickness (after settling) of the loose top layer; was 0.14 nominal:                             # top layer of loose ice chunks (free bodies); below it the ice is a packed bed (welds hold the upright fish)
P_SUPPLY = float(os.environ.get("P_SUPPLY_MPA", "0.6"))   # gripper supply pressure
GRIP_N = 74.0 * P_SUPPLY / 0.5   # N per finger: 74 N at 0.5 MPa (SMC ref.), scaled by pressure; was the constant                                # MHL2-20D at 0.6 MPa (74 N at 0.5 MPa scaled by pressure)
ICE = 0.45                                   # crushed ice level above the bucket floor; the fish is packed in it (held by a weld until the gripper pulls)
TAIL_H = 0.146                               # head-up: tail tip above the bucket floor (592 mm fish at 72 deg -> snout 35 mm below the rim)
HEAD_H = 0.100                               # tail-up: snout above the bucket floor (buried in the ice; tail tip 80 mm below the rim)
PITCH = 72.0                                 # fish axis from horizontal, leaning toward the robot (18 deg; the wider bucket allows more than the 12 deg of v6e)
WRIST_Z = 0.471                              # tail wrist (thinnest tail section, 30 x 43) measured from the snout, 75 % fish
BUCKET_XY = (float(os.environ.get("BUCKET_X", "0.62")), 0.0)   # bucket centre in the robot base frame
PIT_R = float(os.environ.get("ICE_PIT_R", "0"))     # if > 0: only a central pit of this radius holds LOOSE cubes; the ring outside it is packed ice (static). Keeps the cube count affordable.
RIM_Z = -0.35                                # bucket rim below the robot base plane: at -0.20 the forearm still lay across the near rim when seating (at 0 too)
BUCKET_Z0 = RIM_Z - BUCKET_H                 # bucket floor (robot on a pedestal 0.2 m taller than the bucket)
GAP_CLOSED, GAP_OPEN = 0.162, 0.262
PLATE_H = 0.070                              # finger-plate height; flange plane = plate top + adapter 0.015

def hulls(prefix):
    lst = f"{A}/{prefix}_hulls.txt"
    if os.path.exists(lst): return [l.strip() for l in open(lst) if l.strip()]
    return sorted(os.path.basename(p)[:-4] for p in glob.glob(f"{A}/{prefix}_c*.stl"))

def fr5():
    # URDF: j1 base->shoulder (0,0,0); j2 shoulder->upperarm (0,0,0.152) rpy(1.5708,0,0); j3 (-0.425,0,0); j4 (-0.39501,0,0); j5 (0,0,0.1021) rpy(1.5708,0,0); j6 (0,0,0.102) rpy(-1.5708,0,0)
    q90 = "0.7071068 0.7071068 0 0"; qm90 = "0.7071068 -0.7071068 0 0"
    L = lambda n, rng: f'<joint name="{n}" axis="0 0 1" range="{rng}" damping="2" armature="0.1"/>'
    return f'''
  <body name="base_link" pos="0 0 0">
    <geom type="mesh" mesh="fr5_base_link" class="arm" mass="1.62"/>
    <body name="shoulder_link" gravcomp="1" pos="0 0 0">
      {L("j1", "-3.05 3.05")}<geom type="mesh" mesh="fr5_shoulder_link" class="arm" mass="4.64"/>
      <body name="upperarm_link" gravcomp="1" pos="0 0 0.152" quat="{q90}">
        {L("j2", "-4.62 1.48")}<geom type="mesh" mesh="fr5_upperarm_link" class="arm" mass="10.08"/>
        <body name="forearm_link" gravcomp="1" pos="-0.425 0 0">
          {L("j3", "-2.82 2.82")}<geom type="mesh" mesh="fr5_forearm_link" class="arm" mass="2.71"/>
          <body name="wrist1_link" gravcomp="1" pos="-0.39501 0 0">
            {L("j4", "-4.62 1.48")}<geom type="mesh" mesh="fr5_wrist1_link" class="arm" mass="1.56"/>
            <body name="wrist2_link" gravcomp="1" pos="0 0 0.1021" quat="{q90}">
              {L("j5", "-3.05 3.05")}<geom type="mesh" mesh="fr5_wrist2_link" class="arm" mass="1.56"/>
              <body name="wrist3_link" gravcomp="1" pos="0 0 0.102" quat="{qm90}">
                {L("j6", "-3.05 3.05")}<geom type="mesh" mesh="fr5_wrist3_link" class="arm" mass="0.36"/>
                <site name="flange" pos="0 0 0" size="0.005"/>
                {gripper()}
              </body></body></body></body></body></body></body>'''

CFG = os.environ.get("V12_CONFIG", "springpins")      # rails | springpins | pad  (lower-bay module of each finger)
sys_path = os.path.join(HERE, "..", "cad")
import sys; sys.path.insert(0, sys_path); import model as M
def pins(side):
    """Lower-bay module as moving parts. springpins: 72 sprung pins (slide joints, soft spring, no brake). pad: the silicone sponge as one sprung plate."""
    s_in = 1.0 if side == "L" else -1.0; face = s_in * M.ARM_IN / 1000; zc = (M.BAY_Z[0] + M.BAY_H / 2) / 1000; g = []
    if CFG == "springpins":
        k, pre = float(os.environ.get("SP_K", "15")), float(os.environ.get("SP_PRE", "0.01"))                                   # 0.04 N/mm, 0.3 N preload at rest, 1.8 N fully pushed
        for i, (y, z) in enumerate(M.sp_points(M.BAY_Z[0] + M.BAY_H / 2)):
            g.append(f'<body name="pin{side}_{i}" pos="{face} {y/1000} {z/1000}"><joint name="pin{side}_{i}" type="slide" axis="{-s_in} 0 0" range="0 {M.SP_TRAVEL/1000}" stiffness="{k}" springref="{-pre}" damping="0.4" armature="1e-5"/>'
                     f'<geom type="capsule" fromto="{-s_in*0.010} 0 0 {s_in*M.SP_OUT/1000} 0 0" size="0.0015" class="pin" mass="0.0015"/>'
                     f'<geom type="sphere" pos="{s_in*M.SP_OUT/1000} 0 0" size="0.0026" class="pin" rgba="0.1 0.1 0.1 1" mass="0.0003"/></body>')
    elif CFG == "pad":
        t = M.PAD_T / 1000; k = 1300.0                           # sponge as a sprung plate: ~30 N squashes it 23 mm (ASSUMED)
        g.append(f'<body name="pin{side}_pad" pos="{face + s_in*t/2} 0 {zc}"><joint name="pin{side}_pad" type="slide" axis="{-s_in} 0 0" range="0 {t - 0.005}" stiffness="{k}" damping="8" armature="1e-4"/>'
                 f'<geom type="box" size="{t/2} {(M.BAY_W-4)/2000} {(M.BAY_H-4)/2000}" class="pin" rgba="0.96 0.79 0.66 1" mass="0.03"/></body>')
    return "".join(g)

def gripper():
    # gripper frame: z up along the fingers' bars toward the flange; the flange plane is at z = PLATE_H + 0.015 (adapter). Mount hanging below the flange.
    zoff = PLATE_H + 0.015          # CAD z = 0.085 is the flange plane; CAD z decreases along the tool +z
    fl = "".join(f'<geom type="mesh" mesh="{h}" class="finger"/>' for h in hulls(f"fc_L_{CFG}"))
    fr = "".join(f'<geom type="mesh" mesh="{h}" class="finger"/>' for h in hulls(f"fc_R_{CFG}"))
    return f'''
                <body name="gripper" gravcomp="1" pos="0 0 {zoff}" quat="0 1 0 0">
                  <geom type="mesh" mesh="grip_body" class="tool" mass="1.74"/>
                  <!-- pneumatics (visual): two 6 mm gripper lines (blue) from the M5 elbow fittings on the port face -->
                  <geom type="capsule" fromto="-0.044 -0.0485 0.059 -0.044 -0.0485 0.150" size="0.003" class="visual" rgba="0.1 0.5 0.95 1"/><geom type="capsule" fromto="0.044 -0.0485 0.059 0.044 -0.0485 0.150" size="0.003" class="visual" rgba="0.1 0.5 0.95 1"/>
                  <geom type="cylinder" fromto="-0.044 -0.0325 0.059 -0.044 -0.0485 0.059" size="0.0055" class="visual" rgba="0.15 0.15 0.17 1"/><geom type="cylinder" fromto="0.044 -0.0325 0.059 0.044 -0.0485 0.059" size="0.0055" class="visual" rgba="0.15 0.15 0.17 1"/>
                  <site name="tcp" pos="0 0 {-(205-10-25-15)/1000}" size="0.006" rgba="1 0 0 1"/>   <!-- funnel lip: CAD z = -FIN_DROP+FIN_T+HOOK_UP+FLARE = -155 -->
                  <body name="finger_L" gravcomp="1" pos="{-GAP_CLOSED/2} 0 0">
                    <joint name="fL" type="slide" axis="-1 0 0" range="0 0.05" damping="20" solreflimit="0.002 1"/>
                    <geom type="mesh" mesh="grip_plate_L" class="tool" mass="0.1"/>
                    <geom type="mesh" mesh="finger_L_{CFG}" class="visual" mass="0.6" rgba="0.14 0.15 0.17 1"/>{fl}{pins("L")}
                  </body>
                  <body name="finger_R" gravcomp="1" pos="{GAP_CLOSED/2} 0 0">
                    <joint name="fR" type="slide" axis="1 0 0" range="0 0.05" damping="20" solreflimit="0.002 1"/>
                    <geom type="mesh" mesh="grip_plate_R" class="tool" mass="0.1"/>
                    <geom type="mesh" mesh="finger_R_{CFG}" class="visual" mass="0.6" rgba="0.14 0.15 0.17 1"/>{fr}{pins("R")}
                  </body>
                </body>'''

def bucket(ice=ICE):
    n = 36; r = BUCKET_D / 2; cx, cy = BUCKET_XY; w = 2 * np.pi * r / n / 2 + 0.002; bed = ice - ICE_LOOSE
    g = [f'<geom type="cylinder" size="{r} 0.005" pos="{cx} {cy} {BUCKET_Z0}" rgba="0.3 0.3 0.32 1" class="world"/>',
         # packed ice bed: collides only with the loose chunks (bit 8) and with a fish lying on it, not with the upright fish frozen into it
         f'<geom name="icebed" type="cylinder" size="{r-0.004} {bed/2}" pos="{cx} {cy} {BUCKET_Z0+bed/2}" rgba="0.93 0.96 0.98 1" contype="8" conaffinity="8"/>']
    if PIT_R:      # packed-ice ring around the loose pit, top at the loose surface; like the bed it stops cubes and the tool but not the frozen fish
        rm = (PIT_R + r) / 2; hr = (r - PIT_R) / 2; ht = np.pi * r / n + 0.004
        for i in range(n):
            a = 2 * np.pi * i / n
            g.append(f'<geom type="box" size="{hr} {ht} {ICE_LOOSE/2}" pos="{cx + rm*np.cos(a)} {cy + rm*np.sin(a)} {BUCKET_Z0 + bed + ICE_LOOSE/2}" quat="{np.cos(a/2)} 0 0 {np.sin(a/2)}" rgba="0.93 0.96 0.98 1" contype="8" conaffinity="8"/>')
    for i in range(n):
        a = 2 * np.pi * i / n
        g.append(f'<geom type="box" size="0.008 {w} {BUCKET_H/2}" pos="{cx + (r+0.008)*np.cos(a)} {cy + (r+0.008)*np.sin(a)} {BUCKET_Z0 + BUCKET_H/2}" '
                 f'quat="{np.cos(a/2)} 0 0 {np.sin(a/2)}" rgba="0.12 0.12 0.13 0.3" class="world"/>')
    return "\n    ".join(g)

def ice_meshes(k=6, seed=3):
    """A few irregular convex ice chunks (~55 mm), generated (no downloaded models), written to assets/ice_k.stl."""
    import trimesh; rng = np.random.default_rng(seed)
    if os.path.exists(f"{A}/ice_{k-1}.stl"): return      # do not rewrite while other runs are loading them
    for i in range(k):
        P = rng.normal(size=(40, 3)); P /= np.linalg.norm(P, axis=1)[:, None]; P *= rng.uniform(0.7, 1.0, size=(40, 1)) * np.array([0.032, 0.028, 0.022])
        trimesh.convex.convex_hull(P).export(f"{A}/ice_{i}.stl")

def ice_chunks(avoid, ice=ICE, pitch=0.060, seed=5):
    """Loose chunks: as many as fill ICE_LOOSE AFTER settling (count from chunk volume and packing ICE_PACK), started on jittered grid layers
    above the packed bed in random order. Grid points within 55 mm (xy) of the fish are skipped; nothing is dropped onto the snout."""
    import trimesh
    rng = np.random.default_rng(seed); cx, cy = BUCKET_XY; rfill = PIT_R if PIT_R else BUCKET_D / 2; r = rfill - 0.045; bed = BUCKET_Z0 + ice - ICE_LOOSE; out = []; n = 0
    HS = np.array([0.0235, 0.0205, 0.0165]); vch = float(8 * np.prod(HS))      # ice CUBES (boxes ~47 x 41 x 33 mm): box-box contacts are far cheaper than the convex chunks (939 of those ran at >150 ms/step)
    target = int(float(os.environ.get("ICE_PACK", "0.56")) * np.pi * (rfill - 0.012) ** 2 * ICE_LOOSE / vch)
    top = avoid[:, 2].max() if len(avoid) else -1e9; tip = avoid[np.argmax(avoid[:, 2]), :2] if len(avoid) else np.zeros(2)
    grid = [(x, y) for x in np.arange(-r, r, pitch) for y in np.arange(-r, r, pitch)]; layer = 0
    while n < target and layer < 14:
        z = bed + 0.035 + layer * 0.055
        near = avoid[np.abs(avoid[:, 2] - z) < 0.05][:, :2] if len(avoid) else np.zeros((0, 2))
        for gi in rng.permutation(len(grid)):
            if n >= target: break
            p = np.array(grid[gi]) + rng.uniform(-0.006, 0.006, 2) + (pitch / 2 if layer % 2 else 0)
            if np.hypot(*p) > r: continue
            pw = p + [cx, cy]
            if len(near) and np.min(np.linalg.norm(near - pw, axis=1)) < 0.055: continue
            if z > top - 0.03 and np.linalg.norm(tip - pw) < 0.11: continue
            q = rng.normal(size=4); q /= np.linalg.norm(q); hs = HS * rng.uniform(0.88, 1.12, 3)
            out.append(f'<body name="ice{n}" pos="{pw[0]:.4f} {pw[1]:.4f} {z:.4f}" quat="{q[0]:.3f} {q[1]:.3f} {q[2]:.3f} {q[3]:.3f}"><freejoint/><geom type="box" size="{hs[0]:.4f} {hs[1]:.4f} {hs[2]:.4f}" class="ice"/></body>'); n += 1
        layer += 1
    print(f"  {n} loose ice chunks in {layer} start layers (chunk {vch*1e6:.0f} cm3, loose layer {ICE_LOOSE*1000:.0f} mm)"); return "\n    ".join(out)

YOUNG = float(os.environ.get("FISH_YOUNG", "6e5"))      # Pa. ASSUMED (not measured): limp-but-chilled dead fish; 3e4 drapes like a rag, 1e6 is nearly rigid
MU_FISH = float(os.environ.get("FISH_MU", "0.15"))      # ASSUMED wet-skin friction; priority 1 so it overrides the silicone liner's 1.0
LEAN = os.environ.get("FISH_LEAN"); YAW = float(os.environ.get("FISH_YAW", "0"))   # optional overrides: lean from vertical (deg), lean direction about vertical (deg, 0 = toward the robot)

def fish(pose="head", ice=ICE):
    """SOFT fish (MuJoCo flex, tetrahedra from fish_flex.py). head: snout up; tail: tail up; side: lying on its side on the ice.
    The part buried in the packed ice is held by releasable 'connect' constraints on its nodes (names ice_<pose>_k).
    Returns (flex xml, equality xml, world surface points for ice placement)."""
    from scipy.spatial.transform import Rotation as Rot
    N = np.load(f"{A}/fish_flex_nodes.npy"); L = np.loadtxt(f"{A}/fish_flex_layout.txt"); cx, cy = BUCKET_XY
    if pose == "side":
        R = Rot.from_euler("z", 90 + YAW, degrees=True) * Rot.from_euler("y", -90, degrees=True)
        V = R.apply(N); pos = np.array([cx - 0.02, cy, BUCKET_Z0 + ice + 0.02 - float(os.environ.get("SIDE_SINK", "0")) / 1000]) - np.r_[(V[:, 0].min() + V[:, 0].max()) / 2, (V[:, 1].min() + V[:, 1].max()) / 2, V[:, 2].min()]
    else:
        lean = float(LEAN) if LEAN else (90 - PITCH if pose == "head" else 10.0); xoff = float(os.environ["FISH_XOFF"]) if "FISH_XOFF" in os.environ else (0.10 if pose == "head" else 0.13); yoff = float(os.environ["FISH_YOFF"]) if "FISH_YOFF" in os.environ else (-0.15 if pose == "head" else 0.15)
        R0 = Rot.from_euler("x", 180, degrees=True) if pose == "head" else Rot.identity()
        R = Rot.from_euler("z", YAW, degrees=True) * Rot.from_euler("y", -lean, degrees=True) * Rot.from_euler("z", float(os.environ.get("FISH_ROLL", "0")), degrees=True) * R0   # FISH_ROLL 90: the fish leans toward its belly/back instead of its flank
        V = R.apply(N); low = V[np.argmin(V[:, 2])]
        pos = np.array([cx + xoff, cy + yoff, BUCKET_Z0 + (TAIL_H if pose == "head" else HEAD_H)]) - low
    q = R.as_quat(); W = V + pos; bits = 9 if pose == "side" else 1
    xml = f'''
  <flexcomp name="fish_{pose}" type="gmsh" file="{A}/fish_flex.msh" dim="3" radius="0.003" mass="3.3" pos="{pos[0]} {pos[1]} {pos[2]}" quat="{q[3]} {q[0]} {q[1]} {q[2]}" rgba="0.76 0.72 0.62 0">
    <contact selfcollide="none" condim="3" friction="{MU_FISH}" priority="1" solref="0.005 1" contype="{bits}" conaffinity="{bits}"/>
    <elasticity young="{YOUNG}" poisson="0.3" damping="0.02"/>
  </flexcomp>'''
    # bony skull: a catfish head is a rigid plate of bone back to the pectoral girdle; nodes of the first 180 mm are tied to one rigid body
    hc = W[N[:, 2] <= 0.17].mean(0); eq = ""; nh = 0
    xml += f'<body name="skull_{pose}" pos="{hc[0]} {hc[1]} {hc[2]}"><freejoint/><geom type="sphere" size="0.02" mass="0.4" contype="0" conaffinity="0" rgba="0 0 0 0"/></body>'
    for i in np.where(N[:, 2] <= 0.17)[0]:
        eq += f'<connect body1="fish_{pose}_{i}" body2="skull_{pose}" anchor="0 0 0" solref="0.004 1"/>'; nh += 1
    if pose != "side":
        zice = BUCKET_Z0 + ice - ICE_LOOSE; k = 0      # only the part inside the PACKED bed is frozen in; the loose top layer can be ploughed aside
        for ci in L[:, 1].astype(int):
            if W[ci, 2] < zice:
                for j in (0, 1, 4, 7, 10):
                    eq += f'<connect name="ice_{pose}_{k}" body1="fish_{pose}_{ci + j}" body2="world" anchor="0 0 0" solref="0.01 1"/>'; k += 1
        print(f"[{pose}] soft fish: {k} nodes frozen into the packed ice; top z = {(W[:,2].max()-RIM_Z)*1000:.0f} mm rel. rim; E = {YOUNG:.0e} Pa, mu = {MU_FISH}")
    # visual skin: the REAL fish surface (fins, forked tail) bound to the soft-body nodes, so the picture shows a fish, not the coarse tet hull
    import trimesh; sk = trimesh.load(f"{A}/fish_skin.stl", force="mesh"); SV = R.apply(sk.vertices) + pos
    from scipy.spatial import cKDTree; dist, idx = cKDTree(W).query(SV, k=4); wgt = 1.0 / (dist + 1e-4) ** 2; wgt /= wgt.sum(1, keepdims=True)
    bones = ""
    for b in range(len(W)):
        vi, kk = np.where(idx == b)
        if len(vi) == 0: continue
        bones += f'<bone body="fish_{pose}_{b}" bindpos="{W[b,0]:.5f} {W[b,1]:.5f} {W[b,2]:.5f}" bindquat="1 0 0 0" vertid="{" ".join(map(str, vi))}" vertweight="{" ".join(f"{w:.3f}" for w in wgt[vi, kk])}"/>'
    skin = f'<skin name="skin_{pose}" rgba="0.72 0.68 0.58 1" vertex="{" ".join(f"{x:.5f}" for x in SV.ravel())}" face="{" ".join(map(str, sk.faces.ravel()))}">{bones}</skin>'
    return xml, eq, W, skin

def main(scene="duo"):
    ice = 0.52 if scene == "side" else ICE; ice_meshes(); POSES = {"duo": ("head", "tail"), "head": ("head",), "tail": ("tail",), "side": ("side",)}[scene]   # head / tail: one upright fish only
    EX = os.environ.get("FISH_EXPOSE")      # fraction of the fish (EXPOSE_POSE = head|tail) that sticks out of the ice surface
    if EX and scene in ("duo", "head", "tail"):
        W0 = fish(os.environ.get("EXPOSE_POSE", scene if scene in ("head", "tail") else "head"), ICE)[2]; ice = float(W0[:, 2].max() - BUCKET_Z0 - float(EX) * np.ptp(W0[:, 2])); print(f"  ice surface set to {ice:.3f} m above the floor -> {float(EX)*100:.0f} % of the fish exposed")
    fishes = [fish(p, ice) for p in POSES]
    fish_xml = "".join(f[0] for f in fishes); chunks = ice_chunks(np.vstack([f[2] for f in fishes]), ice)
    welds = "".join(f[1] for f in fishes); skins = "".join(f[3] for f in fishes); TAG = os.environ.get("SCENE_TAG", "")
    meshes = "\n    ".join(f'<mesh name="{os.path.basename(p)[:-4]}" file="{p}"/>' for p in sorted(glob.glob(f"{A}/*.stl")) if not (("finger_" in p or "fc_" in p) and f"_{CFG}" not in p))
    xml = f'''<mujoco model="fr5_fish_gripper">
  <compiler angle="radian" meshdir="." autolimits="true"/>
  <option timestep="0.001" gravity="0 0 -9.81" integrator="discrete" cone="elliptic" impratio="10" solver="CG" iterations="1000" tolerance="1e-10"/>
  <visual><global offwidth="1920" offheight="1080"/><quality shadowsize="4096"/></visual>
  <default>
    <geom condim="4" friction="0.6 0.005 0.0001" solref="0.004 1" solimp="0.95 0.99 0.001"/>
    <default class="arm"><geom rgba="0.85 0.86 0.9 1" contype="2" conaffinity="4"/></default>
    <default class="tool"><geom rgba="0.75 0.76 0.8 1" contype="1" conaffinity="1"/></default>
    <default class="world"><geom contype="1" conaffinity="7"/></default>
    <default class="finger"><geom rgba="0.2 0.42 0.78 0" contype="9" conaffinity="1" mass="0" friction="1.0 0.005 0.0001"/></default>   <!-- v7: 2 mm silicone liner on the rails and guide walls -->
    <default class="visual"><geom contype="0" conaffinity="0" density="0" rgba="0.2 0.42 0.78 1"/></default>
    <default class="pin"><geom rgba="0.82 0.83 0.86 1" contype="9" conaffinity="1" friction="1.0 0.005 0.0001" solref="0.004 1"/></default>
    <default class="fishcol"><geom rgba="0.76 0.72 0.62 0" contype="1" conaffinity="1" density="800" friction="0.25 0.005 0.0001"/></default>
    <default class="fishbed"><geom rgba="0.76 0.72 0.62 0" contype="9" conaffinity="9" density="800" friction="0.25 0.005 0.0001"/></default>
    <default class="ice"><geom rgba="0.90 0.95 1.0 1" contype="9" conaffinity="9" density="900" friction="0.15 0.005 0.0001" condim="3"/></default>
    <position kp="4000" kv="120" ctrlrange="-4.7 3.1"/>
  </default>
  <asset>
    {meshes}
    <texture type="skybox" builtin="gradient" rgb1="0.95 0.96 0.98" rgb2="0.75 0.8 0.88" width="64" height="64"/>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.85 0.85 0.85" rgb2="0.7 0.7 0.72" width="256" height="256"/>
    <material name="grid" texture="grid" texrepeat="6 6" reflectance="0.05"/>
  </asset>
  <deformable>{skins}</deformable>
  <worldbody>
    <light pos="0.5 -1 2" dir="-0.2 0.5 -1" diffuse="0.9 0.9 0.9" castshadow="true"/>
    <light pos="-1 1 2" dir="0.4 -0.4 -1" diffuse="0.5 0.5 0.5"/>
    <geom type="plane" size="3 3 0.1" pos="0 0 {BUCKET_Z0-0.006}" material="grid" class="world"/>
    <geom type="box" size="0.12 0.12 {-BUCKET_Z0/2}" pos="0 0 {BUCKET_Z0/2}" rgba="0.4 0.4 0.42 1" class="world"/>
    <body name="focus" pos="0.55 0 {RIM_Z + 0.08}"/>
    <camera name="main" pos="1.9 -1.7 0.9" mode="targetbody" target="focus"/>
    <camera name="side" pos="0.55 -2.2 0.35" mode="targetbody" target="focus"/>
    <camera name="close" pos="1.25 -0.9 0.55" mode="targetbody" target="gripper"/>
    <camera name="top" pos="0.62 0.0 1.5" mode="targetbody" target="focus"/>
    {fr5()}
    {bucket(ice)}
    {fish_xml}
    {chunks}
  </worldbody>
  <actuator>
    <position name="a1" joint="j1"/><position name="a2" joint="j2"/><position name="a3" joint="j3"/>
    <position name="a4" joint="j4" kp="1500" kv="50"/><position name="a5" joint="j5" kp="1500" kv="50"/><position name="a6" joint="j6" kp="1500" kv="50"/>
    <position name="grip" joint="fL" kp="200000" kv="200" ctrlrange="0 0.05" forcerange="{-2*GRIP_N} {2*GRIP_N}"/>   <!-- x2: the actuator drives fL and the fL=fR equality passes half of it to fR, so each finger presses with GRIP_N -->   <!-- pneumatic: full 74 N at any position (kp 3000 gave only 18-39 N near closed -> tail-up fish slipped) -->
  </actuator>
  <equality><joint joint1="fL" joint2="fR" polycoef="0 1 0 0 0"/>{welds}</equality>
</mujoco>'''
    open(f"scene_{scene}{TAG}.xml", "w").write(xml); print(f"scene_{scene}{TAG}.xml written")

if __name__ == "__main__":
    import sys
    for p in (sys.argv[1:] or ["duo", "side"]): main(p)
