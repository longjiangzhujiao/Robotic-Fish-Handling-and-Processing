import mujoco, time, numpy as np, sys
m = mujoco.MjModel.from_xml_path(sys.argv[1]); d = mujoco.MjData(m); t = time.time()
ice = [b for b in range(m.nbody) if m.body(b).name.startswith("ice")]
fx = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_FLEX, "fish_head"); gb = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "icebed")
for k in range(7):
    t0 = time.time()
    for i in range(500): mujoco.mj_step(m, d)
    Z = np.array([d.xpos[b] for b in ice]); X = d.flexvert_xpos[m.flex_vertadr[fx]:m.flex_vertadr[fx] + m.flex_vertnum[fx]]; tip = X[np.argmax(X[:, 2])]
    bed = d.geom_xpos[gb][2] + m.geom_size[gb][1]; r = np.hypot(*(Z[:, :2] - tip[:2]).T); kk = (r > 0.07) & (r < 0.24); surf = np.percentile(Z[kk, 2], 85) + 0.02
    print(f"t={0.5*(k+1):.1f}s  {len(ice)} cubes  {(time.time()-t0)/500*1000:.0f} ms/step  ncon {d.ncon}  loose layer {1000*(surf-bed):.0f} mm  exposed {1000*(tip[2]-surf):.0f} mm vertical = {100*(tip[2]-surf)/0.563:.0f} %  max speed {np.abs(d.qvel).max():.2f}", flush=True)
