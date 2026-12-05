import mujoco, time, sys, re, numpy as np
s = open("scene_head_look.xml").read(); opt = sys.argv[1]
s = re.sub(r"<option[^>]*>", f'<option timestep="0.001" gravity="0 0 -9.81" integrator="discrete" {opt}/>', s, count=1)
m = mujoco.MjModel.from_xml_string(s); d = mujoco.MjData(m)
for i in range(500): mujoco.mj_step(m, d)
t = time.time()
for i in range(200): mujoco.mj_step(m, d)
print(f"{opt:70s} {(time.time()-t)/200*1000:6.1f} ms/step  ncon {d.ncon}  max speed {np.abs(d.qvel).max():.2f}  finite {np.isfinite(d.qpos).all()}", flush=True)
