# Fish Gripper V13

A gripper for lifting whole catfish out of a bucket with a FAIRINO FR5 arm: a bought SMC MHL2-20D2Z wide-opening air gripper, two 3D-printed J-shaped fingers with open rails, and 72 sprung pins per finger.

**Status: design and MuJoCo simulation only. Nothing has been built or tested on a real fish.**

**Project page (English / 中文): [longjiangzhujiao.github.io/Robotic-Fish-Handling-and-Processing](https://longjiangzhujiao.github.io/Robotic-Fish-Handling-and-Processing/)** — opens directly in the browser. 中文说明见 [`README_zh.md`](README_zh.md).

## Contents

| Folder | What it holds |
|---|---|
| `drawings/` | Four A1 engineering drawings (PNG and PDF), one per configuration: spring pins (main), suction, covers only, pins + suction |
| `cad/model.py` | Parametric CAD source (CadQuery) |
| `cad/parts/` | STL and STEP of every printed part, STEP assemblies of the four configurations |
| `renders/` | Renders of the four configurations |
| `sim/` | MuJoCo scene builder (`build_scene.py`) and grasp script (`run_grasp.py`) |
| `results/` | Summary tables and the runs shown on the project page (animations and reports) |
| `tools/` | Scripts that produce the drawings, renders and concept sketches |
| `web/` | The project page and its images |

## Key numbers

- Finger gap 162–262 mm (100 mm stroke); 348 mm wide when open; 293 mm tall.
- 72 pins per finger (M3 x 50 screws on soft springs, 0.015 N/mm), 40 mm proud, 38 mm travel; the pins are not locked.
- Tool mass 2.87 kg (main configuration); simulated fish 3.7 kg, 592 mm.
- Parts and material cost about US$1,000 without the robot (list prices seen on 2026-12-05).

## Simulation results in short

- Head up, tail up and lying flat were each lifted in MuJoCo with the main configuration.
- Removing the pins makes the tail-up grasp fail; locking the pins changes almost nothing.
- The fish shifts 1–3 cm in the gripper after lifting.
- Fish friction and stiffness are assumed values; each condition was run once.

## Not included

- The catfish 3D model and the fish meshes derived from it, so the simulation cannot be re-run from this repository alone.
- The full simulation results (about 5 GB).

## Regenerating

```
conda activate fishcad
cd tools && python drawing_v13.py     # drawings
cd tools && python render_v13.py      # renders
cd web && ./build.sh                  # rebuild index.html from web/src/
```
