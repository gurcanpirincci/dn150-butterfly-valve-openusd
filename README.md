# DN 150 Industrial Butterfly Valve — Articulated OpenUSD Asset (MuJoCo-Validated)

A code-generated, simulation-ready **OpenUSD (`.usda`)** model of an industrial **DN 150 wafer butterfly valve** featuring a **2-DoF articulated locking mechanism**: a quarter-turn handle (`0°–90°`) interlocked with a spring-loaded **release latch (*Entriegelungshebel*)** and a 10-notch **index plate (*Rastscheibe*)**.

Built from the same procedural geometry pipeline as my interactive Three.js browser visualizer — exported to native OpenUSD and validated locally in **Google DeepMind MuJoCo 4.2** using a **Franka Emika Panda** arm.

## v1.2 · Drop-In Native MuJoCo Import (Holds on Default Settings)

As of **`v1.2`** (PR [#1](https://github.com/gurcanpirincci/dn150-butterfly-valve-openusd/pull/1) by [@satyamdas03](https://github.com/satyamdas03)), each of the 9 index-plate detent teeth is modeled as two thin boxes (`1.6 mm` thick) whose outer faces are square to the resting locking lug. The standalone USD holds **`5`, `8`, and `100 N·m` for `180 s` across all 18 notch/direction cases even on bare MuJoCo default solver settings** — no solver workaround required:

```python
import mujoco as mj
model = mj.MjSpec.from_file("exports/valve.usda").compile()
```

For the full Franka Panda workbench demo (`sim/scene.xml`), the scene still uses:

```xml
<option timestep="0.001" integrator="implicitfast" cone="elliptic" impratio="50"/>
```

[Validation and limitations](VALIDATION.md) · [Changelog](CHANGELOG.md)

The preview images and video below show the `v1.0` visual capture. Current `v1.2` measurements are listed below and in [`VALIDATION.md`](VALIDATION.md).

![Squeeze to unlock — 0.68 mm lug clearance](media/preview_unlock.png)
![Locked open at 89.9° after spring return](media/preview_relocked.png)

> **Demo video (16:9, 60 FPS, silent, 0.6× playback):** [`media/DN150_Franka_Landscape_16x9.mp4`](media/DN150_Franka_Landscape_16x9.mp4)

---

## Key Technical Specs & Honest Scope

| Property | Value |
|---|---|
| **Asset format** | Native OpenUSD ASCII (`exports/valve.usda`, `metersPerUnit = 1.0`, `upAxis = Z`, 62 visual meshes) |
| **Native MuJoCo import** | Loaded directly via `mujoco.MjSpec.from_file('exports/valve.usda')` (`mujoco==4.2.0` + `mujoco-usd==4.2.0`) — **no MJCF rewrite** |
| **Articulation (2 passive DOFs)** | `/Valve/valve_joint` (`Z` axis, `0°–90°`, damping `0.075 N·m·s/rad`) + `/Valve/latch_joint` (`Y` axis, `-8.65°..0°`, return spring `0.65 N·m/rad`, damping `0.012 N·m·s/rad`) |
| **Physical detent interlock** | 9 index-plate teeth (`5°..85°`, two square-faced boxes per tooth) + moving locking lug collider (`lug`). Holds `< 0.60°` travel (`< 0.02°` lift) across all 18 notch/direction cases under `5 / 8 / 100 N·m` for `180 s` on **both** bare MuJoCo defaults and documented scene options |
| **Validation controller** | **Deterministic damped least-squares IK** (`sim/run_demo.py`) used strictly to validate asset kinematics, spring return, and bilateral contact physics *(not a learned RL/VLA policy)* |
| **Dynamics note** | Geometry-derived dry-bench estimates (`2.93 kg` moving assembly with full COM + principal inertia tensor, `0.045 kg` latch, `6.0 kg` fixed base, simplified analytic colliders) for mechanism & contact validation. Material densities are assumed (`7900 / 7850 / 1100 kg/m³`); no pressure load or measured breakaway torque is modeled |

---

## Verified Physics Results (MuJoCo 4.2.0 · v1.2)

- **Latch lift via lower finger contact:** `8.655°` (`0.677 mm` minimum simulated lug clearance above index-plate teeth during sweep)
- **Contact-driven quarter turn:** `0.0° → 89.808°` (`24.97 N` peak summed finger normal force, `0` missed bilateral contact steps, `0` unexpected contacts, `0` solver warnings)
- **Spring return & re-lock:** Latch snaps back to `0.000°` inside the `90°` notch upon finger release; reverse torque test (`-0.15 N·m`) holds within `0.437°`
- **Negative controls (`--controls`):**
  - **Control A (Locked detent torque `+0.15 N·m`):** Blocked at `0.439°` (`23.19 N` lug/tooth reaction)
  - **Control B (No-contact replay):** `0.000°` valve motion, `0.000°` final latch motion
- **Sustained locked-detent sweeps (`sim/stress.py` & `sim/long_hold.py`, `0` warnings):**
  - **Bare MuJoCo defaults (`180 s`, all 18 notch/direction cases):** `5 N·m` (`0.489°` travel), `8 N·m` (`0.511°`), `100 N·m` (`0.599°` travel / `0.019°` max lift) — **`18/18` held**
  - **Documented scene options (`180 s`, all 18 notch/direction cases):** `5 N·m` (`0.464°`), `8 N·m` (`0.484°`), `100 N·m` (`0.582°` travel / `0.006°` max lift) — **`18/18` held**

---

## Quick Start (macOS / Linux)

### 1. Verify Standalone OpenUSD Asset (No Robot Required)
```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python scripts/verify_usda.py
python scripts/mass_estimate.py 0.25
python sim/long_hold.py
```

### 2. Run the Franka Panda Contact Demo, Controls & Sustained Torque Sweep
Clone the open-source Franka Panda model from [`google-deepmind/mujoco_menagerie`](https://github.com/google-deepmind/mujoco_menagerie):
```bash
git clone --filter=blob:none --sparse --depth=1 \
  https://github.com/google-deepmind/mujoco_menagerie.git assets/mujoco_menagerie
git -C assets/mujoco_menagerie sparse-checkout set franka_emika_panda
git -C assets/mujoco_menagerie fetch --depth=1 origin 0b8773ab17a2472e819ac366cd9f73d4df352435
git -C assets/mujoco_menagerie checkout --detach FETCH_HEAD
```

Run the validation suite or launch the live 3D viewer:
```bash
# Run locked-detent and no-contact negative controls + sustained torque sweep
python sim/run_demo.py --controls
python sim/stress.py

# Run full contact simulation and export 5 inspection stills
python sim/run_demo.py --preview-frames

# Launch live interactive MuJoCo viewer (Space pauses, R replays)
python sim/run_demo.py --viewer
```

---

## Repository Contents

- `exports/valve.usda` — Standalone 2-DoF articulated OpenUSD DN 150 butterfly valve (square-faced split detent teeth)
- `scripts/verify_usda.py` — Standalone OpenUSD + native MuJoCo 4.2 + 18-box tooth geometry + inertia sanity + zero-gravity spring-return verifier
- `scripts/mass_estimate.py` — Read-only solid ray-integration audit for `handle_link` volume, mass, COM, and principal inertia
- `sim/scene.xml` — MuJoCo workbench scene mounting `exports/valve.usda` alongside Franka Panda
- `sim/run_demo.py` — Deterministic IK side-squeeze manipulation controller, negative controls, and live viewer
- `sim/stress.py` — 16 s sustained locked-detent torque regression sweep across bare defaults, configured USD, and full scene (`0°` & `90°`)
- `sim/long_hold.py` — 180 s extended locked-detent drift check at `±100 N·m` across bare defaults and documented options (`0°`, `40°`, `90°`)
- `VALIDATION.md` — Full `v1.2` validation report (`v1.0 → v1.1 → v1.2` comparison) and explicit limitations
- `CHANGELOG.md` — Release history and contributor acknowledgments
- `validation.log` — Captured raw output from the full `v1.2` reproduction suite
- `media/` — Synchronized 16:9 validation video (`0.6×` playback) and high-res stills (`v1.0` capture)

---

## About & Commercial Inquiries

Created by **Gürcan Pirincci** — building interactive Three.js 3D product configurators for German *Maschinenbau* and simulation-ready **OpenUSD** industrial assets for robotics & Physical AI teams.

- **Interactive Three.js Web Demo:** [Live DN 150 3D Configurator](https://dn150-industrial-3d-experience.gurcanpirincci.chatgpt.site)
- **LinkedIn:** [Gürcan Pirincci](https://www.linkedin.com/in/gurcanpirincci/)

---

## License

- Valve OpenUSD asset (`exports/valve.usda`) and scripts in this repository are released under the **Apache-2.0 License** (see [`LICENSE`](LICENSE)).
- The Franka Emika Panda model is fetched separately from [`google-deepmind/mujoco_menagerie`](https://github.com/google-deepmind/mujoco_menagerie) under its own Apache-2.0 license.
