# DN 150 Industrial Butterfly Valve — Articulated OpenUSD Asset (MuJoCo-Validated)

A code-generated, simulation-ready **OpenUSD (`.usda`)** model of an industrial **DN 150 wafer butterfly valve** featuring a **2-DoF articulated locking mechanism**: a quarter-turn handle (`0°–90°`) interlocked with a spring-loaded **release latch (*Entriegelungshebel*)** and a 10-notch **index plate (*Rastscheibe*)**.

Built from the same procedural geometry pipeline as my interactive Three.js browser visualizer — exported to native OpenUSD and validated locally in **Google DeepMind MuJoCo 4.2** using a **Franka Emika Panda** arm.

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
| **Physical detent interlock** | 9 index-plate teeth (`5°..85°`) + moving locking lug collider (`lug`). At `0°` or `90°`, the valve physically blocks rotation (`< 0.5°` under `±0.15 N·m`) until the latch is lifted |
| **Validation controller** | **Deterministic damped least-squares IK** (`sim/run_demo.py`) used strictly to validate asset kinematics, spring return, and bilateral contact physics *(not a learned RL/VLA policy)* |
| **Dynamics note** | Dry-bench estimated parameters (`0.60 kg` moving assembly, `0.045 kg` latch, simplified analytic colliders) for mechanism & contact validation. Real pressurized DN 150 breakaway torque (typically `40–100+ N·m`) can be parameterized per client datasheet |

---

## Verified Physics Results (MuJoCo 4.2)

- **Latch lift via lower finger contact:** `8.655°` (`0.677 mm` minimum simulated lug clearance above index-plate teeth during sweep)
- **Contact-driven quarter turn:** `0.0° → 89.888°` (`19.33 N` peak summed finger normal force, `0` unexpected contacts, `0` solver warnings)
- **Spring return & re-lock:** Latch snaps back to `0.000°` inside the `90°` notch upon finger release; reverse torque test (`-0.15 N·m`) holds within `0.462°`
- **Negative controls (`--controls`):**
  - **Control A (Locked detent torque `+0.15 N·m`):** Blocked at `0.461°` (`21.00 N` lug/tooth reaction)
  - **Control B (No-contact replay):** `0.000°` valve motion, `0.000°` final latch motion

---

## Quick Start (macOS / Linux)

### 1. Verify Standalone OpenUSD Asset (No Robot Required)
```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python scripts/verify_usda.py
```

### 2. Run the Franka Panda Contact Demo & Negative Controls
Clone the open-source Franka Panda model from [`google-deepmind/mujoco_menagerie`](https://github.com/google-deepmind/mujoco_menagerie):
```bash
git clone --filter=blob:none --sparse --depth=1 \
  https://github.com/google-deepmind/mujoco_menagerie.git assets/mujoco_menagerie
git -C assets/mujoco_menagerie sparse-checkout set franka_emika_panda
```

Run the validation tests or launch the live 3D viewer:
```bash
# Run locked-detent and no-contact negative controls
python sim/run_demo.py --controls

# Run full contact simulation and export 5 inspection stills
python sim/run_demo.py --preview-frames

# Launch live interactive MuJoCo viewer (Space pauses, R replays)
python sim/run_demo.py --viewer
```

---

## Repository Contents

- `exports/valve.usda` — Standalone 2-DoF articulated OpenUSD DN 150 butterfly valve
- `scripts/verify_usda.py` — Standalone OpenUSD + native MuJoCo 4.2 + zero-gravity spring-return verifier
- `sim/scene.xml` — MuJoCo workbench scene mounting `exports/valve.usda` alongside Franka Panda
- `sim/run_demo.py` — Deterministic IK side-squeeze manipulation controller, negative controls, and live viewer
- `media/` — Synchronized 16:9 validation video (`0.6×` playback) and high-res stills

---

## About & Commercial Inquiries

Created by **Gürcan Pirincci** — building interactive Three.js 3D product configurators for German *Maschinenbau* and simulation-ready **OpenUSD** industrial assets for robotics & Physical AI teams.

- **Interactive Three.js Web Demo:** [Live DN 150 3D Configurator](https://dn150-industrial-3d-experience.gurcanpirincci.chatgpt.site)
- **LinkedIn:** [Gürcan Pirincci](https://www.linkedin.com/in/gurcanpirincci/)

---

## License

- Valve OpenUSD asset (`exports/valve.usda`) and scripts in this repository are released under the **Apache-2.0 License** (see [`LICENSE`](LICENSE)).
- The Franka Emika Panda model is fetched separately from [`google-deepmind/mujoco_menagerie`](https://github.com/google-deepmind/mujoco_menagerie) under its own Apache-2.0 license.
