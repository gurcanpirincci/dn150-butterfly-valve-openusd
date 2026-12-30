# DN 150 · v1.1 Validation Report
30 December 2026 · MuJoCo 4.2.0 · native OpenUSD (`.usda`) · local simulation only

Compared against `v1.0` ([`bf4ba52`](https://github.com/gurcanpirincci/dn150-butterfly-valve-openusd/tree/bf4ba52959eba7386a2a9d01b78b01b95f932778)). Satyam Das flagged the standalone USD's dependence on scene solver settings and the shared `0.60 kg` moving assembly mass. See [`validation.log`](validation.log) for raw command output.

---

## 1. Locked-Detent Sustained Torque Sweep

Each trial starts locked in an end notch (`0°` closed or `90°` open), leaves the latch free (no squeeze), ramps stem torque linearly over `1 s`, and holds for `15 s` (`16 s` total simulated time). A trial stops early if valve travel exceeds `10°` (one notch escape). Configured `v1.1` acceptance requires peak travel `< 1°`, peak latch lift `< 1°`, completion of the full `16.000 s` trial, and zero solver warnings. Bare USD (MuJoCo defaults: `timestep=0.002`, Euler, pyramidal cone, `impratio=1`) is reported as a diagnostic.

### Closed notch (`0°`, positive torque)

| Load | `v1.0` bare escape | `v1.0` scene (`impratio=5`) | `v1.1` bare escape | `v1.1` configured (`impratio=50`) peak travel / lift |
|---|---|---|---|---|
| `+5 N·m` | `7.42 s` | held `16 s` | `7.472 s` | `0.526°` / `0.236°` (held `16.000 s`) |
| `+8 N·m` | `4.15 s` | held `16 s` | `4.180 s` | `0.567°` / `0.345°` (held `16.000 s`) |
| `+100 N·m` | `1.75 s` | escaped `13.22 s` | `1.768 s` | `0.671°` / `0.772°` (held `16.000 s`) |

### Open notch (`90°`, reverse torque)

| Load | `v1.1` bare escape | `v1.1` configured (`impratio=50`) peak travel / lift |
|---|---|---|
| `-5 N·m` | `7.472 s` | `0.526°` / `0.236°` (held `16.000 s`) |
| `-8 N·m` | `4.180 s` | `0.567°` / `0.345°` (held `16.000 s`) |
| `-100 N·m` | `1.768 s` | `0.671°` / `0.772°` (held `16.000 s`) |

Both `scene options on USD` (standalone valve with `scene.xml` options applied) and `full scene` (valve mounted alongside Franka Panda) produced identical results and passed all six configured trials with zero warnings. With revised mass alone and the `v1.0` scene settings (`impratio=5`), `+100 N·m` still escaped at `13.26 s`; raising `impratio` from `5` to `50` eliminated notch escape across the full 16 s window.

Because global solver options affect all contacts in a scene, raising `impratio` to `50` caused the `v1.0` Panda grip setpoint (`11 mm` half-gap) to lose bilateral contact for 5 simulation steps. Adjusting the half-gap setpoint in `sim/run_demo.py` from `11 mm` to `7 mm` restored uninterrupted bilateral contact (`0` missed sweep steps; peak summed finger normal force `19.33 N → 24.97 N`; actual gap remains contact-limited).

The full contact-driven quarter turn went from `89.888°` (`v1.0`) to `89.808°` (`v1.1`) with the same `0.677 mm` minimum lug clearance, `0` unexpected contacts, and `0` solver warnings. Short detent checks (`±0.15 N·m` for `0.5 s`, threshold tightened from `5°` to `0.5°`) peaked at `0.465°` (`0°` closed) and `0.460°` (`90°` open). Both no-contact controls passed (`0.0000°` peak valve motion).

---

## 2. Geometry-Derived Mass Properties & Multi-Axis Cross-Check

The butterfly disc faces and rim are exported as separate meshes (`disc_0`..`disc_n`), so the `145.46 cm³` signed volume of `disc_1` alone does not enclose the full disc. Integrating all 24 `handle_link` visual meshes simultaneously (counting overlaps once, dense material wins) with assumed solid densities (`disc: 7900 kg/m³`, `other metal: 7850 kg/m³`, `polymer grip: 1100 kg/m³`) yields:

- **Volumes (`0.25 mm` Y-ray grid, `0` unbalanced columns of `430,995`):** `223.94 cm³` disc (`~1.77 kg`), `140.38 cm³` spindles/lever/collar (`~1.10 kg`), `49.26 cm³` polymer grip (`~0.054 kg`)
- **Total `handle_link` mass:** **`2.925303 kg`** (previously `0.60 kg`)
- **Center of mass (`handle_link`):** `(0.020352129, -0.0000238285, 0.21261036) m`
- **Principal inertia (`handle_link`):** `(0.00638264, 0.03640142, 0.04255863) kg·m²` with principal axes quaternion `(-0.4131598, -0.4130951, -0.57382804, 0.57391006)` (`w, x, y, z`)
- **Numerical cross-checks:**
  - `0.5 mm` Y-ray grid gave `2.9273 kg` (`0/107,773` unbalanced columns)
  - Independent `0.5 mm` X-ray (`0/34,369` unbalanced) and Z-ray (`0/29,034` unbalanced) integrations gave `2.9279 kg` and `2.9280 kg` (`< 0.03%` cross-axis spread)
  - Generator reproducibility: `exports/valve.usda` was regenerated end-to-end from the synchronized export pipeline with zero visual geometry diff against `v1.0` (`bf4ba52`) — only the 4 `handle_link` mass-property attributes changed
  - Rigid-body sanity (`scripts/verify_usda.py`): all three links (`base_link`, `handle_link`, `latch_link`) pass positive-definite inertia, triangle inequality (`I1 + I2 >= I3`), unit quaternion norm (`|q| = 1`), and COM inside the visual bounding box. Only `handle_link` also undergoes reconstructed 3×3 inertia tensor verification (`atol = 3e-8`)

Solid visual geometry can overestimate hollow castings; no measured OEM bill of materials is available. The independent `0.045 kg` latch and fixed `6.0 kg` base retain their `v1.0` estimates.

---

## 3. Reproduce

Follow the `README.md` setup with `google-deepmind/mujoco_menagerie` Panda at `0b8773ab17a2472e819ac366cd9f73d4df352435`, then run from the release root:

```sh
python scripts/mass_estimate.py 0.5
python scripts/mass_estimate.py 0.25
python scripts/verify_usda.py
python sim/run_demo.py --controls
python sim/run_demo.py
python sim/stress.py
python sim/long_hold.py
```

---

## 4. Explicit Limitations

- Importing `exports/valve.usda` with MuJoCo default solver settings (`cone="pyramidal"`, `impratio="1"`) still allows sustained-load latch slip (`~1.8–7.5 s` at `5–100 N·m`). Always configure scene solver options explicitly.
- Only the two end notches (`0°` closed `+` and `90°` open `-`) were swept for `16 s`. The separate 180 s standalone diagnostic used a 1 s ramp and stopped at the first travel beyond 10°. With configured options, all four trials (0° +100, 90° −100, 40° ±100 N·m) escaped at 130.900 s. Other intermediate notches, pressurized fluid torque, fatigue, and learned RL/VLA policies remain unverified.
- A dry-bench locked torque probe is distinct from a pressurized DN 150 valve's real operating torque. No hardware certification or rating is implied.
