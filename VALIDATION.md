# DN 150 · v1.2 Validation Report
31 December 2026 · MuJoCo 4.2.0 · native OpenUSD (`.usda`) · local simulation only

Compared against `v1.0` ([`bf4ba52`](https://github.com/gurcanpirincci/dn150-butterfly-valve-openusd/tree/bf4ba52959eba7386a2a9d01b78b01b95f932778)) and `v1.1` ([`2fdde9e`](https://github.com/gurcanpirincci/dn150-butterfly-valve-openusd/tree/2fdde9e418da555f4a4037955332bf91aa2d76f9)). PR [#1](https://github.com/gurcanpirincci/dn150-butterfly-valve-openusd/pull/1) by **Satyam Das (`@satyamdas03`)** diagnosed the `~4.5°` tooth/lug contact misalignment and replaced each single detent tooth box with two square-faced thin boxes (`tooth_XX` and `tooth_XX_b`). See [`validation.log`](validation.log) for raw command output.

---

## 1. Root Cause & Geometry Fix (`v1.1 → v1.2`)

In `v1.0` and `v1.1`, each index-plate detent tooth (`tooth_05..85`) was a single `3.55 mm` box rotated to the tooth midpoint (`5°, 15°, ..., 85°`). Because the lug rests near `0.5°` inside each `10°` notch, the lug met the tooth face `~4.5°` off square, creating a shallow wedge component that slowly ramped the latch upward under sustained load (`1.768 s` escape at `100 N·m` on MuJoCo defaults; `130.900 s` escape even with `v1.1`'s `impratio=50`, `cone="elliptic"` settings).

In `v1.2`, each tooth at angle `A` is split into two `1.6 mm`-thick boxes rotated to `A - 4.5°` (`tooth_XX`) and `A + 4.5°` (`tooth_XX_b`), with outer faces `±1.95 mm` from the tooth center at `r = 50 mm`. All 62 visual meshes, joints, masses, inertia tensors, and contact parameters remain unchanged, and the synchronized export pipeline regenerates `exports/valve.usda` directly from this exact formula.

---

## 2. Locked-Detent Sustained Torque Results (`v1.0 → v1.1 → v1.2`)

Each trial starts locked in a notch, leaves the latch free (no squeeze), ramps stem torque linearly over `1 s`, and holds for the remainder of the trial (`16 s` in `sim/stress.py`, `180 s` in `sim/long_hold.py`). Acceptance requires peak travel `< 1°`, peak latch lift `< 1°`, full hold duration, and zero solver warnings.

### 16 s regression sweep (`sim/stress.py`, `0°` closed `+` & `90°` open `-`)

| Mode & Load | `v1.0` (`bf4ba52`) | `v1.1` (`2fdde9e`) | `v1.2` peak travel / lift (held `16.000 s`) |
|---|---|---|---|
| Bare defaults · `±5 N·m` | escaped `7.42 s` | escaped `7.472 s` | **`0.489°` / `0.019°`** |
| Bare defaults · `±8 N·m` | escaped `4.15 s` | escaped `4.180 s` | **`0.511°` / `0.019°`** |
| Bare defaults · `±100 N·m` | escaped `1.75 s` | escaped `1.768 s` | **`0.599°` / `0.019°`** |
| Configured scene · `±5 N·m` | held `16 s` | `0.526°` / `0.236°` | **`0.464°` / `0.006°`** |
| Configured scene · `±8 N·m` | held `16 s` | `0.567°` / `0.345°` | **`0.484°` / `0.006°`** |
| Configured scene · `±100 N·m` | escaped `13.22 s` | `0.671°` / `0.772°` | **`0.582°` / `0.006°`** |

### Extended 180 s drift check & full 18-notch matrix

* **`sim/long_hold.py` (`180 s` at `±100 N·m`, `0°`, `40° ±`, `90°`):** **`8/8` held** (`0` warnings) across **both** bare MuJoCo defaults (`max travel 0.599°`, `max lift 0.019°`) and documented scene options (`max travel 0.582°`, `max lift 0.006°`). Previously escaped at `1.768 s` (defaults) and `130.900 s` (`v1.1` documented options).
* **Full 18-notch matrix (`0°..90°` in both valid directions, `180 s`):**
  * Bare MuJoCo defaults (`5 / 8 / 100 N·m`): **`18 / 18 / 18` of `18` held** (`0` warnings).
  * Documented scene options (`5 / 8 / 100 N·m`): **`18 / 18 / 18` of `18` held** (`0` warnings).
  * Squeeze-to-release under `0`, `0.15`, and `5 N·m` lever preload: **`18/18` released** on both defaults and documented options.
* **Loaded-squeeze tradeoff:** Unloaded latch squeeze is unchanged (`0.103 N·m`). Under a `5 N·m` lever load, releasing the latch requires slightly more squeeze (`3.18` vs. `2.84 N·m` configured; `1.62` vs. `0.60 N·m` defaults) because the removed `4.5°` wedge no longer pushes the latch upward under load.
* **Split-tooth interior gap edge case:** The two `1.6 mm` halves leave a `0.082–1.338 mm` interior gap (`0.710 mm` at `r = 50 mm`). Because the locking lug is `4.10 mm` wide (>3× wider than the max gap), dropping the latch directly onto split-tooth centers (`5°` and `45°`) settles cleanly on top (`z = 331.00 mm`, `latch = -7.12°`, `0` warnings, zero snagging).

---

## 3. Franka Panda Manipulation, Controls & Mass Verification

* **Franka Panda full sequence (`sim/run_demo.py`):** `0.0° → 89.808°`, `0.677 mm` minimum lug clearance, `24.97 N` peak summed finger normal force, `0` missed bilateral contacts, `0` unexpected contacts, `0` solver warnings. All 5 preview stills (`--preview-frames`) rendered and visually checked.
* **Negative controls (`sim/run_demo.py --controls`):** `0°` locked `+0.15 N·m` peaked at `0.439°` (`23.19 N`); `90°` reverse lock `-0.15 N·m` peaked at `0.437°` (`12.16 N`); both no-contact controls produced `0.0000°` valve motion.
* **Geometry-derived `handle_link` mass (`scripts/mass_estimate.py`):** Unchanged from `v1.1` (`2.925303 kg` at `0.25 mm` Y-ray grid, `0/430,995` unbalanced columns; `0.5 mm` X/Y/Z cross-check spread `< 0.03%`). All three rigid bodies pass positive-definite inertia, triangle inequality, unit quaternion, and COM-in-bbox checks in `scripts/verify_usda.py`; `handle_link` additionally passes reconstructed 3×3 inertia tensor verification (`atol = 3e-8`). External `robocad-check` reported `0` failures on the `.usda` (1 expected informational warning on passive-joint effort/velocity limits).

---

## 4. Reproduce

Follow `README.md` setup with `google-deepmind/mujoco_menagerie` Panda at `0b8773ab17a2472e819ac366cd9f73d4df352435`, then run from the release root:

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

## 5. Explicit Limitations

- Tested locally in MuJoCo `4.2.0` (`usd-core 25.11`) only. NVIDIA Isaac Sim, Newton, and other physics engines remain untested.
- Solid visual geometry with assumed material densities (`7900 / 7850 / 1100 kg/m³`) is a dry-bench estimate, not a measured OEM bill of materials.
- Holds longer than `180 s`, pressurized fluid torque, mechanical fatigue, and learned RL/VLA policies remain unverified. No hardware certification or rating is implied.
