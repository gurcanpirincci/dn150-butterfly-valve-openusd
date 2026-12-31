# Changelog

## v1.2 (2026-12-31)
- **Square-faced split detent teeth (PR [#1](https://github.com/gurcanpirincci/dn150-butterfly-valve-openusd/pull/1) by [@satyamdas03](https://github.com/satyamdas03)):** Replaced each single `3.55 mm` detent tooth box (`tooth_05..85`) with two `1.6 mm` boxes (`tooth_XX` and `tooth_XX_b`) rotated `±4.5°` so each outer face sits square to the resting locking lug (`±1.95 mm` from tooth center at `r = 50 mm`). Eliminates the `~4.5°` wedge ramp that caused slow upward latch drift under sustained load.
- **Drop-in default-solver hold:** The standalone `.usda` now holds `5`, `8`, and `100 N·m` for `180 s` across all 18 notch/direction cases (`0°..90°`) on **both** bare MuJoCo defaults (`max lift 0.019°`) and documented scene options (`max lift 0.006°`), with zero solver tuning required.
- **Hardened verifier & regression suite:** `scripts/verify_usda.py` validates position, size, and orientation quaternion for all 18 tooth boxes; `sim/run_demo.py` matches detent contact against both tooth halves; `sim/stress.py` and `sim/long_hold.py` now enforce pass criteria on bare MuJoCo defaults as well as documented scene options.
- **Synchronized export pipeline & updated docs:** Ported the split-tooth formula into the procedural generator and updated `README.md`, `VALIDATION.md`, and `validation.log`.
- **Contributor credit:** Special thanks to **Satyam Das (`@satyamdas03`, RoboCAD)** for diagnosing the `4.5°` contact misalignment, contributing PR #1, and running the 18-notch verification suite.

## v1.1 (2026-12-30)
- Documented standalone MuJoCo solver options (`timestep=0.001`, `implicitfast`, `cone="elliptic"`, `impratio=50`), added `sim/stress.py` and `sim/long_hold.py` (`130.9 s` drift diagnostic at `100 N·m`), recalculated `handle_link` dynamics from geometry (`0.60 → 2.9253 kg`), and added rigid-body inertia sanity checks in `scripts/verify_usda.py`. Credited Satyam Das for solver portability and mass feedback.

## v1.0 (2026-12-28)
- Initial public release (`bf4ba52`): 2-DoF articulated DN 150 butterfly valve OpenUSD asset (`exports/valve.usda`), native MuJoCo 4.2 verifier, Franka Emika Panda contact manipulation demo, and negative controls.
