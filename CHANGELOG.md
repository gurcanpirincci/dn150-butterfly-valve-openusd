# Changelog

## v1.1 (2026-12-30)
- **Solver portability & documentation:** Documented near the top of `README.md` that bare OpenUSD import under MuJoCo defaults allows sustained-load latch slip, with copy-pasteable XML and Python solver snippets (`timestep=0.001`, `implicitfast`, `cone="elliptic"`, `impratio=50`).
- **Sustained locked-detent regression suite (`sim/stress.py`):** Added 16-second sustained torque sweep (`1 s` ramp + `15 s` hold) across `±5`, `±8`, and `±100 N·m` at both `0°` closed and `90°` open notches.
- **Geometry-derived `handle_link` dynamics (`exports/valve.usda` + `scripts/mass_estimate.py`):** Regenerated `valve.usda` from the synchronized export pipeline with solid ray-integrated `handle_link` mass (`0.60 kg → 2.9253 kg`), center of mass, full principal inertia tensor, and orientation quaternion.
- **Scene & verifier hardening:** Raised `sim/scene.xml` `impratio` from `5` to `50`, adjusted Panda finger half-gap preload in `sim/run_demo.py` (`11 mm → 7 mm`) for uninterrupted bilateral contact, tightened short detent acceptance (`5° → 0.5°`), and added inertia/triangle-inequality/COM-in-bbox checks across all three rigid bodies in `scripts/verify_usda.py`.
- **Validation report:** Added [`VALIDATION.md`](VALIDATION.md) and [`validation.log`](validation.log) comparing `v1.1` against `v1.0` (`bf4ba52`).
- Added a standalone drift test at 100 N·m. Travel exceeded 10° at 130.900 s with configured options.
- **Thanks:** Credit to **Satyam Das** (RoboCAD) for independently stress-testing `valve.usda` in MuJoCo 4.2 and flagging both solver portability and moving-assembly mass consistency.

## v1.0 (2026-12-28)
- Initial public release (`bf4ba52`): 2-DoF articulated DN 150 butterfly valve OpenUSD asset (`exports/valve.usda`), native MuJoCo 4.2 verifier, Franka Emika Panda contact manipulation demo, and negative controls.
