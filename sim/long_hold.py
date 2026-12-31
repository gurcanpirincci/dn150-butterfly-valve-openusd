"""Extended 180 s standalone locked-detent drift check at 100 Nm (no squeeze).

Tests both MuJoCo defaults and documented scene options across closed (0 deg),
open (90 deg), and intermediate (40 deg, both directions) notches.
"""
from pathlib import Path
import math
import mujoco as mj

ASSET = Path(__file__).resolve().parents[1] / 'exports/valve.usda'


def probe(model, start, torque):
    data = mj.MjData(model)
    hinge = model.joint('/Valve/valve_joint')
    latch = model.joint('/Valve/latch_joint')
    data.qpos[hinge.qposadr[0]] = math.radians(start)
    mj.mj_forward(model, data)
    dt = model.opt.timestep
    peak_travel = peak_lift = 0.0
    for step in range(round(180 / dt)):
        data.qfrc_applied[hinge.dofadr[0]] = torque * min(1., step * dt)
        mj.mj_step(model, data)
        travel = abs(math.degrees(data.qpos[hinge.qposadr[0]]) - start)
        lift = abs(math.degrees(data.qpos[latch.qposadr[0]]))
        if data.warning.number.any() or not (math.isfinite(travel) and math.isfinite(lift)):
            raise RuntimeError('Unexpected solver warning or invalid state')
        peak_travel = max(peak_travel, travel)
        peak_lift = max(peak_lift, lift)
        if travel > 10:
            print(f'{start:2d} deg, {torque:+4d} Nm: exceeded 10 deg at {data.time:.3f} s')
            return False
    print(f'{start:2d} deg, {torque:+4d} Nm: held 180.000 s | peak travel {peak_travel:.3f} deg | peak lift {peak_lift:.3f} deg')
    return peak_travel < 1.0 and peak_lift < 1.0


if __name__ == '__main__':
    ok = True
    for label, configured in [('bare USD (MuJoCo defaults)', False), ('documented scene options', True)]:
        spec = mj.MjSpec.from_file(str(ASSET))
        if configured:
            spec.option.timestep = .001
            spec.option.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
            spec.option.cone = mj.mjtCone.mjCONE_ELLIPTIC
            spec.option.impratio = 50
        model = spec.compile()
        print(f'=== {label} ===')
        for start, torque in [(0, 100), (90, -100), (40, 100), (40, -100)]:
            ok &= probe(model, start, torque)
    if not ok:
        raise SystemExit('Extended 180 s lock check failed')
    print('PASS extended 180 s drift check (8/8 trials, defaults & documented options)')
