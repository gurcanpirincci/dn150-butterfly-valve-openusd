"""Standalone drift diagnostic. Escape time is an observation, not a rating."""
from pathlib import Path
import math
import mujoco as mj


def probe(model, start, torque):
    data = mj.MjData(model)
    hinge = model.joint('/Valve/valve_joint')
    data.qpos[hinge.qposadr[0]] = math.radians(start)
    mj.mj_forward(model, data)
    dt = model.opt.timestep
    for step in range(round(180 / dt)):
        data.qfrc_applied[hinge.dofadr[0]] = torque * min(1., step * dt)
        mj.mj_step(model, data)
        travel = abs(math.degrees(data.qpos[hinge.qposadr[0]]) - start)
        if data.warning.number.any() or not math.isfinite(travel):
            raise RuntimeError('Unexpected solver warning or invalid state')
        if travel > 10:
            print(f'{start} deg, {torque:+} Nm: exceeded 10 deg at {data.time:.3f} s')
            return
    print(f'{start} deg, {torque:+} Nm: no escape through 180 s')


if __name__ == '__main__':
    spec = mj.MjSpec.from_file(str(Path(__file__).resolve().parents[1] / 'exports/valve.usda'))
    spec.option.timestep = .001
    spec.option.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone = mj.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 50
    model = spec.compile()
    for start, torque in [(0, 100), (90, -100), (40, 100), (40, -100)]:
        probe(model, start, torque)
