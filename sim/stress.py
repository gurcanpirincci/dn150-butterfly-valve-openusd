"""Sustained locked-detent torque sweep (no squeeze).

Tests both closed (0 deg, +5/+8/+100 Nm) and open (90 deg, -5/-8/-100 Nm) end notches
across bare MuJoCo defaults, configured standalone USD, and full Franka workbench scene.
First passage beyond 10 degrees of travel from the starting notch is a notch escape.
"""
import math
import numpy as np
import mujoco as mj
import run_demo as demo


def test(model, full, start_deg, torque):
    data = demo.initialize(model, demo.Planner(model)) if full else mj.MjData(model)
    joint = model.joint(demo.HINGE if full else '/Valve/valve_joint')
    if start_deg != 0:
        data.qpos[joint.qposadr[0]] = math.radians(start_deg)
        data.qpos[joint.qposadr[0] + 1] = 0.0
        mj.mj_forward(model, data)
    dt = model.opt.timestep
    peak = lift = 0.
    for step in range(round(16 / dt)):
        data.qfrc_applied[joint.dofadr[0]] = torque * min(1., step * dt)
        mj.mj_step(model, data)
        angle = np.degrees(data.qpos[-2])
        latch = abs(np.degrees(data.qpos[-1]))
        if data.warning.number.any() or not np.isfinite([angle, latch]).all():
            raise RuntimeError('Solver warning or invalid state')
        dev = abs(angle - start_deg)
        peak, lift = max(peak, dev), max(lift, latch)
        if peak > 10:
            break
    print(f'{start_deg:2d}° | {torque:+4d} Nm | {data.time:.3f} s | peak {peak:.3f} deg | lift {lift:.3f} deg')
    return peak < 1 and lift < 1 and data.time >= 15.999


if __name__ == '__main__':
    ok = True
    for mode in ['bare USD (MuJoCo defaults)', 'scene options on USD', 'full scene']:
        full = mode == 'full scene'
        model = demo.scene() if full else mj.MjSpec.from_file(str(demo.ASSET)).compile()
        if mode == 'scene options on USD':
            options = mj.MjSpec.from_file(str(demo.HERE / 'scene.xml')).option
            for key in ('timestep', 'integrator', 'cone', 'impratio'):
                setattr(model.opt, key, getattr(options, key))
        print(mode, model.opt.timestep, model.opt.integrator, model.opt.cone, model.opt.impratio)
        for start_deg, torques in [(0, (5, 8, 100)), (90, (-5, -8, -100))]:
            for torque in torques:
                ok &= test(model, full, start_deg, torque)
    if not ok:
        raise SystemExit('Locked detent exceeded travel or lift envelope')
    print('PASS all 18 trials (bare defaults, configured USD & full scene), 1 s ramp + 15 s hold')
