"""Franka DN 150 contact demo. The arm and fingers are the only actuated DOFs."""
import argparse
import copy
import math
import os
from pathlib import Path
import sys
import time
import struct
import zlib

import mujoco as mj
import numpy as np

HERE = Path(__file__).resolve().parent
ASSET = HERE.parent / 'exports/valve.usda'
GRIP = 'v/Valve/handle_link/grip_contact'
HINGE = 'v/Valve/valve_joint'
LATCH = 'v/Valve/latch_joint'
PADDLE = 'v/Valve/latch_link/paddle'
LUG = 'v/Valve/latch_link/lug'
DURATION = 9.
TURN_START, TURN_END = 2.9, 6.5


def scene(isolate=False):
    spec = mj.MjSpec.from_file(str(HERE / 'scene.xml'))
    valve = mj.MjSpec.from_file(str(ASSET))
    # Avoid a compiler conflict between USD float gravity and MJCF double gravity.
    valve.option.gravity[:] = spec.option.gravity
    if isolate:
        # Separate collision layers for the full no-contact replay. Keep the
        # detent pair active and keep the bench collidable with both groups.
        for geom in valve.geoms:
            if geom.contype:
                geom.contype = geom.conaffinity = 2
        for geom in spec.worldbody.geoms:
            geom.conaffinity |= 2
    spec.attach(valve, prefix='v', frame=spec.frame('valve_mount'))
    spec.body('p_hand').add_site(name='tcp', pos=[0, 0, .103], size=[.002, 0, 0], group=3)
    model = spec.compile()
    # Keep Menagerie's 0..255 split tendon control and force limits. Tune its
    # spring and damper for a rubber sleeve, with preload for continuous bilateral contact.
    finger = model.actuator('p_actuator8')
    finger.gainprm[0] = 1200 * .04 / 255
    finger.biasprm[1:3] = [-1200, -25]
    for name in [GRIP, PADDLE]:
        g = model.geom(name)
        g.priority[0] = 1
        g.solref[:] = [.006, 1.]
        g.solimp[:3] = [.90, .95, .001]
        g.friction[0] = 1.25
    # Legacy viewer expects display RGB, while UsdPreviewSurface stores linear RGB.
    for i in range(model.nmat):
        mat = model.material(i)
        if mat.name.startswith('v/Valve/'):
            rgb = mat.rgba[:3]
            rgb[:] = np.where(rgb <= .0031308, 12.92*rgb, 1.055*rgb**(1/2.4)-.055)
    if model.nu != 8 or model.nq != 11 or model.joint(HINGE).qposadr[0] != 9:
        raise ValueError('Unexpected Panda/valve DOF ordering')
    return model


def ease(t, start, end):
    x = min(1., max(0., (t-start)/(end-start)))
    return x*x*x*(10+x*(-15+6*x))


class Planner:
    """Solve pose targets on scratch data. Only servo commands reach the live arm."""
    def __init__(self, model):
        self.m = model
        self.ik = mj.MjData(model)
        mj.mj_resetDataKeyframe(model, self.ik, 0)
        mj.mj_forward(model, self.ik)
        self.site = model.site('tcp').id
        self.jac = np.empty((6, model.nv))
        self.origin = self.ik.joint(HINGE).xanchor.copy()
        center = self.ik.geom(GRIP).xpos
        r = center - self.origin
        self.finger_ids = {model.body('p_left_finger').id, model.body('p_right_finger').id}
        self.azimuth = math.atan2(r[1], r[0])
        self.radius = .143
        self.ik.qpos[:7] = [-1.4774, -1.1025, 1.9803, -1.4322, -.3542, 1.011, 1.1341]

    def pose(self, t):
        yaw = self.azimuth + math.pi/2 * ease(t, TURN_START, TURN_END)
        c, s = math.cos(yaw), math.sin(yaw)
        offset = .075 * (1-ease(t, .2, 1.35)+ease(t, 7.65, 8.8))
        squeeze = ease(t, 1.6, 2.6) - ease(t, 6.95, 7.55)
        z = .346 + .0079*squeeze
        target = np.array([self.origin[0]+self.radius*c+offset*s,
                           self.origin[1]+self.radius*s-offset*c, z])
        # Tool Y is vertical. Tool Z is tangent to the handle arc.
        rotation = np.array([[-c, 0, -s], [-s, 0, c], [0, 1., 0]])
        # Half-gap servo setpoint includes preload. Actual squeezed gap ~49 mm.
        width = .04 - .033*squeeze
        return target, rotation, 255 * width/.04

    def solve(self, t):
        d, m = self.ik, self.m
        pos, rot, finger = self.pose(t)
        for _ in range(70):
            mj.mj_fwdPosition(m, d)
            err = rot @ d.site_xmat[self.site].reshape(3, 3).T
            delta = np.array([err[2,1]-err[1,2], err[0,2]-err[2,0], err[1,0]-err[0,1]])*.5
            residual = np.r_[pos - d.site_xpos[self.site], delta]
            if np.linalg.norm(residual) < 1e-9 and np.trace(err) > 2.99:
                return d.qpos[:7].copy(), finger
            mj.mj_jacSite(m, d, self.jac[:3], self.jac[3:], self.site)
            j = self.jac[:, :7]
            dq = j.T @ np.linalg.solve(j @ j.T + .015**2*np.eye(6), residual)
            d.qpos[:7] += np.clip(dq, -.12, .12)
            d.qpos[:7] = np.clip(d.qpos[:7], *m.jnt_range[:7].T)
        raise RuntimeError(f'IK failed at {t:.2f}s: {residual}, {d.qpos[:7]}')


def camera(cam):
    cam.lookat[:] = [.30, .13, .34]
    cam.distance, cam.azimuth, cam.elevation = 1.35, 113, -23


def png(path, rgb):
    """Write a lossless RGB inspection still using only the standard library."""
    def chunk(name, payload):
        return (struct.pack('>I', len(payload)) + name + payload
                + struct.pack('>I', zlib.crc32(name + payload)))
    h, w, _ = rgb.shape
    header = struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0)
    pixels = b''.join(b'\0' + row.tobytes() for row in rgb)
    path.write_bytes(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', header)
                     + chunk(b'IDAT', zlib.compress(pixels)) + chunk(b'IEND', b''))


def previews(model, samples):
    folder = HERE / 'preview'
    folder.mkdir(exist_ok=True)
    cam = mj.MjvCamera()
    with mj.Renderer(model, height=1080, width=1080) as renderer:
        def view(state):
            renderer.update_scene(state, camera=cam)
            return renderer.render().copy()

        for name, state in samples.items():
            mj.mj_forward(model, state)
            camera(cam)
            overview = view(state)
            anchor = state.joint(HINGE).xanchor
            radial = state.geom(GRIP).xpos - anchor
            yaw = math.degrees(math.atan2(radial[1], radial[0]))
            cam.lookat[:] = anchor + radial * .62
            cam.lookat[2] = .347
            cam.distance, cam.azimuth, cam.elevation = .34, yaw-109, -4
            grip = view(state)[204:876]
            cam.lookat[:] = state.geom(LUG).xpos
            cam.lookat[2] = .333
            cam.distance, cam.azimuth, cam.elevation = .062, yaw-128, 1
            detail = view(state)[342:738]
            sheet = np.full((1080, 2172, 3), 245, np.uint8)
            sheet[:, :1080] = overview
            sheet[:672, 1092:] = grip
            sheet[684:, 1092:] = detail
            path = folder / f'valve_{name}.png'
            png(path, sheet)
            angle, lift = angles(state)
            print(f'{path.name} | {angle:.3f}° / lift {lift:.3f}° at {state.time:.3f} s')


def initialize(model, plan, data=None):
    if data is None:
        data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, 0)
    data.qpos[:7], data.ctrl[7] = plan.solve(0)
    data.ctrl[:7] = data.qpos[:7]
    mj.mj_forward(model, data)
    return data


def angles(data):
    return (math.degrees(data.joint(HINGE).qpos[0]), -math.degrees(data.joint(LATCH).qpos[0]))


def detent_test(model, data, reverse=False):
    """Torque only a separate test state. Require a loaded wall contact at the expected notch."""
    probe = copy.copy(data)
    sign = -1 if reverse else 1
    index = model.joint(HINGE).dofadr[0]
    probe.qfrc_applied[index] = sign * .15
    name = 'v/Valve/base_link/tooth_' + ('85' if reverse else '05')
    teeth = {model.geom(name + suffix).id for suffix in ('', '_b')}
    lug = model.geom(LUG).id
    force = np.zeros(6)
    max_travel = max_lift = reaction = 0.
    for _ in range(round(.5/model.opt.timestep)):
        mj.mj_step(model, probe)
        angle, lift = angles(probe)
        max_travel = max(max_travel, abs(angle - (90 if reverse else 0)))
        max_lift = max(max_lift, abs(lift))
        for k, con in enumerate(probe.contact):
            if lug in con.geom and teeth & set(con.geom):
                mj.mj_contactForce(model, probe, k, force)
                reaction = max(reaction, force[0])
    passed = max_travel < .5 and max_lift < .1 and reaction > 0 and not probe.warning.number.any()
    label = '90° reverse lock' if reverse else 'A | 0° locked'
    print(f'{"PASS" if passed else "FAIL"} {label} | {sign*.15:+.2f} Nm, '
          f'max deviation {max_travel:.3f}°, lug/tooth peak {reaction:.2f} N')
    return passed


def run(model, plan, data, *, capture=False, viewer=None, keys=None, control=None, record=None):
    # Only these two contact pairs can contribute to a successful manipulation.
    expected = {(model.geom(GRIP).id, model.body('p_left_finger').id): 0,
                (model.geom(PADDLE).id, model.body('p_right_finger').id): 1}
    force = np.empty(6)
    peak = other = missing = 0
    min_lift = min_clearance = math.inf
    max_turn = max_lift = 0.
    samples = {}
    milestones = iter([('00_locked', 1.52), ('01_unlocked', 2.8),
                       ('02_mid45', None), ('03_open90', 6.83), ('04_relocked', 8.96)])
    name, when = next(milestones)
    dt = model.opt.timestep
    q = data.qpos[:7].copy()
    kp = model.actuator_gainprm[:7, 0]
    kd = -model.actuator_biasprm[:7, 2]
    lug = data.geom(LUG)
    half_size = model.geom(LUG).size
    tooth = model.geom('v/Valve/base_link/tooth_05')
    plate_top = data.geom_xpos[tooth.id, 2] + tooth.size[2]
    start = time.monotonic()
    duration = TURN_START if control == 'finger-only squeeze' else DURATION
    for i in range(round(duration/dt)):
        if viewer and i % 16 == 0:
            if not viewer.is_running() or keys['replay']:
                return None
            while keys['paused'] and viewer.is_running() and not keys['replay']:
                viewer.sync()
                time.sleep(.02)
                start = time.monotonic() - data.time
            viewer.sync()
            time.sleep(max(0., start + data.time - time.monotonic()))
        previous = q
        q, finger_command = plan.solve(data.time)
        # Feed forward joint velocity to avoid unloading a finger in the sweep.
        data.ctrl[:7] = q + (kd*(q-previous)/dt + data.qfrc_bias[:7])/kp
        data.ctrl[7] = finger_command
        mj.mj_step(model, data)
        if record is not None:
            record(i + 1, data.time, data.qpos.copy())
        loads = [0., 0.]
        for k, con in enumerate(data.contact):
            if con.efc_address < 0:
                continue
            a, b = con.geom
            if model.geom_bodyid[a] in plan.finger_ids:
                a, b = b, a
            pad = expected.get((a, model.geom_bodyid[b]))
            if pad is None:
                other += 1
            else:
                mj.mj_contactForce(model, data, k, force)
                loads[pad] += force[0]
        angle, lift = angles(data)
        peak = max(peak, sum(loads))
        max_turn = max(max_turn, abs(angle))
        max_lift = max(max_lift, abs(lift))
        if TURN_START <= data.time <= TURN_END + .3:
            missing += int(min(loads) < .1)
            min_lift = min(min_lift, lift)
            bottom = lug.xpos[2] - np.abs(lug.xmat.reshape(3,3)[2]) @ half_size
            min_clearance = min(min_clearance, bottom - plate_top)
        if name and (angle >= 45 if when is None else data.time >= when):
            samples[name] = copy.copy(data)
            name, when = next(milestones, (None, None))
    warnings = int(data.warning.number.sum())
    if control:
        passed = max_turn < .01 and max_lift < .01 and peak == other == warnings == 0
        print(f'{"PASS" if passed else "FAIL"} B | {control}, '
              f'peak valve {max_turn:.4f}°, peak latch deviation {max_lift:.4f}°, '
              f'final {angle:.1f}° / {abs(lift):.1f}°, peak force {peak:.2f} N')
        return passed
    before, unlocked = angles(samples['01_unlocked'])
    released = (min(data.qpos[7:9]) > .037 and sum(loads) == 0 and
                np.linalg.norm(data.site('tcp').xpos - plan.pose(DURATION)[0]) < .002)
    relocked = abs(angle - 90) < .5 and abs(lift) <= 1.0 and detent_test(model, data, reverse=True)
    passed = (len(samples) == 5 and abs(angles(samples['00_locked'])[1]) < .1
              and abs(before) < .5 and unlocked >= 7.5 and min_lift >= 7.5
              and min_clearance > 0 and missing == 0 and released and relocked
              and angles(samples['03_open90'])[0] >= 85 and other == warnings == 0)
    print(f'{"PASS" if passed else "FAIL"} | pre-turn {before:.3f}° / lift {unlocked:.3f}° | '
          f'min lift {min_lift:.3f}°, min lug clearance {1000*min_clearance:.3f} mm\n'
          f'Peak summed normal force {peak:.2f} N | sweep steps missing either contact {missing} | '
          f'unexpected contacts {other} | solver warnings {warnings}\n'
          f'Released and retracted {released} | final valve {angle:.3f}°, '
          f'latch deviation {abs(lift):.3f}°, locked {relocked}', flush=True)
    if capture and passed:
        previews(model, samples)
    return passed


def controls(model):
    plan = Planner(model)
    data = initialize(model, plan)
    blocked = detent_test(model, data)
    # First isolate the fingers through the squeeze. During a full ghost
    # sweep the palm would hit the stationary handle, so isolate the whole
    # robot for that second replay, preserving internal valve collisions.
    for i, body in enumerate(model.geom_bodyid):
        if body in plan.finger_ids:
            model.geom_contype[i] = model.geom_conaffinity[i] = 0
    still = run(model, plan, data, control='finger-only squeeze')
    ghost = scene(isolate=True)
    replay = Planner(ghost)
    isolated = run(ghost, replay, initialize(ghost, replay), control='full robot isolated')
    return blocked and still and isolated


def interactive(model, once=False):
    import mujoco.viewer as viewer
    keys = {'paused': False, 'replay': False}

    def key(code):
        if code == 32:
            keys['paused'] = not keys['paused']
        elif code == ord('R'):
            keys['replay'] = True

    plan = Planner(model)
    data = initialize(model, plan)
    with viewer.launch_passive(model, data, key_callback=key, show_left_ui=False,
                               show_right_ui=False) as ui:
        camera(ui.cam)
        print('Space pauses/resumes | R restarts | close window to exit', flush=True)
        while ui.is_running():
            result = run(model, plan, data, viewer=ui, keys=keys)
            if once and result is not None:
                ui.sync()
                return result
            while ui.is_running() and not keys['replay']:
                ui.sync()
                time.sleep(.02)
            if not ui.is_running():
                return result
            keys.update(paused=False, replay=False)
            plan = Planner(model)
            initialize(model, plan, data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--viewer', action='store_true', help='live simulation, Space pauses and R replays')
    mode.add_argument('--preview-frames', action='store_true', help='save five measured PNGs in sim/preview')
    mode.add_argument('--controls', action='store_true', help='locked torque and no-contact tests')
    parser.add_argument('--once', action='store_true', help='close viewer at the end of one run')
    args = parser.parse_args()
    if args.once and not args.viewer:
        parser.error('--once requires --viewer')
    if args.viewer and sys.platform == 'darwin' and not os.environ.get('MJPYTHON_BIN'):
        launcher = Path(sys.executable).with_name('mjpython')
        os.execv(launcher, [str(launcher), str(Path(__file__).resolve()), *sys.argv[1:]])
    model = scene()
    if args.controls:
        return controls(model)
    if args.viewer:
        return interactive(model, args.once)
    plan = Planner(model)
    return run(model, plan, initialize(model, plan), capture=args.preview_frames)


if __name__ == '__main__':
    sys.exit(1 if main() is False else 0)
