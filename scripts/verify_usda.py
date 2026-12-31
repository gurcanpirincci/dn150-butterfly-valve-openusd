"""Validate the standalone native USD import, without a scene or MJCF fallback."""
from pathlib import Path
import sys
import math

import mujoco as mj
import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics

FILE = Path(__file__).resolve().parents[1] / 'exports/valve.usda'


def check(ok, message):
    if not ok:
        raise ValueError(message)


def verify(path):
    stage = Usd.Stage.Open(str(path))
    check(stage and str(stage.GetDefaultPrim().GetPath()) == '/Valve', 'Missing default prim')
    check(UsdGeom.GetStageUpAxis(stage) == 'Z' and UsdGeom.GetStageMetersPerUnit(stage) == 1.,
          'Expected a Z-up stage in metres')
    base, handle = [stage.GetPrimAtPath('/Valve/' + name) for name in ('base_link', 'handle_link')]
    latch = stage.GetPrimAtPath('/Valve/latch_link')
    for link, expected in [(base, 36), (handle, 24), (latch, 2)]:
        check(link and link.HasAPI(UsdPhysics.RigidBodyAPI), 'Missing rigid link')
        visuals = [p.GetName() for p in link.GetChildren() if p.IsA(UsdGeom.Mesh)]
        check(len(visuals) == expected, f'Wrong mesh count on {link.GetPath()}')
        check(all(n.startswith('release_latch_') == (link == latch) for n in visuals),
              'Release latch geometry assigned to the wrong link')
        check(any(p.HasAPI(UsdPhysics.CollisionAPI) for p in link.GetChildren()), 'Missing collider')
    mount = UsdPhysics.FixedJoint.Get(stage, '/Valve/mount')
    check(mount and not mount.GetBody0Rel().GetTargets() and
          mount.GetBody1Rel().GetTargets() == [base.GetPath()], 'Base is not fixed to world')
    joint = UsdPhysics.RevoluteJoint.Get(stage, '/Valve/valve_joint')
    check(joint and joint.GetBody0Rel().GetTargets() == [base.GetPath()] and
          joint.GetBody1Rel().GetTargets() == [handle.GetPath()], 'Incorrect hinge links')
    check(joint.GetAxisAttr().Get() == 'Z' and joint.GetLowerLimitAttr().Get() == 0 and
          joint.GetUpperLimitAttr().Get() == 90, 'Incorrect USD hinge axis or limits')
    check(not joint.GetPrim().HasAPI(UsdPhysics.DriveAPI, 'angular'), 'Unexpected drive')
    trigger = UsdPhysics.RevoluteJoint.Get(stage, '/Valve/latch_joint')
    check(trigger and trigger.GetBody0Rel().GetTargets() == [handle.GetPath()] and
          trigger.GetBody1Rel().GetTargets() == [latch.GetPath()], 'Incorrect latch links')
    check(trigger.GetAxisAttr().Get() == 'Y' and
          not trigger.GetPrim().HasAPI(UsdPhysics.DriveAPI, 'angular'), 'Wrong latch axis or drive')
    np.testing.assert_allclose([trigger.GetLowerLimitAttr().Get(), trigger.GetUpperLimitAttr().Get()],
                               [math.degrees(-.151), 0], atol=1e-5)
    for frame in (trigger.GetLocalPos0Attr(), trigger.GetLocalPos1Attr()):
        np.testing.assert_allclose(frame.Get(), [.025, 0, .347], atol=1e-6)
    sleeve = handle.GetChild('grip_0')
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default']).ComputeWorldBound(sleeve).ComputeAlignedRange()
    np.testing.assert_allclose(bounds.GetMidpoint(), [.166, 0, .365], atol=1e-5)
    np.testing.assert_allclose(bounds.GetSize(), [.134, .0292, .03037], atol=.0001)
    print('PASS OpenUSD', Usd.GetVersion(), '| Z up, metres, world mount, Z stem, Y latch, separate paddle and lug')

    model = mj.MjSpec.from_file(str(path)).compile()
    check(model.nq == model.nv == model.njnt == 2 and model.nu == model.neq == 0,
          'Expected two passive degrees of freedom')
    for i, name in enumerate(('valve_joint', 'latch_joint')):
        check(model.joint(i).name == '/Valve/' + name and model.jnt_limited[i] and
              model.jnt_type[i] == mj.mjtJoint.mjJNT_HINGE, 'Missing limited hinge')
    np.testing.assert_allclose(model.jnt_range, [[0, math.pi/2], [-.151, 0]], atol=1e-7)
    np.testing.assert_allclose(model.jnt_axis, [[0, 0, 1], [0, 1, 0]])
    np.testing.assert_allclose(model.jnt_pos[1], [.025, 0, .347], atol=1e-6)
    np.testing.assert_allclose(model.dof_damping, [.075, .012], rtol=1e-5)
    np.testing.assert_allclose(model.jnt_stiffness, [0, .65])
    np.testing.assert_allclose(model.qpos_spring, [0, 0])
    np.testing.assert_allclose(model.body('/Valve/latch_link').mass, [.045])
    # Inertia sanity across all three rigid bodies (positive-definite, triangle inequality, unit quat, COM in bbox)
    for name in ('base_link', 'handle_link', 'latch_link'):
        body = model.body('/Valve/' + name)
        moments = np.sort(body.inertia)
        check(moments[0] > 0 and moments[0] + moments[1] >= moments[2] - 1e-12,
              f'Invalid principal inertia on {name}')
        np.testing.assert_allclose(np.linalg.norm(body.iquat), 1.0, atol=1e-6)
        prim = stage.GetPrimAtPath('/Valve/' + name)
        pts = np.vstack([np.asarray(UsdGeom.Mesh(c).GetPointsAttr().Get(), float)
                         for c in prim.GetChildren() if c.IsA(UsdGeom.Mesh)])
        check(np.all((body.ipos >= pts.min(0) - 1e-6) & (body.ipos <= pts.max(0) + 1e-6)),
              f'Center of mass outside visual bounding box on {name}')
    for deg in range(5, 90, 10):
        a = math.radians(deg)
        radial, tangent = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
        # Two thin boxes per tooth. Each outer face is square to the lug resting against it.
        for side, suffix in ((-1, ''), (1, '_b')):
            tooth = model.geom(f'/Valve/base_link/tooth_{deg:02}{suffix}')
            check(tooth.contype[0] != 0, 'Missing detent collision')
            yaw = math.radians(deg + side*4.5)
            normal = side * np.array([-math.sin(yaw), math.cos(yaw)])
            face = .05*radial + side*.00195*tangent
            np.testing.assert_allclose(tooth.pos, [*(face - .0008*normal), .328], atol=1e-7)
            np.testing.assert_allclose(tooth.size, [.004, .0008, .003])
            np.testing.assert_allclose(tooth.quat, [math.cos(yaw/2), 0, 0, math.sin(yaw/2)], atol=1e-7)
    lug = model.geom('/Valve/latch_link/lug')
    paddle = model.geom('/Valve/latch_link/paddle')
    for geom in (lug, paddle):
        check(geom.bodyid[0] == model.jnt_bodyid[1] and geom.contype[0] != 0,
              'Missing latch collider')
    np.testing.assert_allclose(lug.pos, [.051, 0, .335])
    np.testing.assert_allclose(lug.size, [.003, .00205, .007])
    moving = model.body('/Valve/handle_link')
    np.testing.assert_allclose(moving.mass, [2.925303])
    np.testing.assert_allclose(moving.ipos, [.020352129, -.0000238285, .212610364], atol=1e-8)
    rotation = np.empty(9)
    mj.mju_quat2Mat(rotation, moving.iquat)
    R = rotation.reshape(3, 3)
    np.testing.assert_allclose(R @ np.diag(moving.inertia) @ R.T,
        [[.0333791, -.000001393, -.00903283], [-.000001393, .04255863, -.000004951],
         [-.00903283, -.000004951, .00940497]], atol=3e-8)
    grip = model.geom('/Valve/handle_link/grip_contact')
    check(grip.type[0] == mj.mjtGeom.mjGEOM_CAPSULE and grip.contype[0] != 0 and
          grip.bodyid[0] == model.jnt_bodyid[0], 'Missing moving grip collider')
    np.testing.assert_allclose(grip.size[:2], [.0136, .0534])
    count = sum(p.IsA(UsdGeom.Mesh) for p in stage.Traverse())
    check(model.nmesh == count == 62, 'Mesh loss during native import')
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    np.testing.assert_allclose(data.geom_xpos[grip.id], [.166, 0, .365])
    np.testing.assert_allclose(data.geom_xmat[grip.id].reshape(3, 3)[:, 2], [1, 0, 0], atol=1e-6)
    mj.mj_step(model, data, nstep=500)
    check(np.max(np.abs(data.qpos)) < 1e-4 and data.ncon == 0, 'Unstable idle valve')
    # Standalone load test. Disable gravity so only the spring can return the latch.
    model.opt.gravity[:] = 0
    data.qfrc_applied[1] = -.13
    mj.mj_step(model, data, nstep=250)
    check(-data.qpos[1] > math.radians(7.5) and data.geom_xpos[paddle.id, 2] > .33,
          'Latch does not lift under load')
    data.qfrc_applied[1] = 0
    mj.mj_step(model, data, nstep=500)
    check(not data.warning.number.any() and np.max(np.abs(data.qpos)) < 1e-4,
          'Spring return failed or solver warning')
    print(f'PASS MuJoCo {mj.__version__} native import | {count} meshes, two passive hinges, '
          '9 teeth (2 boxes each), inertia sanity, spring return in zero gravity, no warnings')


if __name__ == '__main__':
    verify(Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else FILE)
