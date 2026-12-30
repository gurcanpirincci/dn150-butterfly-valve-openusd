"""Audit this export's baked, metre-scale geometry by parallel Y rays.
No file mutation. Dense material wins where components overlap.
"""
from pathlib import Path
import sys
import numpy as np
from pxr import Usd, UsdGeom


def estimate(step):
    s = Usd.Stage.Open(str(Path(__file__).resolve().parents[1] / 'exports/valve.usda'))
    hits = []
    for p in s.GetPrimAtPath('/Valve/handle_link').GetChildren():
        if not p.IsA(UsdGeom.Mesh):
            continue
        mesh = UsdGeom.Mesh(p)
        points = np.asarray(mesh.GetPointsAttr().Get(), float) * 1000
        faces = np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
        group = 0 if p.GetName().startswith('disc_') else 2 if p.GetName().startswith('grip_') else 1
        for tri in points[faces]:
            a, b, c = tri
            u, v = b - a, c - a
            det = u[0] * v[2] - u[2] * v[0]
            if abs(det) < 1e-10:
                continue
            lo, hi = tri.min(0), tri.max(0)
            xs, zs = [np.arange(np.floor(lo[k] / step), np.ceil(hi[k] / step)) + offset
                      for k, offset in [(0, .437), (2, .571)]]
            x, z = np.meshgrid(xs, zs)
            dx, dz = x * step - a[0], z * step - a[2]
            f, g = (dx * v[2] - dz * v[0]) / det, (dz * u[0] - dx * u[2]) / det
            ok = (f >= 0) & (g >= 0) & (f + g <= 1)
            if ok.any():
                y = a[1] + f[ok] * u[1] + g[ok] * v[1]
                hits.append(np.column_stack((x[ok], z[ok], y, np.tile(np.eye(3)[group] * np.sign(det), (len(y), 1)))))
    h = np.vstack(hits)
    h = h[np.lexsort((h[:, 2], h[:, 1], h[:, 0]))]
    x, z, y = h[:, :3].T
    end = (np.diff(x, append=np.inf) != 0) | (np.diff(z, append=np.inf) != 0)
    lengths = np.diff(np.r_[-1, np.flatnonzero(end)])
    count = np.cumsum(h[:, 3:], axis=0)
    count -= np.repeat(np.vstack([np.zeros(3), count[end][:-1]]), lengths, axis=0)
    bad = np.any(count[end] != 0, axis=1)
    print('Unbalanced columns omitted:', bad.sum(), 'of', len(lengths))
    if bad.mean() > .005:
        raise ValueError('Review open geometry')
    inside = (count > 0)
    valid = inside.any(axis=1) & ~end & ~np.repeat(bad, lengths)
    # Integrate each solid interval analytically in Y, midpoint quadrature in X,Z.
    high = np.roll(y, -1)[valid]
    low = y[valid]
    volume = (high - low) * step ** 2
    group = inside[valid].argmax(axis=1)
    print('Disc, other metal, polymer (cm³)', np.bincount(group, weights=volume) / 1000)
    mass = volume * np.array([7900, 7850, 1100])[group] * 1e-9
    pos = np.column_stack((x[valid] * step, (high + low) / 2, z[valid] * step)) * .001
    com = np.average(pos, axis=0, weights=mass)
    r = pos - com
    cov = (r.T * mass) @ r
    cov[1, 1] += mass @ ((high - low) ** 2) * 1e-6 / 12
    inertia = np.eye(3) * cov.trace() - cov
    print('kg', mass.sum(), 'COM m', com, 'I kg m²', inertia, sep='\n')
    vals, axes = np.linalg.eigh(inertia)
    if np.linalg.det(axes) < 0:
        axes[:, 0] *= -1
    import mujoco as mj
    q = np.empty(4)
    mj.mju_mat2Quat(q, axes.flatten())
    print('principal', vals, 'quaternion wxyz', q)


if __name__ == '__main__':
    estimate(float(sys.argv[1]) if len(sys.argv) > 1 else .25)
