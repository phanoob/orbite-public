"""ecart.py <avant.stl> <apres.stl> : faces, identité exacte et écart de forme entre deux STL binaires.

Écart : points tirés sur chaque surface (pondérés par l'aire), distance au sommet / centre de face le
plus proche de l'autre surface, dans les deux sens. Mesure grossière, mais suffisante pour voir un
changement de forme ; une sortie identique au bit près donne 0.
"""
import sys, hashlib
import numpy as np
from scipy.spatial import cKDTree

dt = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])


def load(path):
    return np.fromfile(path, dtype=dt, offset=84)['v'].astype(np.float64)


def samples(v, n, rng):
    a = np.linalg.norm(np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0]), axis=1)
    p = a / a.sum() if a.sum() > 0 else None
    idx = rng.choice(len(v), n, p=p)
    r1, r2 = rng.random(n), rng.random(n)
    s = np.sqrt(r1)
    t = v[idx]
    return (1 - s)[:, None] * t[:, 0] + (s * (1 - r2))[:, None] * t[:, 1] + (s * r2)[:, None] * t[:, 2]


def dense(v, rng):
    # sommets + centres + points tirés : une référence assez dense pour l'arbre
    pts = np.concatenate([v.reshape(-1, 3), v.mean(axis=1), samples(v, 400_000, rng)])
    return cKDTree(pts)


def main():
    a, b = load(sys.argv[1]), load(sys.argv[2])
    same = a.shape == b.shape and np.array_equal(a, b)
    ha = hashlib.sha256(a.tobytes()).hexdigest()[:12]
    hb = hashlib.sha256(b.tobytes()).hexdigest()[:12]
    if same:
        print(f"faces {len(a)} -> {len(b)} | identique | écart moyen 0 max 0")
        return
    rng = np.random.default_rng(1)
    ta, tb = dense(a, rng), dense(b, rng)
    da = tb.query(samples(a, 200_000, rng))[0]
    db = ta.query(samples(b, 200_000, rng))[0]
    diag = np.linalg.norm(a.reshape(-1, 3).max(0) - a.reshape(-1, 3).min(0))
    print(f"faces {len(a)} -> {len(b)} | {ha} / {hb} | écart moyen {max(da.mean(), db.mean()):.4f} "
          f"p99 {max(np.percentile(da, 99), np.percentile(db, 99)):.4f} max {max(da.max(), db.max()):.4f} (diag {diag:.2f})")


main()
