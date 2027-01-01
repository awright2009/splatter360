"""Align a time-ordered multi-block Splatter360 PLY using shared COLMAP landmarks."""

import argparse
import itertools
import sqlite3
from collections import defaultdict
from pathlib import Path

import numpy as np


def read_graph(ride, scene):
    blocks = np.loadtxt(scene.with_suffix(".csv"), delimiter=",", skiprows=1, ndmin=2)
    views = np.loadtxt(str(scene) + ".views")
    poses = np.load(ride / "poses.npy", allow_pickle=False)
    if not np.all(np.diff(views[:, 0]) > 0):
        raise ValueError("Nonmonotonic view times")
    matrices = []
    owners = []
    for i, row in enumerate(blocks):
        keep = (views[:, 0] >= row[1] - 1e-5) & (views[:, 0] <= row[2] + 1e-5)
        y = views[keep, 1:4]
        if len(y) != row[3] or int(row[0]) != i:
            raise ValueError("Unexpected block boundaries")
        owners += [i] * len(y)
        candidates = [poses]
        sidecar = scene.parent / f"block{i:02d}.ply.views"
        if sidecar.exists():
            candidates.append(np.loadtxt(sidecar))
        fits = []
        for p in candidates:
            j = np.abs(p[:, 0, None] - views[keep, 0]).argmin(0)
            if np.max(abs(p[j, 0] - views[keep, 0])) > 0.001:
                continue
            x = p[j, 1:4]
            u, _, vt = np.linalg.svd((x - x.mean(0)).T @ (y - y.mean(0)))
            r = u @ np.diag([1.0, 1.0, np.linalg.det(u @ vt)]) @ vt * row[10]
            t = y.mean(0) - x.mean(0) @ r
            fits.append(
                (np.max(np.linalg.norm(x @ r + t - y, axis=1)), np.vstack([r, t]))
            )
        if not fits:
            raise ValueError(f"No matching pose timestamps for block {i}")
        error, matrix = min(fits, key=lambda item: item[0])
        if error > 0.005:
            raise ValueError(f"Block {i} transform mismatch {error}")
        matrices.append(matrix)
    owners = np.asarray(owners)
    if len(owners) != len(views):
        raise ValueError("Missing view ownership")
    with sqlite3.connect(
        (ride / "rig/database.db").resolve().as_uri() + "?mode=ro&immutable=1", uri=True
    ) as db:
        times = {
            i: int(Path(name).stem.split("-")[-1]) / 1e6
            for i, name in db.execute("SELECT image_id,name FROM images")
        }
    by_time = {round(t * 1e6): i for i, t in enumerate(views[:, 0])}
    images = {
        i: by_time[round(t * 1e6)]
        for i, t in times.items()
        if round(t * 1e6) in by_time
    }
    edges = defaultdict(list)
    with (ride / "rig/model/points3D.txt").open("rb") as source:
        for line in source:
            if not line.strip() or line.startswith(b"#"):
                continue
            v = line.split()
            if float(v[7]) > 1.5:
                continue
            obs = [images[int(x)] for x in v[8::2] if int(x) in images]
            groups = {int(owners[j]): j for j in obs}
            if len(groups) < 2 or len(groups) > 8:
                continue
            for a, b in itertools.combinations(sorted(groups), 2):
                edges[a, b].append(
                    (int(v[0]), *map(float, v[1:4]), 1.0, groups[a], groups[b])
                )
    return (
        blocks,
        views,
        owners,
        np.asarray(matrices),
        {k: np.array(v) for k, v in edges.items()},
    )


def skew(v):
    x, y, z = v.T
    zeros = np.zeros_like(x)
    return np.stack([zeros, -z, y, z, zeros, -x, -y, x, zeros], axis=1).reshape(
        -1, 3, 3
    )


def optimize(views, owners, mat, edges):
    """Robust Sim(3) graph on merged blocks with weak original pose priors.

    Row vectors and meters throughout. Hold out every fifth landmark across
    all edges. Limit the influence of very dense regions and distant points.
    """
    n = len(mat)
    centers = np.stack([views[owners == i, 1:4].mean(0) for i in range(n)])
    shifts = np.zeros((n, 3))
    scales = np.ones(n)
    rotations = np.tile(np.eye(3), (n, 1, 1))
    selected = {}
    for (a, b), v in edges.items():
        train = v[v[:, 0] % 5 != 0]
        if len(train) < 30:
            continue
        x = train[:, 1:5]
        local = x @ mat[a] - views[train[:, 5].astype(int), 1:4]
        ok = np.linalg.norm(local, axis=1) < 60
        if ok.sum() < 30:
            continue
        x = x[ok]
        selected[a, b] = x[np.linspace(0, len(x) - 1, min(len(x), 500), dtype=int)]
    if not any(b - a > 1 for a, b in selected):
        raise ValueError("No supported non-neighbor loops")
    prior = np.tile([3.0] * 3 + [90.0] * 3 + [120.0], n)
    # Temporal edges carry the local odometry across block boundaries. If
    # COLMAP jumped to another component, preserve the existing GPS bridge.
    boundaries = []
    for i in range(n - 1):
        a = views[owners == i, 1:4]
        b = views[owners == i + 1, 1:4]
        gap = b[0] - a[-1]
        step = (b[0] - mat[i + 1, 3]) @ np.linalg.inv(mat[i + 1, :3]) - (
            a[-1] - mat[i, 3]
        ) @ np.linalg.inv(mat[i, :3])
        delta = [step @ mat[block, :3] for block in (i, i + 1)]
        target = np.mean(delta, axis=0) if np.linalg.norm(step) <= 0.2 else gap
        boundaries.append((a[-1], b[0], target))

    def linearize(i, x):
        p = (x @ mat[i] - centers[i]) @ rotations[i].T * scales[i]
        J = np.empty((len(x), 3, 7))
        J[:, :, :3] = np.eye(3)
        J[:, :, 3:6] = -skew(p)
        J[:, :, 6] = p
        return p + centers[i] + shifts[i], J

    def endpoint(i, x):
        u = rotations[i] @ (x - centers[i]) * scales[i]
        jac = np.column_stack([np.eye(3), -skew(u[None])[0], u])
        return centers[i] + shifts[i] + u, jac

    for iteration in range(12):
        H = np.diag(prior**2)
        theta = np.column_stack([shifts, skew_vector(rotations), np.log(scales)])
        rhs = -(prior**2) * theta.ravel()
        for (a, b), x in selected.items():
            p, A = linearize(a, x)
            q, B = linearize(b, x)
            residual = p - q
            weight = np.minimum(
                1.0,
                (2 if iteration < 3 else 0.35)
                / np.maximum(np.linalg.norm(residual, axis=1), 1e-9),
            )
            weight = np.sqrt(weight)[:, None]
            J = np.concatenate([A, -B], axis=2).reshape(-1, 14) * np.repeat(
                weight, 3, axis=0
            )
            idx = np.r_[7 * a : 7 * a + 7, 7 * b : 7 * b + 7]
            H[np.ix_(idx, idx)] += J.T @ J
            rhs[idx] -= J.T @ (weight * residual).ravel()
        for a, (p, q, target) in enumerate(boundaries):
            x, A = endpoint(a, p)
            y, B = endpoint(a + 1, q)
            J = np.column_stack([-A, B])
            sl = slice(7 * a, 7 * a + 14)
            H[sl, sl] += 400 * (J.T @ J)
            rhs[sl] -= 400 * J.T @ (y - x - target)
        delta = np.linalg.solve(H, rhs).reshape(n, 7)
        shifts += delta[:, :3]
        K = skew(delta[:, 3:6])
        angle = np.linalg.norm(delta[:, 3:6], axis=1)[:, None, None]
        rotations = (
            np.eye(3)
            + np.sinc(angle / np.pi) * K
            + 0.5 * np.sinc(angle / (2 * np.pi)) ** 2 * (K @ K)
        ) @ rotations
        scales *= np.exp(delta[:, 6])
        if np.max(abs(delta)) < 1e-7:
            break
    print(
        "limits",
        np.max(np.linalg.norm(shifts, axis=1)),
        np.max(abs(np.log(scales))),
        np.min(np.trace(rotations, axis1=1, axis2=2)),
    )
    if (
        not np.isfinite(delta).all()
        or np.max(np.linalg.norm(shifts, axis=1)) > 20
        or np.max(abs(np.log(scales))) > 0.3
        or np.min(np.trace(rotations, axis1=1, axis2=2)) < 2.8
    ):
        raise ValueError("Excessive transform correction")
    output = mat @ rotations.transpose(0, 2, 1) * scales[:, None, None]
    output[:, 3] += (
        centers + shifts - np.einsum("nij,nj->ni", rotations, centers) * scales[:, None]
    )
    return output, selected


def skew_vector(rotations):
    return 0.5 * (rotations - rotations.transpose(0, 2, 1))[:, [2, 0, 1], [1, 2, 0]]


def report(edges, selected, mat, aligned):
    for group in ("neighbors", "revisits"):
        pairs = [
            key for key in selected if (key[1] - key[0] == 1) == (group == "neighbors")
        ]
        for key in [None] + pairs:
            parts = []
            for a, b in pairs if key is None else [key]:
                v = edges[a, b]
                x = v[v[:, 0] % 5 == 0, 1:5]
                parts.append(np.stack([x @ (m[b] - m[a]) for m in (mat, aligned)]))
            if not parts:
                continue
            d = np.concatenate(parts, axis=1)
            if not d.shape[1]:
                continue
            distance = np.linalg.norm(d, axis=2)
            print(
                group,
                key or "overall",
                d.shape[1],
                "median 3D",
                np.median(distance, axis=1).round(3),
                "median |Z|",
                np.median(abs(d[:, :, 2]), axis=1).round(3),
                "p90",
                np.percentile(distance, 90, axis=1).round(3),
            )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ride", type=Path)
    parser.add_argument("scene", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    blocks, views, owners, mat, edges = read_graph(args.ride, args.scene)
    aligned, selected = optimize(views, owners, mat, edges)
    report(edges, selected, mat, aligned)
    with args.output.open("xb") as f:
        np.savez(f, original=mat, aligned=aligned, blocks=blocks)
