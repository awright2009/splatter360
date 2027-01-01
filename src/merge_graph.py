"""Re-fuse SH3 route blocks after loop_closure.py, retaining one background."""

import argparse
import csv
import shutil
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import numpy as np

FIELDS = (
    ["x", "y", "z", "nx", "ny", "nz"]
    + [
        f"{name}_{i}"
        for name, count in [("f_dc", 3), ("f_rest", 45)]
        for i in range(count)
    ]
    + ["opacity", "scale_0", "scale_1", "scale_2", "rot_0", "rot_1", "rot_2", "rot_3"]
)


def header(n):
    lines = ["ply", "format binary_little_endian 1.0", f"element vertex {n}"]
    lines.extend("property float " + field for field in FIELDS)
    return ("\n".join(lines) + "\nend_header\n").encode()


def read_block(path, bg):
    with path.open("rb") as stream:
        prefix = [stream.readline(128) for _ in range(3)]
        count = int(prefix[2].split()[-1])
        stream.seek(0)
        expected = header(count)
        if stream.read(len(expected)) != expected or count <= bg:
            raise ValueError(
                f"Expected Splatter360 SH3 block with background in {path}"
            )
        if path.stat().st_size != len(expected) + count * 248:
            raise ValueError(f"Incorrect size for {path}")
        data = np.fromfile(stream, "<f4").reshape(count, 62)
        if not np.isfinite(data).all():
            raise ValueError(f"Nonfinite values in {path}")
        return data


def unit(x):
    return x / np.maximum(np.linalg.norm(x, axis=-1, keepdims=True), 1e-10)


def basis(d):
    x, y, z = d.T
    return np.column_stack(
        [
            -y,
            z,
            x * -1,
            1.09254843 * x * y,
            -1.09254843 * y * z,
            0.315391565 * (3 * z * z - 1),
            -1.09254843 * x * z,
            0.546274215 * (x * x - y * y),
            -0.59004359 * y * (3 * x * x - y * y),
            2.89061144 * x * y * z,
            -0.4570458 * (5 * z * z - 1) * y,
            0.37317633 * z * (5 * z * z - 3),
            -0.4570458 * (5 * z * z - 1) * x,
            1.44530572 * z * (x * x - y * y),
            -0.59004359 * x * (x * x - 3 * y * y),
        ]
    )


def rotate(a, R, s):
    a[:, 3:6] = a[:, 3:6] @ R.T
    axis = cv2.Rodrigues(R)[0].ravel()
    angle = np.linalg.norm(axis)
    w = np.cos(angle / 2)
    x, y, z = unit(axis) * np.sin(angle / 2)
    m = np.array(
        [[w, -x, -y, -z], [x, w, -z, y], [y, z, w, -x], [z, -y, x, w]], np.float32
    )
    a[:, 58:62] = unit(a[:, 58:62] @ m.T)
    a[:, 55:58] += np.log(s)
    dirs = unit(np.random.default_rng(12).normal(size=(80, 3)))
    mat = np.linalg.lstsq(basis(dirs), basis(dirs @ R), rcond=None)[0]
    if np.max(np.abs(basis(dirs) @ mat - basis(dirs @ R))) >= 1e-6:
        raise ValueError("Invalid SH rotation")
    a[:, 9:54] = (a[:, 9:54].reshape(-1, 15) @ mat.T.astype("f")).reshape(-1, 45)


def tree(x):
    return cv2.flann_Index(
        np.ascontiguousarray(x, np.float32), {"algorithm": 1, "trees": 2}
    )


def near(t, x, k):
    return t.knnSearch(np.ascontiguousarray(x, np.float32), k, params={"checks": 96})


def transform_views(views, blocks, original, aligned):
    path = views.copy()
    owners = np.full(len(path), -1)
    for i, row in enumerate(blocks):
        mask = (views[:, 0] >= row[1] - 1e-5) & (views[:, 0] <= row[2] + 1e-5)
        if row[0] != i or mask.sum() != row[3] or (owners[mask] >= 0).any():
            raise ValueError("Mismatched graph and view sidecar")
        owners[mask] = i
        prior, new = original[i], aligned[i]
        linear = np.linalg.solve(prior[:3], new[:3])
        path[mask, 1:4] = (views[mask, 1:4] - prior[3]) @ linear + new[3]
        for j in [4, 7]:
            path[mask, j : j + 3] = unit(views[mask, j : j + 3] @ linear)
    if (owners < 0).any() or not np.isfinite(path).all():
        raise ValueError("Incomplete or invalid camera path")
    return path, owners


def auto_graph(scene, ride=None):
    """Estimate the graph from the current route, without caching stale transforms."""
    from loop_closure import optimize, read_graph, report

    blocks, views, owners, original, edges = read_graph(ride or scene.parent.parent, scene)
    try:
        aligned, selected = optimize(views, owners, original, edges)
    except ValueError as exc:
        if str(exc) != "No supported non-neighbor loops":
            raise
        print("No verified revisits. Keeping original transforms.")
        return blocks, original, original
    report(edges, selected, original, aligned)
    return blocks, original, aligned


def merge(scene, graph, output, bg, ride=None):
    targets = [output, Path(str(output) + ".views"), output.with_suffix(".csv")]
    if output.suffix != ".ply" or bg < 3 or any(p.exists() for p in targets):
        raise ValueError("Choose a new .ply name and a valid background count")
    if graph is None:
        blocks, original, aligned = auto_graph(scene, ride)
    else:
        with np.load(graph, allow_pickle=False) as archive:
            blocks, original, aligned = (
                archive[k] for k in ("blocks", "original", "aligned")
            )
    if original.shape != aligned.shape or aligned.shape != (len(blocks), 4, 3):
        raise ValueError("Invalid graph dimensions")
    views = np.loadtxt(str(scene) + ".views")
    path, owners = transform_views(views, blocks, original, aligned)
    kd = tree(path[:, 1:4])
    layers, records = [], []
    with TemporaryDirectory(dir=output.parent) as tmp:
        body = Path(tmp) / "body"
        with body.open("wb") as stream:
            for i, matrix in enumerate(aligned):
                scale = np.cbrt(np.linalg.det(matrix[:3]))
                if not scale > 0:
                    raise ValueError("Invalid scale")
                R = matrix[:3].T / scale
                data = read_block(scene.parent / f"block{i:02d}.ply", bg)
                layer = data[:bg]
                directions = unit(layer[:, :3] - layer[:, :3].mean(0)) @ R.T
                if i == 0:
                    common, sky = directions.copy(), layer.copy()
                nearest, dist = near(tree(directions), common, 3)
                weights = 1 / (dist + 1e-6)
                weights /= weights.sum(1, keepdims=True)
                layers.append((layer[nearest, 6:9] * weights[:, :, None]).sum(1))
                a = data[bg:]
                pos = a[:, :3] @ R.T * scale + matrix[3]
                nn, ds = near(kd, pos, 1)
                distance = np.sqrt(ds[:, 0])
                own = owners[nn[:, 0]] == i
                alpha = a[:, 54] > -5.2933048
                radius = np.exp(a[:, 55:58].max(1)) * scale
                good = (distance > 0.55) & (distance < 140) & (radius < 0.15 * distance)
                keep = own & alpha & good
                a = a[keep]
                a[:, :3] = pos[keep]
                rotate(a, R, scale)
                if not len(a) or not np.isfinite(a).all():
                    raise ValueError(f"Invalid or empty section {i}")
                a.tofile(stream)
                records.append(
                    [
                        *blocks[i, :7],
                        len(a),
                        int((own & ~good).sum()),
                        int((own & good & ~alpha).sum()),
                        scale,
                    ]
                )
                print("fused", i, len(a), flush=True)
        center = path[:, 1:4].mean(0)
        radius = 2.5 * (np.max(np.linalg.norm(path[:, 1:4] - center, axis=1)) + 140)
        sky[:, :3] = center + common * radius
        sky[:, 55:58] = np.log(radius * 0.9 * np.sqrt(4 * np.pi / bg))
        sky[:, 6:9] = np.median(np.stack(layers), axis=0)
        count = sum(row[7] for row in records) + bg
        staged = [Path(tmp) / p.name for p in targets]
        with staged[0].open("wb") as stream, body.open("rb") as source:
            stream.write(header(count))
            sky.tofile(stream)
            shutil.copyfileobj(source, stream, 8 << 20)
        np.savetxt(staged[1], path, fmt="%.12g")
        with staged[2].open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(
                [
                    "block",
                    "start_s",
                    "end_s",
                    "core_frames",
                    "frames_with_overlap",
                    "eval_views",
                    "masked_psnr_before_merge",
                    "kept",
                    "geometry_removed",
                    "opacity_removed",
                    "scale",
                ]
            )
            writer.writerows(records)
        for source, target in zip(staged[::-1], targets[::-1]):
            source.rename(target)
    print(count, "splats in", output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("graph", type=Path, nargs="?", help="optional precomputed NPZ")
    parser.add_argument("--ride", type=Path, help="default: parent of scene directory")
    parser.add_argument("output", type=Path)
    parser.add_argument("--background", type=int, default=8192)
    args = parser.parse_args()
    merge(args.scene, args.graph, args.output, args.background, args.ride)
