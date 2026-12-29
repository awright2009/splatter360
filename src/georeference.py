"""Offline GPS9 / camera-center alignment. Reads only local files, never edits a PLY."""
import argparse
from datetime import datetime, timezone, timedelta
import csv
import json
import re
from pathlib import Path

import numpy as np


def centers(path):
    if path.suffix == ".views":
        poses = np.loadtxt(path, ndmin=2)[:, :4]
    else:
        grouped = {}
        with path.open(encoding="utf-8-sig") as stream:
            for row in csv.DictReader(stream):
                match = re.search(r"frame-(\d+)\.png$", row["image"])
                if not match:
                    raise ValueError("Expected frame timestamps in microseconds")
                t = int(match[1]) / 1e6
                grouped.setdefault(t, []).append([float(row[k]) for k in "xyz"])
        poses = np.array([[t, *np.mean(v, axis=0)] for t, v in sorted(grouped.items())])
    if len(poses) < 6 or not np.isfinite(poses).all() or np.any(np.diff(poses[:, 0]) <= 0):
        raise ValueError("Need at least six distinct, ordered camera timestamps")
    return poses


def read_tracks(folders):
    offset, data, tracks = 0., [], []
    for folder in folders:
        meta = json.loads((folder / "report.json").read_text())["gps"]
        start = len(data)
        with (folder / "gps.csv").open() as stream:
            for row in csv.DictReader(stream):
                if not row["video_s"] or int(row["fix"]) != 3:
                    continue
                lat, lon, alt, dop = (float(row[k]) for k in
                                     ("latitude_deg", "longitude_deg", "altitude_m", "dop"))
                if not (-90 <= lat <= 90 and -180 <= lon <= 180 and 0 < dop <= 10):
                    continue
                utc = int(row["days_since_2000"]) * 86400 + float(row["seconds_of_day"])
                data.append([offset + float(row["video_s"]), lat, lon, alt, dop, utc,
                             row["altitude_reference"]])
        if start and len(data) > start:
            delta = data[start][5] - data[start-1][5]
            if abs(delta - (data[start][0] - data[start-1][0])) > 1:
                raise ValueError("Chapter timestamps are discontinuous or out of order")
        tracks.append(dict(chapter=folder.name, offset_s=offset, samples=meta["samples"]))
        offset += meta["video_duration_s"]
    if len(data) < 2:
        raise ValueError("No usable 3D GPS track")
    refs = {row[-1] for row in data}
    points = np.array([row[:-1] for row in data])
    if len(refs) != 1 or np.any(np.diff(points[:, 0]) <= 0) or not np.isfinite(points).all():
        raise ValueError("Incompatible GPS tracks")
    return points, tracks, refs.pop()


def factors(lat):
    # WGS84 radii at the local anchor, using recorded height as a separate axis.
    phi = np.radians(lat)
    q = 1 - 0.00669437999014 * np.sin(phi)**2
    return np.pi / 180 * np.array([6378137 * np.cos(phi) / np.sqrt(q),
                                   6335439.32729282 / q**1.5])


def similarity(x, y, dop):
    weights = 1 / np.maximum(1., dop)**2
    robust = np.ones(len(x))
    for _ in range(6):
        w = weights * robust
        w /= w.sum()
        a, b = w @ x, w @ y
        u, v = x - a, y - b
        var = w @ np.sum(u*u, axis=1)
        if var < 1e-12:
            raise ValueError("Stationary reconstruction")
        left, singular, right = np.linalg.svd((v.T * w) @ u)
        if singular[0] <= 1e-10:
            raise ValueError("Stationary GPS")
        signs = np.array([1., 1., np.sign(np.linalg.det(left @ right))])
        rotation = (left * signs) @ right
        scale = (singular @ signs) / var
        translation = b - scale * (rotation @ a)
        errors = np.linalg.norm(x @ rotation.T * scale + translation - y, axis=1)
        robust = np.minimum(1., max(1., 1.5*np.median(errors)) / np.maximum(errors, 1e-9))
    return rotation, scale, translation, errors, singular[1]/singular[0]


def utc(seconds):
    epoch = datetime(2000, 1, 1, tzinfo=timezone.utc)
    return (epoch + timedelta(seconds=float(seconds))).isoformat(
        timespec="milliseconds").replace("+00:00", "Z")


def align(poses, gps, reference):
    times = gps[:, 0]
    j = np.clip(np.searchsorted(times, poses[:, 0]), 1, len(times)-1)
    t = poses[:, 0]
    valid = (t >= times[0]) & (t <= times[-1]) & (times[j]-times[j-1] <= .5)
    if valid.sum() < 6:
        raise ValueError("Insufficient time overlap with reliable GPS")
    t, x = t[valid], poses[valid, 1:4]
    lon = np.degrees(np.unwrap(np.radians(gps[:, 2])))
    lat, lon, alt, dop = [np.interp(t, times, a) for a in
                          (gps[:, 1], lon, gps[:, 3], gps[:, 4])]
    anchor = np.array([lon[0], lat[0], alt[0]])
    units = np.r_[factors(lat[0]), 1.]
    y = (np.column_stack((lon, lat, alt)) - anchor) * units
    span = np.max(np.linalg.norm(y, axis=1))
    if span < 10 or span > 5000 or units[0] < 100:
        raise ValueError("Need a moving, non-polar local segment of 10 to 5000 m")
    r, scale, offset, error, spread = similarity(x, y, dop)
    origin = anchor + offset/units
    warnings = []
    if spread < .01:
        warnings.append("Near-linear path. Rotation about travel direction is weakly constrained.")
    if np.percentile(error, 90) > 5:
        warnings.append("Large track residuals. Do not merge without control points.")
    if np.linalg.norm(offset) > 5000:
        warnings.append("Local zero lies far outside the GPS reference area.")
    if np.linalg.norm(offset) > span:
        warnings.append("The PLY origin is extrapolated. Prefer the matched_camera reference.")
    # Pair an interpolated GPS position along the route with the corresponding camera.
    # Independent of the fitted rotation, this is useful even on straight paths.
    k = len(t) // 2
    utc_times = np.interp(t, times, gps[:, 5])
    if np.any(np.diff(utc_times) <= 0):
        raise ValueError("Non-monotonic GPS time")
    camera = dict(local_xyz=x[k].tolist(), latitude_deg=lat[k],
                  longitude_deg=(lon[k]+180)%360-180, altitude_m=alt[k],
                  video_s=t[k], utc=utc(utc_times[k]), dop=dop[k])
    return dict(capture_utc=[utc(utc_times[0]), utc(utc_times[-1])],
                matched_camera=camera, schema="splatter360.georef.v1", status="experimental", warnings=warnings,
                matched_poses=len(x), time_range_s=[t[0], t[-1]], altitude_reference=reference,
                origin=dict(latitude_deg=origin[1], longitude_deg=(origin[0]+180)%360-180,
                            altitude_m=origin[2]),
                anchor_lon_lat_alt=anchor.tolist(), meters_per_degree_lon_lat=units[:2].tolist(),
                meters_per_unit=scale, rotation_to_east_north_up=r.tolist(),
                translation_enu_m=offset.tolist(), second_to_first_singular_ratio=spread,
                residual_m=dict(median=np.median(error), p90=np.percentile(error, 90),
                                rms=np.sqrt(np.mean(error**2))))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("poses", type=Path, help="camera-centers.csv or timed .ply.views")
    parser.add_argument("tracks", type=Path, nargs="+", help="GPS work directories in chapter order")
    parser.add_argument("-o", type=Path, required=True, help="New .geo.json sidecar")
    args = parser.parse_args()
    if args.o.suffix != ".json":
        parser.error("Expected a new JSON sidecar")
    gps, chapters, ref = read_tracks(args.tracks)
    result = align(centers(args.poses), gps, ref)
    result["tracks"] = chapters
    text = json.dumps(result, indent=2, allow_nan=False)
    with args.o.open("x", encoding="utf8") as out:
        out.write(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
