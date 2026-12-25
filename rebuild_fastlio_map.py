#!/usr/bin/env python3
"""Rebuild the P450 FAST-LIO map from fastlio.bag.

The original export accumulated every /uav1/mid360_world_point message and
voxelised the result at 5 cm, so most points are single-view long-range
returns far outside the flight track.  This script re-accumulates the same
clouds and keeps only the part that is supported by repeated close-range
views, then optionally removes the global floor tilt (gravity alignment).
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np
import rosbag

CLOUD_TOPIC = '/uav1/mid360_world_point'
ODOM_TOPIC = '/Odometry'
KEY_OFFSET = 1 << 20
KEY_SHIFT = 21


def voxel_keys(points, size):
    index = np.floor(points / size).astype(np.int64) + KEY_OFFSET
    return (index[:, 0] << (2 * KEY_SHIFT)) | (index[:, 1] << KEY_SHIFT) | index[:, 2]


def write_pcd(path, points):
    points = np.ascontiguousarray(points, dtype='<f4')
    header = (
        '# .PCD v0.7 - Point Cloud Data file format\n'
        'VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
        'WIDTH {}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {}\nDATA binary\n'
    ).format(len(points), len(points))
    with open(path, 'wb') as stream:
        stream.write(header.encode('ascii'))
        stream.write(points.tobytes())


def fit_plane(points, band):
    """Iteratively fit z = a*x + b*y + c to the lowest dense layer."""
    z = points[:, 2]
    edges = np.arange(z.min(), z.min() + 1.0, 0.02)
    hist, _ = np.histogram(z, bins=edges)
    z0 = float(edges[int(hist.argmax())])
    coef = np.array([0.0, 0.0, z0])
    for _ in range(8):
        residual = points[:, 2] - (coef[0] * points[:, 0] + coef[1] * points[:, 1] + coef[2])
        sel = np.abs(residual) < band
        if sel.sum() < 50:
            raise RuntimeError('floor plane fit lost its support')
        mat = np.column_stack([points[sel, 0], points[sel, 1], np.ones(int(sel.sum()))])
        coef = np.linalg.lstsq(mat, points[sel, 2], rcond=None)[0]
        band = max(0.04, band * 0.75)
    residual = points[:, 2] - (coef[0] * points[:, 0] + coef[1] * points[:, 1] + coef[2])
    sel = np.abs(residual) < band
    return coef, sel, float(np.sqrt(np.mean(residual[sel] ** 2)))


def rotation_to_level(coef):
    normal = np.array([-coef[0], -coef[1], 1.0])
    normal /= np.linalg.norm(normal)
    axis = np.cross(normal, [0.0, 0.0, 1.0])
    s = float(np.linalg.norm(axis))
    c = float(normal[2])
    if s < 1e-12:
        return np.eye(3), 0.0
    axis /= s
    k = np.array([[0.0, -axis[2], axis[1]], [axis[2], 0.0, -axis[0]], [-axis[1], axis[0], 0.0]])
    return np.eye(3) + s * k + (1.0 - c) * k.dot(k), math.degrees(math.atan2(s, c))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('out_dir', type=Path)
    parser.add_argument('--voxel', type=float, default=0.05)
    parser.add_argument('--max-range', type=float, default=6.0)
    parser.add_argument('--min-range', type=float, default=0.3)
    parser.add_argument('--max-track-dist', type=float, default=3.0)
    parser.add_argument('--min-views', type=int, default=2)
    parser.add_argument('--detrend', action='store_true',
                        help='remove the linear floor ramp z = a*x + b*y (shear, xy unchanged)')
    args = parser.parse_args()

    bag = rosbag.Bag(str(args.bag))
    odom = []
    for _, msg, _ in bag.read_messages(topics=[ODOM_TOPIC]):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        odom.append((msg.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w))
    odom = np.asarray(odom, dtype=np.float64)
    odom = odom[np.argsort(odom[:, 0])]
    track_xy = odom[:, 1:3].copy()

    clouds, frame_keys = [], []
    for _, msg, _ in bag.read_messages(topics=[CLOUD_TOPIC]):
        stamp = msg.header.stamp.to_sec()
        sensor = odom[int(np.abs(odom[:, 0] - stamp).argmin()), 1:4]
        points = np.frombuffer(msg.data, dtype=np.float32)
        points = points.reshape(-1, msg.point_step // 4)[:, :3].astype(np.float64)
        rng = np.linalg.norm(points - sensor, axis=1)
        keep = (rng <= args.max_range) & (rng >= args.min_range)
        keep &= np.isfinite(points).all(axis=1)
        points = points[keep]
        clouds.append(points)
        frame_keys.append(np.unique(voxel_keys(points, args.voxel)))
    bag.close()

    total = sum(len(c) for c in clouds)
    points = np.concatenate(clouds)
    keys = voxel_keys(points, args.voxel)
    unique_keys, first = np.unique(keys, return_index=True)
    centers = points[first]

    view_keys, view_counts = np.unique(np.concatenate(frame_keys), return_counts=True)
    slot = np.searchsorted(view_keys, unique_keys)
    per_voxel_views = view_counts[np.minimum(slot, len(view_keys) - 1)]
    views_hist = {str(k): int((per_voxel_views == k).sum()) for k in (1, 2, 3, 4, 5)}
    views_hist['6+'] = int((per_voxel_views >= 6).sum())

    keep = per_voxel_views >= args.min_views
    centers = centers[keep]
    per_voxel_views = per_voxel_views[keep]

    dist = np.empty(len(centers))
    for start in range(0, len(centers), 20000):
        chunk = centers[start:start + 20000, :2]
        dist[start:start + 20000] = np.sqrt(
            ((chunk[:, None, :] - track_xy[None, :, :]) ** 2).sum(axis=2)).min(axis=1)
    near = dist <= args.max_track_dist
    report = {
        'bag': str(args.bag),
        'parameters': {k: str(v) for k, v in vars(args).items()},
        'frames': len(clouds),
        'raw_points': int(total),
        'voxels_before_view_filter': int(len(unique_keys)),
        'views_histogram': views_hist,
        'voxels_after_view_filter': int(len(centers)),
        'distance_to_track_m': {
            'median': float(np.median(dist)), 'p90': float(np.percentile(dist, 90)),
            'max': float(dist.max())},
        'voxels_after_track_filter': int(near.sum()),
        'track_radius_kept_fraction': float(near.mean()),
    }
    centers = centers[near]
    per_voxel_views = per_voxel_views[near]
    track_xy = track_xy

    if args.detrend:
        coef, sel, rms = fit_plane(centers, 0.12)
        tilt = math.degrees(math.atan(math.hypot(coef[0], coef[1])))
        report['floor_fit_before'] = {
            'plane_az_b': [float(coef[0]), float(coef[1]), float(coef[2])],
            'tilt_deg': float(tilt), 'rms_m': float(rms),
            'inliers': int(sel.sum()), 'z_floor_median_m': float(np.median(centers[sel, 2]))}
        centers[:, 2] -= coef[0] * centers[:, 0] + coef[1] * centers[:, 1]
        odom[:, 3] -= coef[0] * odom[:, 1] + coef[1] * odom[:, 2]
        keys = voxel_keys(centers, args.voxel)
        order = np.argsort(keys, kind='stable')
        sorted_keys = keys[order]
        firsts = np.flatnonzero(np.concatenate([[True], sorted_keys[1:] != sorted_keys[:-1]]))
        pick = order[firsts]
        centers = centers[pick]
        per_voxel_views = per_voxel_views[pick]
        coef2, sel2, rms2 = fit_plane(centers, 0.10)
        report['floor_fit_after'] = {
            'tilt_deg': float(math.degrees(math.atan(math.hypot(coef2[0], coef2[1])))),
            'rms_m': float(rms2), 'inliers': int(sel2.sum()),
            'z_floor_median_m': float(np.median(centers[sel2, 2])),
            'floor_z_plane_constant_m': float(coef2[2])}

    args.out_dir.mkdir(parents=True, exist_ok=True)
    write_pcd(args.out_dir / 'map_camera_init_5cm.pcd', centers)
    lines = ['stamp_ns,x_m,y_m,z_m,qx,qy,qz,qw\n']
    for row in odom:
        lines.append('{}, {:.9f}, {:.9f}, {:.9f}, {:.9f}, {:.9f}, {:.9f}, {:.9f}\n'.format(
            int(round(row[0] * 1e9)), *row[1:]))
    (args.out_dir / 'trajectory_camera_init.csv').write_text(''.join(lines))
    report['output_points'] = int(len(centers))
    if 'floor_fit_after' in report:
        report['floor_z_m'] = report['floor_fit_after']['z_floor_median_m']
    report['output_bounds'] = {
        'x': [float(centers[:, 0].min()), float(centers[:, 0].max())],
        'y': [float(centers[:, 1].min()), float(centers[:, 1].max())],
        'z': [float(centers[:, 2].min()), float(centers[:, 2].max())]}
    (args.out_dir / 'rebuild_report.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
