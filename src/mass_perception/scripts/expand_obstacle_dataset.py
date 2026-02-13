#!/usr/bin/env python3
"""Expand MASS obstacle dataset by replication + geometric perturbation.

This script is used to quickly scale dataset size (e.g. x100) while preserving
label semantics and frame-wise split capability.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np


def parse_args():
    ap = argparse.ArgumentParser(description='Expand obstacle dataset with perturbation')
    ap.add_argument(
        '--input',
        default='~/vrx_ws/src/mass_perception/data/obstacle_dataset_dynamic_dense.npz',
        help='Input npz dataset path',
    )
    ap.add_argument(
        '--output',
        default='~/vrx_ws/src/mass_perception/data/obstacle_dataset_dynamic_dense_x100.npz',
        help='Output npz dataset path',
    )
    ap.add_argument('--factor', type=int, default=100, help='Expansion factor')
    ap.add_argument('--seed', type=int, default=2026, help='Random seed')
    ap.add_argument(
        '--base-xy-noise',
        type=float,
        default=0.02,
        help='Base XY Gaussian noise std (meters)',
    )
    ap.add_argument(
        '--max-xy-noise',
        type=float,
        default=0.18,
        help='Max XY Gaussian noise std (meters)',
    )
    ap.add_argument(
        '--base-z-noise',
        type=float,
        default=0.03,
        help='Base Z Gaussian noise std (meters)',
    )
    ap.add_argument(
        '--max-z-noise',
        type=float,
        default=0.25,
        help='Max Z Gaussian noise std (meters)',
    )
    ap.add_argument(
        '--yaw-jitter-std',
        type=float,
        default=0.06,
        help='Per-sample yaw jitter std (radians)',
    )
    return ap.parse_args()


def recompute_derived(feat: np.ndarray):
    # Feature layout: x, y, z, radial, abs_z, azimuth
    x = feat[:, 0]
    y = feat[:, 1]
    z = feat[:, 2]
    feat[:, 3] = np.hypot(x, y)
    feat[:, 4] = np.abs(z)
    feat[:, 5] = np.arctan2(y, x)


def main():
    args = parse_args()

    in_path = Path(args.input).expanduser()
    out_path = Path(args.output).expanduser()
    out_path.parent.mkdir(parents=True, exist_ok=True)

    if args.factor < 1:
        raise ValueError('factor must be >= 1')

    rng = np.random.default_rng(args.seed)
    src = np.load(in_path, allow_pickle=True)

    feat = src['features'].astype(np.float32)
    labels = src['labels'].astype(np.int64)
    frame_ids = src['frame_ids'].astype(np.int32)
    feature_names = src['feature_names'] if 'feature_names' in src.files else np.array(
        ['x', 'y', 'z', 'radial', 'abs_z', 'azimuth'],
        dtype=object,
    )

    n, d = feat.shape
    if d != 6:
        raise RuntimeError(f'Expected 6 features, got {d}')

    n_out = n * args.factor
    feat_out = np.empty((n_out, d), dtype=np.float32)
    labels_out = np.empty((n_out,), dtype=np.int64)
    frame_out = np.empty((n_out,), dtype=np.int32)

    frame_stride = int(frame_ids.max()) + 1
    denom = max(1, args.factor - 1)

    for rep in range(args.factor):
        s = rep * n
        e = s + n
        chunk = feat.copy()

        level = rep / denom
        xy_std = args.base_xy_noise + (args.max_xy_noise - args.base_xy_noise) * level
        z_std = args.base_z_noise + (args.max_z_noise - args.base_z_noise) * level

        yaw = rng.normal(0.0, args.yaw_jitter_std, size=n).astype(np.float32)
        c = np.cos(yaw)
        t = np.sin(yaw)
        x0 = chunk[:, 0].copy()
        y0 = chunk[:, 1].copy()
        chunk[:, 0] = c * x0 - t * y0
        chunk[:, 1] = t * x0 + c * y0

        chunk[:, 0] += rng.normal(0.0, xy_std, size=n).astype(np.float32)
        chunk[:, 1] += rng.normal(0.0, xy_std, size=n).astype(np.float32)
        chunk[:, 2] += rng.normal(0.0, z_std, size=n).astype(np.float32)
        recompute_derived(chunk)

        feat_out[s:e] = chunk
        labels_out[s:e] = labels
        frame_out[s:e] = frame_ids + rep * frame_stride

        if (rep + 1) % max(1, args.factor // 10) == 0:
            print(f'progress {rep + 1}/{args.factor}')

    meta = {
        'source_dataset': str(in_path),
        'expansion_factor': int(args.factor),
        'seed': int(args.seed),
        'input_samples': int(n),
        'output_samples': int(n_out),
        'noise_cfg': {
            'base_xy_noise': float(args.base_xy_noise),
            'max_xy_noise': float(args.max_xy_noise),
            'base_z_noise': float(args.base_z_noise),
            'max_z_noise': float(args.max_z_noise),
            'yaw_jitter_std': float(args.yaw_jitter_std),
        },
    }
    meta_json = np.array([json.dumps(meta, ensure_ascii=False)], dtype=object)

    np.savez(
        out_path,
        features=feat_out,
        labels=labels_out,
        frame_ids=frame_out,
        feature_names=feature_names,
        meta_json=meta_json,
    )

    pos = int(labels_out.sum())
    neg = int((labels_out == 0).sum())
    print(f'saved={out_path}')
    print(f'samples={n_out} pos={pos} neg={neg}')


if __name__ == '__main__':
    main()
