#!/usr/bin/env python3
"""Run 10-level degradation generalization sweep for MASS."""

import argparse
import csv
import json
import subprocess
from pathlib import Path


DEGRADATION_LEVELS = [
    {"name": "L01_clear", "dropout": 0.00, "noise_xy": 0.00, "noise_z": 0.00},
    {"name": "L02_very_light", "dropout": 0.05, "noise_xy": 0.01, "noise_z": 0.03},
    {"name": "L03_light", "dropout": 0.10, "noise_xy": 0.02, "noise_z": 0.05},
    {"name": "L04_light_plus", "dropout": 0.15, "noise_xy": 0.03, "noise_z": 0.07},
    {"name": "L05_mild", "dropout": 0.20, "noise_xy": 0.04, "noise_z": 0.10},
    {"name": "L06_medium", "dropout": 0.25, "noise_xy": 0.05, "noise_z": 0.12},
    {"name": "L07_medium_plus", "dropout": 0.30, "noise_xy": 0.06, "noise_z": 0.16},
    {"name": "L08_heavy", "dropout": 0.35, "noise_xy": 0.08, "noise_z": 0.20},
    {"name": "L09_very_heavy", "dropout": 0.40, "noise_xy": 0.10, "noise_z": 0.25},
    {"name": "L10_extreme", "dropout": 0.45, "noise_xy": 0.12, "noise_z": 0.30},
]


def run_cmd(cmd):
    return subprocess.run(cmd, check=False)


def load_summary(path: Path):
    return json.loads(path.read_text(encoding='utf-8'))


def pick_mean(summary, method, metric):
    return float(summary['summary'][method][metric]['mean'])


def pick_std(summary, method, metric):
    return float(summary['summary'][method][metric]['std'])


def parse_args():
    ap = argparse.ArgumentParser(description='10-level degradation generalization sweep')
    ap.add_argument('--runs-per-level', type=int, default=2)
    ap.add_argument('--duration', type=float, default=30.0)
    ap.add_argument('--occ-threshold', type=float, default=0.75)
    ap.add_argument('--fusion-threshold-bias', type=float, default=0.04)
    ap.add_argument('--world-name', default='sydney_regatta_dynamic_dense')
    ap.add_argument('--model', default='~/vrx_ws/src/mass_perception/models_dynamic_dense/pointnet_lite_obstacle.pt')
    ap.add_argument('--result-root', default='~/vrx_ws/src/mass_perception/results/generalization_sweep_10_levels')
    ap.add_argument('--seed-base', type=int, default=200)
    ap.add_argument('--sim-seed-base', type=int, default=2200)
    return ap.parse_args()


def main():
    args = parse_args()
    root = Path(args.result_root).expanduser()
    root.mkdir(parents=True, exist_ok=True)

    runner = Path(__file__).parent / 'run_itsc_dynamic_benchmark.py'
    model = str(Path(args.model).expanduser())

    rows = []
    for i, lv in enumerate(DEGRADATION_LEVELS, start=1):
        lv_dir = root / f'{i:02d}_{lv["name"]}'
        lv_dir.mkdir(parents=True, exist_ok=True)

        cmd = [
            'python3', str(runner),
            '--runs', str(args.runs_per_level),
            '--duration', str(args.duration),
            '--occ-threshold', str(args.occ_threshold),
            '--fusion-threshold-bias', str(args.fusion_threshold_bias),
            '--world-name', args.world_name,
            '--model', model,
            '--sim-dropout-rate', str(lv['dropout']),
            '--sim-noise-std', str(lv['noise_xy']),
            '--sim-noise-z-std', str(lv['noise_z']),
            '--result-dir', str(lv_dir),
            '--seed-base', str(args.seed_base + 100 * i),
            '--sim-seed-base', str(args.sim_seed_base + 1000 * i),
        ]

        print(
            f"\n[LEVEL {i:02d}/10] {lv['name']} | "
            f"dropout={lv['dropout']:.2f}, xy_noise={lv['noise_xy']:.3f}, z_noise={lv['noise_z']:.3f}"
        )
        rc = run_cmd(cmd)
        if rc.returncode != 0:
            raise RuntimeError(f'benchmark failed at level {lv["name"]}, rc={rc.returncode}')

        summary_path = lv_dir / 'itsc_summary.json'
        if not summary_path.exists():
            raise RuntimeError(f'missing summary file: {summary_path}')
        s = load_summary(summary_path)

        row = {
            'level': i,
            'name': lv['name'],
            'dropout': lv['dropout'],
            'noise_xy': lv['noise_xy'],
            'noise_z': lv['noise_z'],
            'baseline_mis_mean': pick_mean(s, 'baseline', 'misclassification_rate'),
            'baseline_mis_std': pick_std(s, 'baseline', 'misclassification_rate'),
            'fusion_mis_mean': pick_mean(s, 'adaptive_fusion', 'misclassification_rate'),
            'fusion_mis_std': pick_std(s, 'adaptive_fusion', 'misclassification_rate'),
            'baseline_far_mean': pick_mean(s, 'baseline', 'false_alarm_rate'),
            'baseline_far_std': pick_std(s, 'baseline', 'false_alarm_rate'),
            'fusion_far_mean': pick_mean(s, 'adaptive_fusion', 'false_alarm_rate'),
            'fusion_far_std': pick_std(s, 'adaptive_fusion', 'false_alarm_rate'),
            'baseline_miss_mean': pick_mean(s, 'baseline', 'miss_rate'),
            'fusion_miss_mean': pick_mean(s, 'adaptive_fusion', 'miss_rate'),
            'improve_mis_pct': 100.0 * float(s['summary']['improvement']['misclassification_rate']),
            'improve_far_pct': 100.0 * float(s['summary']['improvement']['false_alarm_rate']),
            'improve_miss_pct': 100.0 * float(s['summary']['improvement']['miss_rate']),
            'summary_file': str(summary_path),
        }
        rows.append(row)

        print(
            f"  mis: {row['baseline_mis_mean']:.4f} -> {row['fusion_mis_mean']:.4f} "
            f"({row['improve_mis_pct']:+.2f}%) | "
            f"FAR: {row['baseline_far_mean']:.4f} -> {row['fusion_far_mean']:.4f} "
            f"({row['improve_far_pct']:+.2f}%)"
        )

    out_json = root / 'generalization_sweep_summary.json'
    out_csv = root / 'generalization_sweep_summary.csv'

    out_json.write_text(
        json.dumps(
            {
                'protocol': {
                    'levels': len(DEGRADATION_LEVELS),
                    'runs_per_level': args.runs_per_level,
                    'duration_sec': args.duration,
                    'occ_threshold': args.occ_threshold,
                    'fusion_threshold_bias': args.fusion_threshold_bias,
                    'world_name': args.world_name,
                    'model': model,
                },
                'rows': rows,
            },
            indent=2,
        ),
        encoding='utf-8',
    )

    fields = list(rows[0].keys()) if rows else []
    with out_csv.open('w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)

    print('\n=== 10-Level Generalization Sweep Done ===')
    print(f'Saved JSON: {out_json}')
    print(f'Saved CSV:  {out_csv}')


if __name__ == '__main__':
    main()
