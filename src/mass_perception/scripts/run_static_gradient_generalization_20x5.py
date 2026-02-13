#!/usr/bin/env python3
"""Run static 20-level gradient generalization with multi-seed aggregation.

Protocol:
1) For each seed, invoke run_static_gradient_generalization_20.py.
2) Collect each seed's per-level summary rows.
3) Aggregate level-wise mean/std across seeds (ITSC-style reporting).
"""

from __future__ import annotations

import argparse
import csv
import json
import statistics
import subprocess
import time
from pathlib import Path


def parse_seeds(seed_text: str) -> list[int]:
    out = []
    for tok in seed_text.split(','):
        tok = tok.strip()
        if not tok:
            continue
        out.append(int(tok))
    if not out:
        raise ValueError('empty seed list')
    return out


def mean_std(vals: list[float]) -> tuple[float, float]:
    if not vals:
        return 0.0, 0.0
    if len(vals) == 1:
        return float(vals[0]), 0.0
    return float(statistics.mean(vals)), float(statistics.stdev(vals))


def run_cmd(cmd: list[str], timeout: int | None = None) -> int:
    ret = subprocess.run(cmd, check=False, timeout=timeout)
    return int(ret.returncode)


def load_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding='utf-8'))


def ensure_world_running(ros_setup: str, ws_setup: str):
    probe = f"source {ros_setup} && source {ws_setup} && ros2 topic list"
    out = subprocess.check_output(['bash', '-lc', probe], text=True)
    if '/wamv/sensors/lidars/lidar_wamv_sensor/points' in out:
        return

    launch = (
        f"source {ros_setup} && source {ws_setup} && "
        "setsid ros2 launch vrx_gz competition.launch.py "
        "world:=sydney_regatta_obstacles headless:=true "
        "> /tmp/vrx_static_gradient20x5.log 2>&1 &"
    )
    subprocess.run(['bash', '-lc', launch], check=True)
    time.sleep(24)
    out = subprocess.check_output(['bash', '-lc', probe], text=True)
    if '/wamv/sensors/lidars/lidar_wamv_sensor/points' not in out:
        raise RuntimeError('VRX world failed to start; lidar topic missing')


def aggregate_rows(rows: list[dict]) -> tuple[list[dict], dict]:
    metric_keys = [
        'baseline_mis_mean',
        'fusion_mis_mean',
        'baseline_far_mean',
        'fusion_far_mean',
        'baseline_miss_mean',
        'fusion_miss_mean',
        'improve_mis_pct',
        'improve_far_pct',
        'improve_miss_pct',
        'path_baseline_collision',
        'path_fusion_collision',
        'path_baseline_unsafe',
        'path_fusion_unsafe',
        'path_baseline_clear',
        'path_fusion_clear',
        'path_improve_collision_pct',
        'path_improve_unsafe_pct',
        'path_improve_clear_pct',
    ]

    by_level: dict[int, list[dict]] = {}
    for r in rows:
        by_level.setdefault(int(r['level']), []).append(r)

    agg_rows = []
    for lv in sorted(by_level.keys()):
        group = by_level[lv]
        a = {
            'level': lv,
            'severity': float(group[0]['severity']),
            'name': str(group[0]['name']),
            'num_seeds': len(group),
        }
        for k in metric_keys:
            vals = [float(g[k]) for g in group]
            mu, sd = mean_std(vals)
            a[f'{k}_mean'] = mu
            a[f'{k}_std'] = sd

        a['delta_mis_abs_mean'] = a['baseline_mis_mean_mean'] - a['fusion_mis_mean_mean']
        a['delta_far_abs_mean'] = a['baseline_far_mean_mean'] - a['fusion_far_mean_mean']
        a['delta_miss_abs_mean'] = a['baseline_miss_mean_mean'] - a['fusion_miss_mean_mean']
        a['delta_col_abs_mean'] = a['path_baseline_collision_mean'] - a['path_fusion_collision_mean']
        a['delta_unsafe_abs_mean'] = a['path_baseline_unsafe_mean'] - a['path_fusion_unsafe_mean']
        a['delta_clear_abs_mean'] = a['path_fusion_clear_mean'] - a['path_baseline_clear_mean']

        # win flags: fusion better than baseline for this level
        a['fusion_better_mis'] = int(a['delta_mis_abs_mean'] > 0.0)
        a['fusion_better_far'] = int(a['delta_far_abs_mean'] > 0.0)
        a['fusion_better_miss'] = int(a['delta_miss_abs_mean'] > 0.0)
        a['fusion_better_col'] = int(a['delta_col_abs_mean'] > 0.0)
        a['fusion_better_unsafe'] = int(a['delta_unsafe_abs_mean'] > 0.0)
        a['fusion_better_clear'] = int(a['delta_clear_abs_mean'] > 0.0)
        agg_rows.append(a)

    def macro_mean(key: str) -> float:
        if not agg_rows:
            return 0.0
        return float(sum(float(r[key]) for r in agg_rows) / len(agg_rows))

    summary = {
        'levels': len(agg_rows),
        'macro': {
            'baseline_mis_mean': macro_mean('baseline_mis_mean_mean'),
            'fusion_mis_mean': macro_mean('fusion_mis_mean_mean'),
            'baseline_far_mean': macro_mean('baseline_far_mean_mean'),
            'fusion_far_mean': macro_mean('fusion_far_mean_mean'),
            'baseline_miss_mean': macro_mean('baseline_miss_mean_mean'),
            'fusion_miss_mean': macro_mean('fusion_miss_mean_mean'),
            'path_baseline_collision_mean': macro_mean('path_baseline_collision_mean'),
            'path_fusion_collision_mean': macro_mean('path_fusion_collision_mean'),
            'path_baseline_unsafe_mean': macro_mean('path_baseline_unsafe_mean'),
            'path_fusion_unsafe_mean': macro_mean('path_fusion_unsafe_mean'),
            'path_baseline_clear_mean': macro_mean('path_baseline_clear_mean'),
            'path_fusion_clear_mean': macro_mean('path_fusion_clear_mean'),
            'improve_mis_pct_mean': macro_mean('improve_mis_pct_mean'),
            'improve_far_pct_mean': macro_mean('improve_far_pct_mean'),
            'improve_miss_pct_mean': macro_mean('improve_miss_pct_mean'),
            'path_improve_collision_pct_mean': macro_mean('path_improve_collision_pct_mean'),
            'path_improve_unsafe_pct_mean': macro_mean('path_improve_unsafe_pct_mean'),
            'path_improve_clear_pct_mean': macro_mean('path_improve_clear_pct_mean'),
        },
        'win_rate_by_level': {
            'mis': macro_mean('fusion_better_mis'),
            'far': macro_mean('fusion_better_far'),
            'miss': macro_mean('fusion_better_miss'),
            'collision': macro_mean('fusion_better_col'),
            'unsafe': macro_mean('fusion_better_unsafe'),
            'clearance': macro_mean('fusion_better_clear'),
        },
    }

    if agg_rows:
        summary['hardest_level'] = agg_rows[-1]
    return agg_rows, summary


def parse_args():
    ap = argparse.ArgumentParser(description='Multi-seed 20-level static gradient generalization sweep')
    ap.add_argument('--model', required=True)
    ap.add_argument('--result-root', default='~/vrx_ws/src/mass_perception/results/static_gradient20_5seed')
    ap.add_argument('--seeds', default='42,123,2025,314,2718')
    ap.add_argument('--levels', type=int, default=20)
    ap.add_argument('--runs-per-level', type=int, default=1)
    ap.add_argument('--duration', type=float, default=30.0)
    ap.add_argument('--seed-retry-max', type=int, default=1)
    ap.add_argument('--seed-retry-wait', type=float, default=12.0)
    ap.add_argument('--level-retry-max', type=int, default=2)
    ap.add_argument('--level-retry-wait', type=float, default=6.0)
    ap.add_argument('--sim-seed-base', type=int, default=36000)
    ap.add_argument('--dropout-max', type=float, default=0.50)
    ap.add_argument('--noise-xy-max', type=float, default=0.14)
    ap.add_argument('--noise-z-max', type=float, default=0.35)
    ap.add_argument('--memory-decay-base-min', type=float, default=0.72)
    ap.add_argument('--memory-decay-wave-max', type=float, default=0.60)
    ap.add_argument('--occupancy-leak-max', type=float, default=0.62)
    ap.add_argument('--obs-reliability-bias-max', type=float, default=0.26)
    ap.add_argument(
        '--eval-extra-base',
        default=(
            "--goal-set=-95,30;20,-108;66,98;-38,102 "
            "--temporal-alpha 0.66 --temporal-decision-blend 0.55 "
            "--temporal-recall-boost 0.000 --density-recall-gain 0.000 "
            "--recall-rescue-threshold 0.82 --recall-density-min 0.72 --recall-z-min 1.60 --recall-conflict-max 0.24 "
            "--hysteresis-margin 0.06 --planner-unknown-cost-baseline 0.1 --planner-unknown-cost-fusion 4.5 "
            "--planner-occupied-cost 10.0 --planner-impassable-threshold 0.58"
        ),
    )
    ap.add_argument('--ros-setup', default='/opt/ros/humble/setup.bash')
    ap.add_argument('--ws-setup', default='~/vrx_ws/install/setup.bash')
    ap.add_argument('--ensure-world', action='store_true')
    return ap.parse_args()


def main():
    args = parse_args()
    seeds = parse_seeds(args.seeds)
    if args.levels < 2:
        raise ValueError('levels must be >= 2')

    root = Path(args.result_root).expanduser()
    root.mkdir(parents=True, exist_ok=True)
    model = str(Path(args.model).expanduser())
    runner = Path(__file__).resolve().parent / 'run_static_gradient_generalization_20.py'

    if args.ensure_world:
        ensure_world_running(args.ros_setup, args.ws_setup.replace('~', str(Path.home())))

    all_rows = []
    seed_records = []

    for idx, seed in enumerate(seeds):
        seed_dir = root / f'seed_{seed}'
        seed_dir.mkdir(parents=True, exist_ok=True)

        sim_seed_base = int(args.sim_seed_base + 10000 * idx + 100 * (seed % 97))
        cmd = [
            'python3',
            str(runner),
            '--model',
            model,
            '--result-root',
            str(seed_dir),
            '--levels',
            str(args.levels),
            '--runs-per-level',
            str(args.runs_per_level),
            '--duration',
            str(args.duration),
            '--level-retry-max',
            str(args.level_retry_max),
            '--level-retry-wait',
            str(args.level_retry_wait),
            '--sim-seed-base',
            str(sim_seed_base),
            '--dropout-max',
            str(args.dropout_max),
            '--noise-xy-max',
            str(args.noise_xy_max),
            '--noise-z-max',
            str(args.noise_z_max),
            '--memory-decay-base-min',
            str(args.memory_decay_base_min),
            '--memory-decay-wave-max',
            str(args.memory_decay_wave_max),
            '--occupancy-leak-max',
            str(args.occupancy_leak_max),
            '--obs-reliability-bias-max',
            str(args.obs_reliability_bias_max),
            '--eval-extra-base',
            str(args.eval_extra_base),
        ]

        print(f'=== Seed {seed} ({idx + 1}/{len(seeds)}) ===')
        rc = 1
        seed_attempts = max(0, int(args.seed_retry_max)) + 1
        for attempt in range(1, seed_attempts + 1):
            rc = run_cmd(
                cmd,
                timeout=int(args.levels * args.runs_per_level * args.duration + args.levels * 280),
            )
            if rc == 0:
                break
            if attempt < seed_attempts:
                print(f'  [seed-retry {attempt}/{seed_attempts - 1}] seed={seed}, rc={rc}')
                time.sleep(max(0.0, float(args.seed_retry_wait)))
        if rc != 0:
            raise RuntimeError(f'seed run failed: seed={seed}, rc={rc}')

        seed_json = seed_dir / 'static_gradient_20_summary.json'
        if not seed_json.exists():
            raise RuntimeError(f'missing seed summary: {seed_json}')
        sj = load_json(seed_json)
        rows = sj.get('rows', [])
        for r in rows:
            rr = dict(r)
            rr['seed'] = int(seed)
            rr['seed_summary'] = str(seed_json)
            all_rows.append(rr)

        seed_records.append(
            {
                'seed': int(seed),
                'sim_seed_base': sim_seed_base,
                'summary_file': str(seed_json),
                'levels': len(rows),
            }
        )
        print(f'[seed-ok] seed={seed}, levels={len(rows)}')

    agg_rows, agg_summary = aggregate_rows(all_rows)

    out_json = root / 'static_gradient20_5seed_summary.json'
    out_csv = root / 'static_gradient20_5seed_summary.csv'
    out_raw_csv = root / 'static_gradient20_5seed_raw_rows.csv'

    out_json.write_text(
        json.dumps(
            {
                'protocol': {
                    'model': model,
                    'seeds': seeds,
                    'levels': int(args.levels),
                    'runs_per_level': int(args.runs_per_level),
                    'duration_sec': float(args.duration),
                    'seed_retry_max': int(args.seed_retry_max),
                    'level_retry_max': int(args.level_retry_max),
                    'dropout_max': float(args.dropout_max),
                    'noise_xy_max': float(args.noise_xy_max),
                    'noise_z_max': float(args.noise_z_max),
                    'memory_decay_base_min': float(args.memory_decay_base_min),
                    'memory_decay_wave_max': float(args.memory_decay_wave_max),
                    'occupancy_leak_max': float(args.occupancy_leak_max),
                    'obs_reliability_bias_max': float(args.obs_reliability_bias_max),
                },
                'seed_records': seed_records,
                'aggregate_summary': agg_summary,
                'aggregate_rows': agg_rows,
            },
            indent=2,
        ),
        encoding='utf-8',
    )

    if agg_rows:
        with out_csv.open('w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, fieldnames=list(agg_rows[0].keys()))
            w.writeheader()
            w.writerows(agg_rows)

    if all_rows:
        with out_raw_csv.open('w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, fieldnames=list(all_rows[0].keys()))
            w.writeheader()
            w.writerows(all_rows)

    print('=== Multi-Seed 20-Level Static Generalization Done ===')
    print(f'Saved JSON: {out_json}')
    print(f'Saved CSV:  {out_csv}')
    print(f'Saved raw:  {out_raw_csv}')

    macro = agg_summary['macro']
    print(
        f"Macro mis: {macro['baseline_mis_mean']:.4f}->{macro['fusion_mis_mean']:.4f} "
        f"({macro['improve_mis_pct_mean']:+.2f}%), "
        f"FAR: {macro['baseline_far_mean']:.4f}->{macro['fusion_far_mean']:.4f} "
        f"({macro['improve_far_pct_mean']:+.2f}%), "
        f"miss: {macro['baseline_miss_mean']:.4f}->{macro['fusion_miss_mean']:.4f} "
        f"({macro['improve_miss_pct_mean']:+.2f}%)"
    )


if __name__ == '__main__':
    main()
