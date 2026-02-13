#!/usr/bin/env python3
"""Run 20-level static gradient-environment generalization benchmark."""

from __future__ import annotations

import argparse
import csv
import json
import subprocess
import time
from pathlib import Path


def run_cmd(cmd, timeout=None):
    return subprocess.run(cmd, check=False, timeout=timeout)


def load_json(path: Path):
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
        "> /tmp/vrx_static_gradient20.log 2>&1 &"
    )
    subprocess.run(['bash', '-lc', launch], check=True)
    time.sleep(22)
    out = subprocess.check_output(['bash', '-lc', probe], text=True)
    if '/wamv/sensors/lidars/lidar_wamv_sensor/points' not in out:
        raise RuntimeError('VRX world failed to start; lidar topic missing')


def pick_mean(summary, method, metric):
    return float(summary['summary'][method][metric]['mean'])


def pick_std(summary, method, metric):
    return float(summary['summary'][method][metric]['std'])


def parse_args():
    ap = argparse.ArgumentParser(description='20-level static gradient generalization sweep')
    ap.add_argument('--model', required=True)
    ap.add_argument('--result-root', default='~/vrx_ws/src/mass_perception/results/static_generalization_20_levels')
    ap.add_argument('--levels', type=int, default=20)
    ap.add_argument('--runs-per-level', type=int, default=2)
    ap.add_argument('--duration', type=float, default=30.0)
    ap.add_argument('--level-retry-max', type=int, default=2)
    ap.add_argument('--level-retry-wait', type=float, default=6.0)
    ap.add_argument('--sim-seed-base', type=int, default=26000)
    ap.add_argument('--dropout-max', type=float, default=0.50)
    ap.add_argument('--noise-xy-max', type=float, default=0.14)
    ap.add_argument('--noise-z-max', type=float, default=0.35)
    ap.add_argument('--memory-decay-base-min', type=float, default=0.72)
    ap.add_argument('--memory-decay-wave-max', type=float, default=0.60)
    ap.add_argument('--occupancy-leak-max', type=float, default=0.62)
    ap.add_argument('--obs-reliability-bias-max', type=float, default=0.26)
    ap.add_argument('--ros-setup', default='/opt/ros/humble/setup.bash')
    ap.add_argument('--ws-setup', default='~/vrx_ws/install/setup.bash')
    ap.add_argument('--ensure-world', action='store_true')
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
    return ap.parse_args()


def main():
    args = parse_args()
    if args.levels < 2:
        raise ValueError('levels must be >= 2')

    if args.ensure_world:
        ensure_world_running(args.ros_setup, args.ws_setup.replace('~', str(Path.home())))

    root = Path(args.result_root).expanduser()
    root.mkdir(parents=True, exist_ok=True)
    model = str(Path(args.model).expanduser())

    runner = Path(__file__).resolve().parent / 'run_itsc_static_benchmark.py'
    rows = []

    for i in range(1, args.levels + 1):
        sev = (i - 1) / float(args.levels - 1)
        dropout = args.dropout_max * sev
        noise_xy = args.noise_xy_max * sev
        noise_z = args.noise_z_max * sev
        memory_decay_base = 0.95 - (0.95 - args.memory_decay_base_min) * sev
        memory_decay_wave = 0.12 + (args.memory_decay_wave_max - 0.12) * sev
        occupancy_leak = 0.12 + (args.occupancy_leak_max - 0.12) * sev
        obs_reliability_bias = 0.04 + (args.obs_reliability_bias_max - 0.04) * sev

        level_name = f'L{i:02d}_S{sev:.3f}'
        level_dir = root / f'{i:02d}_{level_name}'
        level_dir.mkdir(parents=True, exist_ok=True)

        eval_extra = (
            f"{args.eval_extra_base} "
            f"--memory-decay-base {memory_decay_base:.6f} "
            f"--memory-decay-wave {memory_decay_wave:.6f} "
            f"--occupancy-leak {occupancy_leak:.6f} "
            f"--motion-forget-gain 0.65 "
            f"--conflict-forget-gain 0.55 "
            f"--obs-reliability-bias {obs_reliability_bias:.6f}"
        )

        cmd = [
            'python3', str(runner),
            '--runs', str(args.runs_per_level),
            '--duration', str(args.duration),
            '--model', model,
            '--result-dir', str(level_dir),
            '--sim-dropout-rate', f'{dropout:.6f}',
            '--sim-noise-std', f'{noise_xy:.6f}',
            '--sim-noise-z-std', f'{noise_z:.6f}',
            '--sim-seed-base', str(args.sim_seed_base + 100 * i),
            '--eval-extra', eval_extra,
        ]

        print(
            f"[LEVEL {i:02d}/{args.levels}] sev={sev:.3f}, "
            f"dropout={dropout:.3f}, noise_xy={noise_xy:.3f}, noise_z={noise_z:.3f}"
        )
        summary_path = level_dir / 'itsc_summary.json'
        ok = False
        max_attempt = max(0, int(args.level_retry_max)) + 1
        for attempt in range(1, max_attempt + 1):
            if summary_path.exists():
                summary_path.unlink()
            for stale in level_dir.glob('run_*.json'):
                stale.unlink()
            rc = run_cmd(cmd, timeout=int(args.duration * args.runs_per_level + 260))
            if rc.returncode == 0 and summary_path.exists():
                ok = True
                break
            if attempt < max_attempt:
                print(
                    f"  [retry {attempt}/{max_attempt - 1}] level={level_name}, "
                    f"rc={rc.returncode}, summary_exists={summary_path.exists()}"
                )
                time.sleep(max(0.0, float(args.level_retry_wait)))
        if not ok:
            raise RuntimeError(f'benchmark failed at {level_name}, rc={rc.returncode}')

        if not summary_path.exists():
            raise RuntimeError(f'missing summary file: {summary_path}')
        s = load_json(summary_path)

        row = {
            'level': i,
            'severity': sev,
            'name': level_name,
            'dropout': dropout,
            'noise_xy': noise_xy,
            'noise_z': noise_z,
            'memory_decay_base': memory_decay_base,
            'memory_decay_wave': memory_decay_wave,
            'occupancy_leak': occupancy_leak,
            'obs_reliability_bias': obs_reliability_bias,
            'baseline_mis_mean': pick_mean(s, 'baseline', 'misclassification_rate'),
            'fusion_mis_mean': pick_mean(s, 'adaptive_fusion', 'misclassification_rate'),
            'baseline_far_mean': pick_mean(s, 'baseline', 'false_alarm_rate'),
            'fusion_far_mean': pick_mean(s, 'adaptive_fusion', 'false_alarm_rate'),
            'baseline_miss_mean': pick_mean(s, 'baseline', 'miss_rate'),
            'fusion_miss_mean': pick_mean(s, 'adaptive_fusion', 'miss_rate'),
            'baseline_mis_std': pick_std(s, 'baseline', 'misclassification_rate'),
            'fusion_mis_std': pick_std(s, 'adaptive_fusion', 'misclassification_rate'),
            'baseline_far_std': pick_std(s, 'baseline', 'false_alarm_rate'),
            'fusion_far_std': pick_std(s, 'adaptive_fusion', 'false_alarm_rate'),
            'improve_mis_pct': 100.0 * float(s['summary']['improvement']['misclassification_rate']),
            'improve_far_pct': 100.0 * float(s['summary']['improvement']['false_alarm_rate']),
            'improve_miss_pct': 100.0 * float(s['summary']['improvement']['miss_rate']),
            'path_baseline_collision': float(s['summary']['path_safety']['baseline']['collision_rate']['mean']),
            'path_fusion_collision': float(s['summary']['path_safety']['adaptive_fusion']['collision_rate']['mean']),
            'path_baseline_unsafe': float(s['summary']['path_safety']['baseline']['unsafe_path_rate']['mean']),
            'path_fusion_unsafe': float(s['summary']['path_safety']['adaptive_fusion']['unsafe_path_rate']['mean']),
            'path_baseline_clear': float(s['summary']['path_safety']['baseline']['mean_clearance_m']['mean']),
            'path_fusion_clear': float(s['summary']['path_safety']['adaptive_fusion']['mean_clearance_m']['mean']),
            'path_improve_collision_pct': 100.0 * float(s['summary']['path_improvement'].get('collision_rate', 0.0)),
            'path_improve_unsafe_pct': 100.0 * float(s['summary']['path_improvement'].get('unsafe_path_rate', 0.0)),
            'path_improve_clear_pct': 100.0 * float(s['summary']['path_improvement'].get('mean_clearance_m', 0.0)),
            'summary_file': str(summary_path),
        }
        rows.append(row)

        print(
            f"  mis {row['baseline_mis_mean']:.4f}->{row['fusion_mis_mean']:.4f} "
            f"({row['improve_mis_pct']:+.2f}%), FAR {row['baseline_far_mean']:.4f}->{row['fusion_far_mean']:.4f} "
            f"({row['improve_far_pct']:+.2f}%), col {row['path_baseline_collision']:.4f}->{row['path_fusion_collision']:.4f}"
        )

    out_json = root / 'static_gradient_20_summary.json'
    out_csv = root / 'static_gradient_20_summary.csv'

    out_json.write_text(
        json.dumps(
            {
                'protocol': {
                    'levels': args.levels,
                    'runs_per_level': args.runs_per_level,
                    'duration_sec': args.duration,
                    'model': model,
                    'dropout_max': args.dropout_max,
                    'noise_xy_max': args.noise_xy_max,
                    'noise_z_max': args.noise_z_max,
                    'memory_decay_base_min': args.memory_decay_base_min,
                    'memory_decay_wave_max': args.memory_decay_wave_max,
                    'occupancy_leak_max': args.occupancy_leak_max,
                    'obs_reliability_bias_max': args.obs_reliability_bias_max,
                },
                'rows': rows,
            },
            indent=2,
        ),
        encoding='utf-8',
    )

    fields = list(rows[0].keys()) if rows else []
    with out_csv.open('w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)

    print('=== 20-Level Static Gradient Generalization Done ===')
    print(f'Saved JSON: {out_json}')
    print(f'Saved CSV:  {out_csv}')


if __name__ == '__main__':
    main()
