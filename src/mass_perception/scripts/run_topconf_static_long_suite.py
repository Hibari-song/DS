#!/usr/bin/env python3
"""Top-conference style long-training suite for static-scene MASS evaluation.

Pipeline:
1) Run multiple long-training groups in parallel (physics-guided model).
2) Evaluate each checkpoint with static ITSC-style benchmark (includes path safety).
3) Select best configuration by safety-priority score.
4) Run final multi-run benchmark for best config.
5) Train additional recent baseline (PTv3-Tiny path) using existing script.
6) Save unified summary JSON.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path


@dataclass
class TrainJob:
    name: str
    out_dir: Path
    cmd: list[str]
    log_path: Path


def run(cmd: list[str], timeout: int | None = None, check: bool = True):
    return subprocess.run(cmd, check=check, timeout=timeout)


def ensure_world_running(ros_setup: str, ws_setup: str):
    probe_cmd = f"source {ros_setup} && source {ws_setup} && ros2 topic list"
    out = subprocess.check_output(['bash', '-lc', probe_cmd], text=True)
    if '/wamv/sensors/lidars/lidar_wamv_sensor/points' in out:
        return

    launch_cmd = (
        f"source {ros_setup} && source {ws_setup} && "
        "setsid ros2 launch vrx_gz competition.launch.py "
        "world:=sydney_regatta_obstacles headless:=true "
        "> /tmp/vrx_topconf_static.log 2>&1 &"
    )
    subprocess.run(['bash', '-lc', launch_cmd], check=True)
    time.sleep(22)
    out = subprocess.check_output(['bash', '-lc', probe_cmd], text=True)
    if '/wamv/sensors/lidars/lidar_wamv_sensor/points' not in out:
        raise RuntimeError('VRX static world failed to start; lidar topic missing')


def spawn_parallel_train(jobs: list[TrainJob], max_parallel: int):
    queue = jobs[:]
    running: list[tuple[TrainJob, subprocess.Popen]] = []
    completed: list[dict] = []

    while queue or running:
        while queue and len(running) < max_parallel:
            job = queue.pop(0)
            job.log_path.parent.mkdir(parents=True, exist_ok=True)
            with open(job.log_path, 'w', encoding='utf-8') as fp:
                fp.write(' '.join(job.cmd) + '\n\n')
            fp = open(job.log_path, 'a', encoding='utf-8')
            p = subprocess.Popen(job.cmd, stdout=fp, stderr=subprocess.STDOUT)
            running.append((job, p))
            print(f'[train-start] {job.name} pid={p.pid}')

        time.sleep(2.0)
        still = []
        for job, p in running:
            ret = p.poll()
            if ret is None:
                still.append((job, p))
                continue
            print(f'[train-done] {job.name} exit={ret}')
            completed.append({'name': job.name, 'exit_code': int(ret), 'out_dir': str(job.out_dir), 'log': str(job.log_path)})
        running = still

    return completed


def load_json(path: Path):
    return json.loads(path.read_text(encoding='utf-8'))


def safety_priority_score(summary: dict) -> float:
    """Lower is better; safety-first objective."""
    s = summary['summary']
    m = s['adaptive_fusion']
    mis = float(m['misclassification_rate']['mean'])
    far = float(m['false_alarm_rate']['mean'])
    miss = float(m['miss_rate']['mean'])

    p = s.get('path_safety', {}).get('adaptive_fusion', {})
    col = float(p.get('collision_rate', {}).get('mean', 1.0))
    unsafe = float(p.get('unsafe_path_rate', {}).get('mean', 1.0))
    risk = float(p.get('mean_path_risk', {}).get('mean', 1.0))
    found = float(p.get('path_found_rate', {}).get('mean', 0.0))

    score = (
        120.0 * col
        + 60.0 * unsafe
        + 8.0 * miss
        + 2.0 * far
        + 1.0 * mis
        + 2.5 * risk
        + 2.0 * max(0.0, 0.95 - found)
    )
    return float(score)


def main():
    ap = argparse.ArgumentParser(description='Topconf static long suite')
    ap.add_argument('--dataset', default='~/vrx_ws/src/mass_perception/data/obstacle_dataset_dynamic_dense.npz')
    ap.add_argument('--suite-dir', default='~/vrx_ws/src/mass_perception/results/topconf_static_suite')
    ap.add_argument('--models-dir', default='~/vrx_ws/src/mass_perception/models_topconf_static_suite')
    ap.add_argument('--epochs', type=int, default=420)
    ap.add_argument('--max-parallel', type=int, default=2)
    ap.add_argument('--train-batch', type=int, default=1536)
    ap.add_argument('--eval-runs', type=int, default=2)
    ap.add_argument('--eval-duration', type=float, default=40.0)
    ap.add_argument('--final-runs', type=int, default=3)
    ap.add_argument('--final-duration', type=float, default=45.0)
    ap.add_argument('--ros-setup', default='/opt/ros/humble/setup.bash')
    ap.add_argument('--ws-setup', default='~/vrx_ws/install/setup.bash')
    args = ap.parse_args()

    root = Path(args.suite_dir).expanduser()
    root.mkdir(parents=True, exist_ok=True)
    models_root = Path(args.models_dir).expanduser()
    models_root.mkdir(parents=True, exist_ok=True)

    script_dir = Path(__file__).resolve().parent
    train_script = script_dir / 'train_physics_guided_obstacle_paper_long.py'
    static_bench_script = script_dir / 'run_itsc_static_benchmark.py'
    baseline_train_script = script_dir / 'train_obstacle_models.py'

    dataset = str(Path(args.dataset).expanduser())

    # Long-training configs (paper-style grid)
    cfgs = [
        {
            'name': 'cfg_a_recall_balanced',
            'seed': 42,
            'lr': 8e-4,
            'weight_decay': 1.2e-4,
            'ce_weight': 0.45,
            'focal_weight': 0.25,
            'tversky_weight': 0.30,
            'tversky_alpha': 0.35,
            'tversky_beta': 0.65,
            'tversky_gamma': 1.4,
            'pos_weight_scale': 1.10,
            'severity_floor': 0.03,
            'severity_ceil': 0.95,
            'consistency_base': 0.04,
            'consistency_scale': 0.10,
        },
        {
            'name': 'cfg_b_safety_conservative',
            'seed': 123,
            'lr': 7e-4,
            'weight_decay': 1.5e-4,
            'ce_weight': 0.50,
            'focal_weight': 0.22,
            'tversky_weight': 0.28,
            'tversky_alpha': 0.40,
            'tversky_beta': 0.60,
            'tversky_gamma': 1.2,
            'pos_weight_scale': 1.00,
            'severity_floor': 0.02,
            'severity_ceil': 0.92,
            'consistency_base': 0.05,
            'consistency_scale': 0.08,
        },
        {
            'name': 'cfg_c_high_recall',
            'seed': 7,
            'lr': 9e-4,
            'weight_decay': 1.0e-4,
            'ce_weight': 0.40,
            'focal_weight': 0.24,
            'tversky_weight': 0.36,
            'tversky_alpha': 0.32,
            'tversky_beta': 0.68,
            'tversky_gamma': 1.5,
            'pos_weight_scale': 1.18,
            'severity_floor': 0.05,
            'severity_ceil': 0.98,
            'consistency_base': 0.03,
            'consistency_scale': 0.12,
        },
        {
            'name': 'cfg_d_regularized',
            'seed': 314,
            'lr': 6.5e-4,
            'weight_decay': 1.8e-4,
            'ce_weight': 0.52,
            'focal_weight': 0.22,
            'tversky_weight': 0.26,
            'tversky_alpha': 0.42,
            'tversky_beta': 0.58,
            'tversky_gamma': 1.1,
            'pos_weight_scale': 1.00,
            'severity_floor': 0.0,
            'severity_ceil': 0.90,
            'consistency_base': 0.06,
            'consistency_scale': 0.07,
        },
    ]

    jobs: list[TrainJob] = []
    for cfg in cfgs:
        out_dir = models_root / cfg['name']
        out_dir.mkdir(parents=True, exist_ok=True)
        cmd = [
            sys.executable, str(train_script),
            '--dataset', dataset,
            '--out-dir', str(out_dir),
            '--epochs', str(args.epochs),
            '--batch-size', str(args.train_batch),
            '--lr', str(cfg['lr']),
            '--weight-decay', str(cfg['weight_decay']),
            '--seed', str(cfg['seed']),
            '--ce-weight', str(cfg['ce_weight']),
            '--focal-weight', str(cfg['focal_weight']),
            '--tversky-weight', str(cfg['tversky_weight']),
            '--tversky-alpha', str(cfg['tversky_alpha']),
            '--tversky-beta', str(cfg['tversky_beta']),
            '--tversky-gamma', str(cfg['tversky_gamma']),
            '--pos-weight-scale', str(cfg['pos_weight_scale']),
            '--severity-floor', str(cfg['severity_floor']),
            '--severity-ceil', str(cfg['severity_ceil']),
            '--consistency-base', str(cfg['consistency_base']),
            '--consistency-scale', str(cfg['consistency_scale']),
            '--save-every', '40',
            '--amp',
        ]
        jobs.append(
            TrainJob(
                name=cfg['name'],
                out_dir=out_dir,
                cmd=cmd,
                log_path=root / 'logs' / f"{cfg['name']}_train.log",
            )
        )

    print('=== Stage 1: Parallel long training ===')
    train_results = spawn_parallel_train(jobs, max_parallel=max(1, args.max_parallel))

    # Filter successful jobs and existing checkpoints
    successful = []
    for item in train_results:
        if item['exit_code'] != 0:
            continue
        out_dir = Path(item['out_dir'])
        ckpt = out_dir / 'physics_guided_obstacle_best.pt'
        metric_json = out_dir / 'paper_long_training_results.json'
        if ckpt.exists() and metric_json.exists():
            successful.append({'name': item['name'], 'ckpt': ckpt, 'train_json': metric_json})
    if not successful:
        raise RuntimeError('No successful training jobs with checkpoints')

    print('=== Stage 2: static benchmark for each training config ===')
    ensure_world_running(args.ros_setup, args.ws_setup.replace('~', str(Path.home())))

    eval_records = []
    common_eval_extra = (
        "--goal-set=-95,30;20,-108;66,98;-38,102 "
        "--memory-decay-base 0.84 --memory-decay-wave 0.35 --occupancy-leak 0.45 "
        "--motion-forget-gain 0.65 --conflict-forget-gain 0.55 --obs-reliability-bias 0.18 "
        "--temporal-alpha 0.66 --temporal-decision-blend 0.55 "
        "--temporal-recall-boost 0.000 --density-recall-gain 0.000 "
        "--recall-rescue-threshold 0.82 --recall-density-min 0.72 --recall-z-min 1.60 --recall-conflict-max 0.24 "
        "--hysteresis-margin 0.06 --planner-unknown-cost-baseline 0.1 --planner-unknown-cost-fusion 4.5 "
        "--planner-occupied-cost 10.0 --planner-impassable-threshold 0.58"
    )
    for idx, rec in enumerate(successful):
        result_dir = root / f"eval_{rec['name']}"
        cmd = [
            sys.executable, str(static_bench_script),
            '--runs', str(args.eval_runs),
            '--duration', str(args.eval_duration),
            '--model', str(rec['ckpt']),
            '--result-dir', str(result_dir),
            '--sim-dropout-rate', '0.18',
            '--sim-noise-std', '0.08',
            '--sim-noise-z-std', '0.12',
            '--sim-seed-base', str(8200 + idx * 20),
            '--eval-extra', common_eval_extra,
        ]
        logp = root / 'logs' / f"{rec['name']}_eval.log"
        with open(logp, 'w', encoding='utf-8') as fp:
            fp.write(' '.join(cmd) + '\n\n')
            ret = subprocess.run(cmd, stdout=fp, stderr=subprocess.STDOUT, check=False, timeout=int(args.eval_duration * args.eval_runs + 180))
        summary_path = result_dir / 'itsc_summary.json'
        if ret.returncode != 0 or not summary_path.exists():
            print(f'[eval-fail] {rec["name"]} return={ret.returncode}')
            continue
        summary = load_json(summary_path)
        score = safety_priority_score(summary)
        eval_records.append({
            'name': rec['name'],
            'ckpt': str(rec['ckpt']),
            'train_json': str(rec['train_json']),
            'eval_summary': str(summary_path),
            'score': score,
        })
        print(f'[eval-ok] {rec["name"]} score={score:.6f}')

    if not eval_records:
        raise RuntimeError('All evaluations failed')

    eval_records.sort(key=lambda x: x['score'])
    best = eval_records[0]
    print(f'best_config={best["name"]} score={best["score"]:.6f}')

    print('=== Stage 3: final benchmark for best config ===')
    best_final_dir = root / f"final_{best['name']}"
    final_cmd = [
        sys.executable, str(static_bench_script),
        '--runs', str(args.final_runs),
        '--duration', str(args.final_duration),
        '--model', best['ckpt'],
        '--result-dir', str(best_final_dir),
        '--sim-dropout-rate', '0.18',
        '--sim-noise-std', '0.08',
        '--sim-noise-z-std', '0.12',
        '--sim-seed-base', '9000',
        '--eval-extra', common_eval_extra,
    ]
    with open(root / 'logs' / 'best_final_eval.log', 'w', encoding='utf-8') as fp:
        fp.write(' '.join(final_cmd) + '\n\n')
        subprocess.run(final_cmd, stdout=fp, stderr=subprocess.STDOUT, check=True, timeout=int(args.final_duration * args.final_runs + 220))
    final_summary_path = best_final_dir / 'itsc_summary.json'
    final_summary = load_json(final_summary_path)

    print('=== Stage 4: recent baseline training (PTv3-Tiny path) ===')
    baseline_out = root / 'recent_baselines_ptv3'
    baseline_out.mkdir(parents=True, exist_ok=True)
    baseline_cmd = [
        sys.executable, str(baseline_train_script),
        '--dataset', dataset,
        '--out-dir', str(baseline_out),
        '--epochs', '64',
        '--batch-size', '2048',
        '--lr', '8e-4',
        '--val-ratio', '0.2',
        '--seed', '2026',
        '--patch-size', '256',
    ]
    with open(root / 'logs' / 'recent_baseline_train.log', 'w', encoding='utf-8') as fp:
        fp.write(' '.join(baseline_cmd) + '\n\n')
        subprocess.run(baseline_cmd, stdout=fp, stderr=subprocess.STDOUT, check=True)
    baseline_metric = baseline_out / 'obstacle_training_results.json'

    suite_out = {
        'dataset': dataset,
        'train_epochs': args.epochs,
        'train_batch': args.train_batch,
        'parallel_jobs': args.max_parallel,
        'configs': cfgs,
        'train_results': train_results,
        'successful_jobs': successful,
        'eval_records_ranked': eval_records,
        'best_config': best,
        'best_final_summary': str(final_summary_path),
        'recent_baseline_results': str(baseline_metric),
        'timestamp': int(time.time()),
    }
    suite_json = root / 'topconf_static_suite_summary.json'
    suite_json.write_text(json.dumps(suite_out, indent=2), encoding='utf-8')
    print(f'Saved suite summary: {suite_json}')


if __name__ == '__main__':
    main()

