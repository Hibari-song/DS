#!/usr/bin/env python3
"""Large-scale static training/evaluation suite for MASS (1000-group ready)."""

from __future__ import annotations

import argparse
import csv
import json
import math
import random
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path


@dataclass
class TrainJob:
    name: str
    out_dir: Path
    log_path: Path
    cmd: list[str]


def run(cmd: list[str], check: bool = True, timeout: int | None = None):
    return subprocess.run(cmd, check=check, timeout=timeout)


def ensure_world_running(ros_setup: str, ws_setup: str):
    probe = f"source {ros_setup} && source {ws_setup} && ros2 topic list"
    out = subprocess.check_output(['bash', '-lc', probe], text=True)
    if '/wamv/sensors/lidars/lidar_wamv_sensor/points' in out:
        return

    launch = (
        f"source {ros_setup} && source {ws_setup} && "
        "setsid ros2 launch vrx_gz competition.launch.py "
        "world:=sydney_regatta_obstacles headless:=true "
        "> /tmp/vrx_static_1000_suite.log 2>&1 &"
    )
    subprocess.run(['bash', '-lc', launch], check=True)
    time.sleep(22)

    out = subprocess.check_output(['bash', '-lc', probe], text=True)
    if '/wamv/sensors/lidars/lidar_wamv_sensor/points' not in out:
        raise RuntimeError('VRX world failed to start; lidar topic missing')


def safety_priority_score(summary: dict) -> float:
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


def load_json(path: Path):
    return json.loads(path.read_text(encoding='utf-8'))


def save_json(path: Path, obj):
    path.write_text(json.dumps(obj, indent=2), encoding='utf-8')


def log_uniform(rng: random.Random, low: float, high: float) -> float:
    return math.exp(rng.uniform(math.log(low), math.log(high)))


def sample_cfg(rng: random.Random, idx: int, seed_base: int) -> dict:
    for _ in range(100):
        ce = rng.uniform(0.34, 0.58)
        focal = rng.uniform(0.16, 0.34)
        tversky = 1.0 - ce - focal
        if 0.12 <= tversky <= 0.42:
            break
    else:
        ce, focal, tversky = 0.46, 0.24, 0.30

    alpha = rng.uniform(0.30, 0.44)
    beta = 1.0 - alpha
    floor = rng.uniform(0.0, 0.08)
    ceil = rng.uniform(0.88, 1.0)
    if ceil < floor + 0.72:
        ceil = min(1.0, floor + 0.72)

    return {
        'name': f'g{idx:04d}',
        'seed': seed_base + idx,
        'lr': log_uniform(rng, 4.0e-4, 1.2e-3),
        'weight_decay': log_uniform(rng, 6.0e-5, 3.0e-4),
        'ce_weight': ce,
        'focal_weight': focal,
        'tversky_weight': tversky,
        'tversky_alpha': alpha,
        'tversky_beta': beta,
        'tversky_gamma': rng.uniform(1.0, 1.8),
        'pos_weight_scale': rng.uniform(0.95, 1.25),
        'severity_floor': floor,
        'severity_ceil': ceil,
        'consistency_base': rng.uniform(0.02, 0.08),
        'consistency_scale': rng.uniform(0.05, 0.14),
    }


def maybe_build_cfgs(cfg_path: Path, num_groups: int, seed: int):
    if cfg_path.exists():
        cfgs = load_json(cfg_path)
        if len(cfgs) != num_groups:
            raise RuntimeError(f'Config count mismatch: expected={num_groups}, got={len(cfgs)}')
        return cfgs

    rng = random.Random(seed)
    cfgs = [sample_cfg(rng, i + 1, seed_base=seed * 10) for i in range(num_groups)]
    save_json(cfg_path, cfgs)
    return cfgs


def spawn_parallel_train(jobs: list[TrainJob], max_parallel: int):
    queue = jobs[:]
    running: list[tuple[TrainJob, subprocess.Popen, object]] = []
    done = []

    while queue or running:
        while queue and len(running) < max_parallel:
            job = queue.pop(0)
            job.log_path.parent.mkdir(parents=True, exist_ok=True)
            with open(job.log_path, 'w', encoding='utf-8') as f:
                f.write(' '.join(job.cmd) + '\n\n')
            fp = open(job.log_path, 'a', encoding='utf-8')
            p = subprocess.Popen(job.cmd, stdout=fp, stderr=subprocess.STDOUT)
            running.append((job, p, fp))
            print(f'[train-start] {job.name} pid={p.pid}')

        time.sleep(1.5)
        keep = []
        for job, p, fp in running:
            ret = p.poll()
            if ret is None:
                keep.append((job, p, fp))
                continue
            fp.flush()
            fp.close()
            print(f'[train-done] {job.name} exit={ret}')
            done.append({'name': job.name, 'exit_code': int(ret), 'out_dir': str(job.out_dir), 'log': str(job.log_path)})
        running = keep

    return done


def collect_training_rows(cfgs: list[dict], models_root: Path):
    rows = []
    for cfg in cfgs:
        out_dir = models_root / cfg['name']
        metric_path = out_dir / 'paper_long_training_results.json'
        best_ckpt = out_dir / 'physics_guided_obstacle_best.pt'
        if not metric_path.exists() or not best_ckpt.exists():
            continue
        mj = load_json(metric_path)
        m = mj['metrics']['paper_long_physics_guided']
        b = mj['metrics']['z_threshold_baseline']
        rows.append({
            'name': cfg['name'],
            'seed': cfg['seed'],
            'accuracy': float(m['accuracy']),
            'precision': float(m['precision']),
            'recall': float(m['recall']),
            'f1': float(m['f1']),
            'f2': float(m['f2']),
            'baseline_accuracy': float(b['accuracy']),
            'baseline_f1': float(b['f1']),
            'checkpoint': str(best_ckpt),
            'train_json': str(metric_path),
            'config': cfg,
        })
    rows.sort(key=lambda x: (-x['f2'], -x['f1'], -x['accuracy'], x['name']))
    return rows


def write_csv(path: Path, rows: list[dict]):
    if not rows:
        path.write_text('', encoding='utf-8')
        return
    fields = [k for k in rows[0].keys() if k != 'config']
    with path.open('w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in rows:
            row = dict(r)
            row.pop('config', None)
            w.writerow(row)


def parse_args():
    ap = argparse.ArgumentParser(description='1000-group static MASS suite')
    ap.add_argument('--dataset', default='~/vrx_ws/src/mass_perception/data/obstacle_dataset_dynamic_dense.npz')
    ap.add_argument('--suite-dir', default='~/vrx_ws/src/mass_perception/results/topconf_static_1000_suite')
    ap.add_argument('--models-dir', default='~/vrx_ws/src/mass_perception/models_topconf_static_1000_suite')
    ap.add_argument('--num-groups', type=int, default=1000)
    ap.add_argument('--epochs', type=int, default=96)
    ap.add_argument('--batch-size', type=int, default=1536)
    ap.add_argument('--max-parallel', type=int, default=2)
    ap.add_argument('--max-groups-this-run', type=int, default=0, help='0 means no limit')
    ap.add_argument('--topk-eval', type=int, default=30)
    ap.add_argument('--eval-runs', type=int, default=2)
    ap.add_argument('--eval-duration', type=float, default=35.0)
    ap.add_argument('--final-runs', type=int, default=3)
    ap.add_argument('--final-duration', type=float, default=40.0)
    ap.add_argument('--seed', type=int, default=2026)
    ap.add_argument('--ros-setup', default='/opt/ros/humble/setup.bash')
    ap.add_argument('--ws-setup', default='~/vrx_ws/install/setup.bash')
    ap.add_argument('--skip-training', action='store_true')
    ap.add_argument(
        '--eval-extra',
        default=(
            "--goal-set=-95,30;20,-108;66,98;-38,102 "
            "--memory-decay-base 0.84 --memory-decay-wave 0.35 --occupancy-leak 0.45 "
            "--motion-forget-gain 0.65 --conflict-forget-gain 0.55 --obs-reliability-bias 0.18 "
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
    suite_dir = Path(args.suite_dir).expanduser()
    models_dir = Path(args.models_dir).expanduser()
    suite_dir.mkdir(parents=True, exist_ok=True)
    models_dir.mkdir(parents=True, exist_ok=True)
    (suite_dir / 'logs').mkdir(parents=True, exist_ok=True)

    script_dir = Path(__file__).resolve().parent
    train_script = script_dir / 'train_physics_guided_obstacle_paper_long.py'
    bench_script = script_dir / 'run_itsc_static_benchmark.py'
    dataset = str(Path(args.dataset).expanduser())

    cfg_path = suite_dir / 'configs_1000_groups.json'
    cfgs = maybe_build_cfgs(cfg_path, args.num_groups, args.seed)
    print(f'configs={len(cfgs)}, config_file={cfg_path}')

    train_records = []
    if not args.skip_training:
        jobs: list[TrainJob] = []
        for cfg in cfgs:
            out_dir = models_dir / cfg['name']
            out_dir.mkdir(parents=True, exist_ok=True)
            metric_path = out_dir / 'paper_long_training_results.json'
            ckpt = out_dir / 'physics_guided_obstacle_best.pt'
            if metric_path.exists() and ckpt.exists():
                train_records.append({'name': cfg['name'], 'exit_code': 0, 'out_dir': str(out_dir), 'log': str(suite_dir / 'logs' / f"{cfg['name']}_train.log"), 'skipped': True})
                continue

            cmd = [
                sys.executable, str(train_script),
                '--dataset', dataset,
                '--out-dir', str(out_dir),
                '--epochs', str(args.epochs),
                '--batch-size', str(args.batch_size),
                '--lr', f"{cfg['lr']:.12g}",
                '--weight-decay', f"{cfg['weight_decay']:.12g}",
                '--seed', str(cfg['seed']),
                '--ce-weight', f"{cfg['ce_weight']:.12g}",
                '--focal-weight', f"{cfg['focal_weight']:.12g}",
                '--tversky-weight', f"{cfg['tversky_weight']:.12g}",
                '--tversky-alpha', f"{cfg['tversky_alpha']:.12g}",
                '--tversky-beta', f"{cfg['tversky_beta']:.12g}",
                '--tversky-gamma', f"{cfg['tversky_gamma']:.12g}",
                '--pos-weight-scale', f"{cfg['pos_weight_scale']:.12g}",
                '--severity-floor', f"{cfg['severity_floor']:.12g}",
                '--severity-ceil', f"{cfg['severity_ceil']:.12g}",
                '--consistency-base', f"{cfg['consistency_base']:.12g}",
                '--consistency-scale', f"{cfg['consistency_scale']:.12g}",
                '--save-every', str(max(20, args.epochs // 4)),
                '--amp',
            ]
            jobs.append(TrainJob(
                name=cfg['name'],
                out_dir=out_dir,
                log_path=suite_dir / 'logs' / f"{cfg['name']}_train.log",
                cmd=cmd,
            ))

        if args.max_groups_this_run > 0:
            jobs = jobs[:args.max_groups_this_run]
            print(f'limited_training_jobs={len(jobs)} (max_groups_this_run)')

        print(f'=== Stage 1: train groups ({len(jobs)} new jobs) ===')
        if jobs:
            train_records.extend(spawn_parallel_train(jobs, max_parallel=max(1, args.max_parallel)))
    else:
        print('=== Stage 1 skipped ===')

    train_rows = collect_training_rows(cfgs, models_dir)
    save_json(suite_dir / 'training_ranked.json', train_rows)
    write_csv(suite_dir / 'training_ranked.csv', train_rows)
    print(f'training_results={len(train_rows)} saved_to={suite_dir / "training_ranked.json"}')
    if not train_rows:
        raise RuntimeError('No successful trained groups found')

    ensure_world_running(args.ros_setup, args.ws_setup.replace('~', str(Path.home())))

    topk = min(args.topk_eval, len(train_rows))
    candidates = train_rows[:topk]
    print(f'=== Stage 2: evaluate top-{topk} by training F2 ===')

    eval_records = []
    for i, row in enumerate(candidates, start=1):
        name = row['name']
        result_dir = suite_dir / f'eval_{name}'
        summary_path = result_dir / 'itsc_summary.json'
        log_path = suite_dir / 'logs' / f'{name}_eval.log'
        if not summary_path.exists():
            cmd = [
                sys.executable, str(bench_script),
                '--runs', str(args.eval_runs),
                '--duration', str(args.eval_duration),
                '--model', row['checkpoint'],
                '--result-dir', str(result_dir),
                '--sim-dropout-rate', '0.18',
                '--sim-noise-std', '0.08',
                '--sim-noise-z-std', '0.12',
                '--sim-seed-base', str(12000 + i * 30),
                '--eval-extra', args.eval_extra,
            ]
            with open(log_path, 'w', encoding='utf-8') as fp:
                fp.write(' '.join(cmd) + '\n\n')
                ret = subprocess.run(
                    cmd,
                    stdout=fp,
                    stderr=subprocess.STDOUT,
                    check=False,
                    timeout=int(args.eval_duration * args.eval_runs + 220),
                )
            if ret.returncode != 0 or not summary_path.exists():
                print(f'[eval-fail] {name} rc={ret.returncode}')
                continue

        sj = load_json(summary_path)
        score = safety_priority_score(sj)
        eval_records.append({
            'name': name,
            'score': score,
            'checkpoint': row['checkpoint'],
            'eval_summary': str(summary_path),
            'training_f2': row['f2'],
            'training_f1': row['f1'],
            'training_acc': row['accuracy'],
        })
        print(f'[eval-ok] {name} ({len(eval_records)}/{topk}) score={score:.6f}')

    if not eval_records:
        raise RuntimeError('All top-k evaluations failed')
    eval_records.sort(key=lambda x: x['score'])
    best = eval_records[0]
    print(f'best_group={best["name"]} score={best["score"]:.6f}')

    print('=== Stage 3: final benchmark for best group ===')
    final_dir = suite_dir / f'final_{best["name"]}'
    final_summary_path = final_dir / 'itsc_summary.json'
    if not final_summary_path.exists():
        final_cmd = [
            sys.executable, str(bench_script),
            '--runs', str(args.final_runs),
            '--duration', str(args.final_duration),
            '--model', best['checkpoint'],
            '--result-dir', str(final_dir),
            '--sim-dropout-rate', '0.18',
            '--sim-noise-std', '0.08',
            '--sim-noise-z-std', '0.12',
            '--sim-seed-base', '18000',
            '--eval-extra', args.eval_extra,
        ]
        with open(suite_dir / 'logs' / 'best_final_eval.log', 'w', encoding='utf-8') as fp:
            fp.write(' '.join(final_cmd) + '\n\n')
            subprocess.run(
                final_cmd,
                stdout=fp,
                stderr=subprocess.STDOUT,
                check=True,
                timeout=int(args.final_duration * args.final_runs + 260),
            )

    final_summary = load_json(final_summary_path)
    out = {
        'dataset': dataset,
        'num_groups': args.num_groups,
        'epochs_per_group': args.epochs,
        'batch_size': args.batch_size,
        'max_parallel': args.max_parallel,
        'topk_eval': topk,
        'config_file': str(cfg_path),
        'train_records': train_records,
        'trained_group_count': len(train_rows),
        'training_ranked_json': str(suite_dir / 'training_ranked.json'),
        'eval_records_ranked': eval_records,
        'best_group': best,
        'best_final_summary': str(final_summary_path),
        'timestamp': int(time.time()),
        'final_metrics_snapshot': final_summary['summary']['adaptive_fusion'],
    }
    summary_path = suite_dir / 'static_1000_groups_suite_summary.json'
    save_json(summary_path, out)
    print(f'Saved suite summary: {summary_path}')


if __name__ == '__main__':
    main()
