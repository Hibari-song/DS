#!/usr/bin/env python3
"""Run multi-trial dynamic benchmark in ITSC-style reporting format."""

import argparse
import json
import statistics
import subprocess
import time
from pathlib import Path


def metric_pack(m):
    miss = 1.0 - float(m['recall'])
    return {
        'misclassification_rate': float(m['misclassification_rate']),
        'false_alarm_rate': float(m['false_alarm_rate']),
        'miss_rate': miss,
        'precision': float(m['precision']),
        'recall': float(m['recall']),
    }


def mean_std(vals):
    if len(vals) == 1:
        return float(vals[0]), 0.0
    return float(statistics.mean(vals)), float(statistics.stdev(vals))


def summarize(results):
    out = {}
    for method in ['baseline', 'adaptive_fusion']:
        mp = [metric_pack(r[method]) for r in results]
        keys = mp[0].keys()
        out[method] = {}
        for k in keys:
            arr = [x[k] for x in mp]
            mu, sd = mean_std(arr)
            out[method][k] = {'mean': mu, 'std': sd}

    # Relative improvement: lower-is-better metrics.
    for k in ['misclassification_rate', 'false_alarm_rate', 'miss_rate']:
        b = out['baseline'][k]['mean']
        f = out['adaptive_fusion'][k]['mean']
        rel = (b - f) / max(1e-9, b)
        out.setdefault('improvement', {})[k] = rel

    return out


def run_cmd(cmd, timeout=None):
    return subprocess.run(cmd, check=False, timeout=timeout)


def main():
    ap = argparse.ArgumentParser(description='ITSC-style dynamic benchmark runner')
    ap.add_argument('--runs', type=int, default=3)
    ap.add_argument('--duration', type=float, default=50.0)
    ap.add_argument('--occ-threshold', type=float, default=0.75)
    ap.add_argument('--fusion-threshold-bias', type=float, default=0.02)
    ap.add_argument('--world-name', default='sydney_regatta_dynamic_dense')
    ap.add_argument('--model', default='~/vrx_ws/src/mass_perception/models/pointnet_lite_obstacle.pt')
    ap.add_argument('--result-dir', default='~/vrx_ws/src/mass_perception/results/itsc_dynamic')
    ap.add_argument('--seed-base', type=int, default=100)
    ap.add_argument('--sim-dropout-rate', type=float, default=0.0)
    ap.add_argument('--sim-noise-std', type=float, default=0.0)
    ap.add_argument('--sim-noise-z-std', type=float, default=0.0)
    ap.add_argument('--sim-seed-base', type=int, default=1200)
    ap.add_argument('--eval-extra', default='', help='extra args forwarded to adaptive_evidence_grid_eval.py')
    args = ap.parse_args()

    model = str(Path(args.model).expanduser())
    result_dir = Path(args.result_dir).expanduser()
    result_dir.mkdir(parents=True, exist_ok=True)

    eval_script = Path(__file__).parent / 'adaptive_evidence_grid_eval.py'
    ctrl_script = Path(__file__).parent / 'dynamic_target_controller.py'

    all_results = []

    for i in range(args.runs):
        seed = args.seed_base + i
        run_json = result_dir / f'run_{i+1:02d}.json'

        ctrl_cmd = [
            'python3', str(ctrl_script),
            '--world-name', args.world_name,
            '--seed', str(seed),
            '--rate-hz', '1.8',
            '--truth-topic', '/mass/dynamic_obstacles_world',
        ]
        ctrl_proc = subprocess.Popen(ctrl_cmd)
        time.sleep(2.0)

        eval_cmd = [
            'python3', str(eval_script),
            '--duration', str(args.duration),
            '--model', model,
            '--occ-threshold', str(args.occ_threshold),
            '--fusion-threshold-bias', str(args.fusion_threshold_bias),
            '--sim-dropout-rate', str(args.sim_dropout_rate),
            '--sim-noise-std', str(args.sim_noise_std),
            '--sim-noise-z-std', str(args.sim_noise_z_std),
            '--sim-seed', str(args.sim_seed_base + i),
            '--min-points-per-cell', '1',
            '--grid-range', '120',
            '--grid-resolution', '4',
            '--eval-range-min', '5',
            '--dynamic-truth-topic', '/mass/dynamic_obstacles_world',
            '--json-out', str(run_json),
        ]
        if args.eval_extra.strip():
            eval_cmd.extend(args.eval_extra.strip().split())

        print(f'[RUN {i+1}/{args.runs}] seed={seed}')
        try:
            run_cmd(eval_cmd, timeout=int(args.duration + 40))
        finally:
            ctrl_proc.terminate()
            try:
                ctrl_proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                ctrl_proc.kill()

        if not run_json.exists():
            raise RuntimeError(f'missing result file: {run_json}')
        all_results.append(json.loads(run_json.read_text(encoding='utf-8')))

    summary = summarize(all_results)
    out = {
        'protocol': {
            'style': 'ITSC-like multi-trial dynamic benchmark',
            'runs': args.runs,
            'duration_sec': args.duration,
            'occ_threshold': args.occ_threshold,
            'world_name': args.world_name,
            'model': model,
        },
        'per_run_files': [str(result_dir / f'run_{i+1:02d}.json') for i in range(args.runs)],
        'summary': summary,
    }

    out_json = result_dir / 'itsc_summary.json'
    out_json.write_text(json.dumps(out, indent=2), encoding='utf-8')

    b = summary['baseline']
    f = summary['adaptive_fusion']
    imp = summary['improvement']
    print('\n=== ITSC Dynamic Benchmark Summary ===')
    print(
        f"Baseline: mis={b['misclassification_rate']['mean']:.4f}±{b['misclassification_rate']['std']:.4f}, "
        f"FAR={b['false_alarm_rate']['mean']:.4f}±{b['false_alarm_rate']['std']:.4f}, "
        f"miss={b['miss_rate']['mean']:.4f}±{b['miss_rate']['std']:.4f}"
    )
    print(
        f"Fusion:   mis={f['misclassification_rate']['mean']:.4f}±{f['misclassification_rate']['std']:.4f}, "
        f"FAR={f['false_alarm_rate']['mean']:.4f}±{f['false_alarm_rate']['std']:.4f}, "
        f"miss={f['miss_rate']['mean']:.4f}±{f['miss_rate']['std']:.4f}"
    )
    print(
        f"Improvement: mis={imp['misclassification_rate']*100:.2f}%, "
        f"FAR={imp['false_alarm_rate']*100:.2f}%, miss={imp['miss_rate']*100:.2f}%"
    )
    print(f"Saved summary: {out_json}")


if __name__ == '__main__':
    main()
