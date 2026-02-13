#!/usr/bin/env python3
"""Run multi-seed paper-grade long training and optional ITSC benchmarking."""

import argparse
import csv
import json
import statistics
import subprocess
from pathlib import Path


def parse_seeds(seed_text: str):
    seeds = []
    for s in seed_text.split(','):
        s = s.strip()
        if not s:
            continue
        seeds.append(int(s))
    if not seeds:
        raise ValueError('empty seed list')
    return seeds


def run_cmd(cmd):
    print('[CMD]', ' '.join(cmd))
    return subprocess.run(cmd, check=False)


def mean_std(values):
    if not values:
        return 0.0, 0.0
    if len(values) == 1:
        return float(values[0]), 0.0
    return float(statistics.mean(values)), float(statistics.stdev(values))


def parse_args():
    ap = argparse.ArgumentParser(description='Paper long-training suite')
    ap.add_argument('--dataset', default='~/vrx_ws/src/mass_perception/data/obstacle_dataset_dynamic_dense.npz')
    ap.add_argument('--out-root', default='~/vrx_ws/src/mass_perception/models_physics_paper_suite')
    ap.add_argument('--result-root', default='~/vrx_ws/src/mass_perception/results/itsc_paper_suite')
    ap.add_argument('--seeds', default='42,3407,2025')
    ap.add_argument('--epochs', type=int, default=1200)
    ap.add_argument('--batch-size', type=int, default=768)
    ap.add_argument('--lr', type=float, default=8e-4)
    ap.add_argument('--weight-decay', type=float, default=1.2e-4)
    ap.add_argument('--save-every', type=int, default=50)
    ap.add_argument('--amp', action='store_true')
    ap.add_argument('--run-itsc', action='store_true')
    ap.add_argument('--itsc-runs', type=int, default=3)
    ap.add_argument('--itsc-duration', type=float, default=50.0)
    ap.add_argument('--itsc-occ-threshold', type=float, default=0.75)
    ap.add_argument('--itsc-fusion-bias', type=float, default=0.04)
    ap.add_argument('--itsc-world-name', default='sydney_regatta_dynamic_dense')
    ap.add_argument('--itsc-sim-dropout', type=float, default=0.25)
    ap.add_argument('--itsc-sim-noise-xy', type=float, default=0.05)
    ap.add_argument('--itsc-sim-noise-z', type=float, default=0.12)
    return ap.parse_args()


def main():
    args = parse_args()
    seeds = parse_seeds(args.seeds)

    script_dir = Path(__file__).resolve().parent
    train_script = script_dir / 'train_physics_guided_obstacle_paper_long.py'
    itsc_script = script_dir / 'run_itsc_dynamic_benchmark.py'

    dataset = str(Path(args.dataset).expanduser())
    out_root = Path(args.out_root).expanduser()
    out_root.mkdir(parents=True, exist_ok=True)
    result_root = Path(args.result_root).expanduser()
    result_root.mkdir(parents=True, exist_ok=True)

    rows = []
    for i, seed in enumerate(seeds, start=1):
        print(f'\n=== Seed {seed} ({i}/{len(seeds)}) ===')
        out_dir = out_root / f'seed_{seed}'
        out_dir.mkdir(parents=True, exist_ok=True)

        train_cmd = [
            'python3', str(train_script),
            '--dataset', dataset,
            '--out-dir', str(out_dir),
            '--epochs', str(args.epochs),
            '--batch-size', str(args.batch_size),
            '--lr', str(args.lr),
            '--weight-decay', str(args.weight_decay),
            '--save-every', str(args.save_every),
            '--seed', str(seed),
        ]
        if args.amp:
            train_cmd.append('--amp')

        rc = run_cmd(train_cmd)
        if rc.returncode != 0:
            raise RuntimeError(f'training failed for seed={seed}')

        train_json = out_dir / 'paper_long_training_results.json'
        if not train_json.exists():
            raise RuntimeError(f'missing training results: {train_json}')
        tj = json.loads(train_json.read_text(encoding='utf-8'))

        row = {
            'seed': seed,
            'train_accuracy': float(tj['metrics']['paper_long_physics_guided']['accuracy']),
            'train_f1': float(tj['metrics']['paper_long_physics_guided']['f1']),
            'baseline_accuracy': float(tj['metrics']['z_threshold_baseline']['accuracy']),
            'baseline_f1': float(tj['metrics']['z_threshold_baseline']['f1']),
            'checkpoint': str(out_dir / 'physics_guided_obstacle_paper_long.pt'),
        }

        if args.run_itsc:
            bench_dir = result_root / f'seed_{seed}'
            bench_dir.mkdir(parents=True, exist_ok=True)
            bench_cmd = [
                'python3', str(itsc_script),
                '--runs', str(args.itsc_runs),
                '--duration', str(args.itsc_duration),
                '--occ-threshold', str(args.itsc_occ_threshold),
                '--fusion-threshold-bias', str(args.itsc_fusion_bias),
                '--world-name', args.itsc_world_name,
                '--model', str(out_dir / 'physics_guided_obstacle_paper_long.pt'),
                '--sim-dropout-rate', str(args.itsc_sim_dropout),
                '--sim-noise-std', str(args.itsc_sim_noise_xy),
                '--sim-noise-z-std', str(args.itsc_sim_noise_z),
                '--result-dir', str(bench_dir),
                '--seed-base', str(100 + 10 * i),
                '--sim-seed-base', str(1200 + 100 * i),
            ]
            rc = run_cmd(bench_cmd)
            if rc.returncode != 0:
                raise RuntimeError(f'ITSC benchmark failed for seed={seed}')
            sj = json.loads((bench_dir / 'itsc_summary.json').read_text(encoding='utf-8'))
            row['itsc_baseline_mis'] = float(sj['summary']['baseline']['misclassification_rate']['mean'])
            row['itsc_fusion_mis'] = float(sj['summary']['adaptive_fusion']['misclassification_rate']['mean'])
            row['itsc_baseline_far'] = float(sj['summary']['baseline']['false_alarm_rate']['mean'])
            row['itsc_fusion_far'] = float(sj['summary']['adaptive_fusion']['false_alarm_rate']['mean'])
            row['itsc_baseline_miss'] = float(sj['summary']['baseline']['miss_rate']['mean'])
            row['itsc_fusion_miss'] = float(sj['summary']['adaptive_fusion']['miss_rate']['mean'])

        rows.append(row)
        print(
            f"seed={seed} train_acc={row['train_accuracy']:.4f} train_f1={row['train_f1']:.4f} "
            f"(baseline_acc={row['baseline_accuracy']:.4f}, baseline_f1={row['baseline_f1']:.4f})"
        )

    acc_mu, acc_sd = mean_std([r['train_accuracy'] for r in rows])
    f1_mu, f1_sd = mean_std([r['train_f1'] for r in rows])

    summary = {
        'config': {
            'seeds': seeds,
            'dataset': dataset,
            'epochs': args.epochs,
            'batch_size': args.batch_size,
            'lr': args.lr,
            'weight_decay': args.weight_decay,
            'save_every': args.save_every,
            'amp': bool(args.amp),
            'run_itsc': bool(args.run_itsc),
        },
        'train_aggregate': {
            'accuracy_mean': acc_mu,
            'accuracy_std': acc_sd,
            'f1_mean': f1_mu,
            'f1_std': f1_sd,
        },
        'per_seed': rows,
    }

    if rows and args.run_itsc:
        mis_imp = []
        far_imp = []
        miss_imp = []
        for r in rows:
            b_mis = r['itsc_baseline_mis']
            f_mis = r['itsc_fusion_mis']
            b_far = r['itsc_baseline_far']
            f_far = r['itsc_fusion_far']
            b_miss = r['itsc_baseline_miss']
            f_miss = r['itsc_fusion_miss']
            mis_imp.append((b_mis - f_mis) / max(1e-9, b_mis))
            far_imp.append((b_far - f_far) / max(1e-9, b_far))
            miss_imp.append((b_miss - f_miss) / max(1e-9, b_miss))
        summary['itsc_aggregate'] = {
            'mis_improve_mean': mean_std(mis_imp)[0],
            'mis_improve_std': mean_std(mis_imp)[1],
            'far_improve_mean': mean_std(far_imp)[0],
            'far_improve_std': mean_std(far_imp)[1],
            'miss_improve_mean': mean_std(miss_imp)[0],
            'miss_improve_std': mean_std(miss_imp)[1],
        }

    out_json = out_root / 'paper_long_suite_summary.json'
    out_csv = out_root / 'paper_long_suite_summary.csv'
    out_json.write_text(json.dumps(summary, indent=2), encoding='utf-8')

    fields = []
    for r in rows:
        for k in r.keys():
            if k not in fields:
                fields.append(k)
    with out_csv.open('w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)

    print('\n=== Paper Long Suite Done ===')
    print(f'Saved summary json: {out_json}')
    print(f'Saved summary csv:  {out_csv}')


if __name__ == '__main__':
    main()
