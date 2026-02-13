#!/usr/bin/env python3
"""Run static-scene benchmark with path-safety metrics in ITSC-style reporting."""

import argparse
import json
import statistics
import subprocess
from pathlib import Path


def mean_std(vals):
    if len(vals) == 1:
        return float(vals[0]), 0.0
    return float(statistics.mean(vals)), float(statistics.stdev(vals))


def metric_pack(m):
    miss = 1.0 - float(m['recall'])
    return {
        'misclassification_rate': float(m['misclassification_rate']),
        'false_alarm_rate': float(m['false_alarm_rate']),
        'miss_rate': miss,
        'precision': float(m['precision']),
        'recall': float(m['recall']),
    }


def rel_improvement(base, method, lower_better=True, eps=1e-6):
    b = float(base)
    f = float(method)
    if abs(b) < eps:
        return 0.0
    if lower_better:
        return (b - f) / b
    return (f - b) / b


def summarize(results):
    out = {}
    metric_methods = []
    for k, v in results[0].items():
        if isinstance(v, dict) and 'misclassification_rate' in v and 'false_alarm_rate' in v and 'recall' in v:
            metric_methods.append(k)
    if 'baseline' not in metric_methods:
        raise RuntimeError('baseline metrics not found in result json')

    for method in metric_methods:
        cls = [metric_pack(r[method]) for r in results]
        out[method] = {}
        for k in cls[0].keys():
            arr = [x[k] for x in cls]
            mu, sd = mean_std(arr)
            out[method][k] = {'mean': mu, 'std': sd}

    if 'adaptive_fusion' in out:
        for k in ['misclassification_rate', 'false_alarm_rate', 'miss_rate']:
            b = out['baseline'][k]['mean']
            f = out['adaptive_fusion'][k]['mean']
            out.setdefault('improvement', {})[k] = rel_improvement(b, f, lower_better=True)

    if all('path_safety' in r for r in results):
        out['path_safety'] = {}
        path_methods = list(results[0]['path_safety'].keys())
        for method in path_methods:
            ps = [r['path_safety'][method] for r in results]
            out['path_safety'][method] = {}
            keys = ps[0].keys()
            for k in keys:
                arr = [float(x[k]) for x in ps]
                mu, sd = mean_std(arr)
                out['path_safety'][method][k] = {'mean': mu, 'std': sd}

        if 'adaptive_fusion' in out['path_safety']:
            # lower-is-better metrics
            for k in ['unsafe_path_rate', 'collision_rate', 'mean_path_risk']:
                b = out['path_safety']['baseline'][k]['mean']
                f = out['path_safety']['adaptive_fusion'][k]['mean']
                out.setdefault('path_improvement', {})[k] = rel_improvement(b, f, lower_better=True)
            # higher-is-better metrics
            for k in ['path_found_rate', 'mean_clearance_m']:
                b = out['path_safety']['baseline'][k]['mean']
                f = out['path_safety']['adaptive_fusion'][k]['mean']
                out.setdefault('path_improvement', {})[k] = rel_improvement(b, f, lower_better=False)

    return out


def main():
    ap = argparse.ArgumentParser(description='ITSC-style static benchmark runner')
    ap.add_argument('--runs', type=int, default=3)
    ap.add_argument('--duration', type=float, default=60.0)
    ap.add_argument('--model', default='~/vrx_ws/src/mass_perception/models/pointnet_lite_obstacle.pt')
    ap.add_argument('--result-dir', default='~/vrx_ws/src/mass_perception/results/itsc_static')
    ap.add_argument('--occ-threshold', type=float, default=0.75)
    ap.add_argument('--fusion-threshold-bias', type=float, default=0.02)
    ap.add_argument('--sim-dropout-rate', type=float, default=0.0)
    ap.add_argument('--sim-noise-std', type=float, default=0.0)
    ap.add_argument('--sim-noise-z-std', type=float, default=0.0)
    ap.add_argument('--sim-seed-base', type=int, default=5000)
    ap.add_argument('--eval-extra', default='', help='extra args forwarded to adaptive_evidence_grid_eval.py')
    args = ap.parse_args()

    model = str(Path(args.model).expanduser())
    result_dir = Path(args.result_dir).expanduser()
    result_dir.mkdir(parents=True, exist_ok=True)

    eval_script = Path(__file__).parent / 'adaptive_evidence_grid_eval.py'
    all_results = []

    for i in range(args.runs):
        run_json = result_dir / f'run_{i+1:02d}.json'
        cmd = [
            'python3', str(eval_script),
            '--duration', str(args.duration),
            '--model', model,
            '--occ-threshold', str(args.occ_threshold),
            '--fusion-threshold-bias', str(args.fusion_threshold_bias),
            '--dynamic-truth-topic', '',
            '--evaluate-path-safety',
            '--sim-dropout-rate', str(args.sim_dropout_rate),
            '--sim-noise-std', str(args.sim_noise_std),
            '--sim-noise-z-std', str(args.sim_noise_z_std),
            '--sim-seed', str(args.sim_seed_base + i),
            '--min-points-per-cell', '1',
            '--grid-range', '120',
            '--grid-resolution', '4',
            '--eval-range-min', '5',
            '--json-out', str(run_json),
        ]
        if args.eval_extra.strip():
            cmd.extend(args.eval_extra.strip().split())

        print(f'[RUN {i+1}/{args.runs}] sim_seed={args.sim_seed_base + i}')
        subprocess.run(cmd, check=False, timeout=int(args.duration + 40))
        if not run_json.exists():
            raise RuntimeError(f'missing result file: {run_json}')
        all_results.append(json.loads(run_json.read_text(encoding='utf-8')))

    summary = summarize(all_results)
    out = {
        'protocol': {
            'style': 'ITSC-like static benchmark with path safety',
            'runs': args.runs,
            'duration_sec': args.duration,
            'occ_threshold': args.occ_threshold,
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
    print('\n=== ITSC Static Benchmark Summary ===')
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
    if 'camera_only' in summary:
        c = summary['camera_only']
        print(
            f"Camera-only:  mis={c['misclassification_rate']['mean']:.4f}±{c['misclassification_rate']['std']:.4f}, "
            f"FAR={c['false_alarm_rate']['mean']:.4f}±{c['false_alarm_rate']['std']:.4f}, "
            f"miss={c['miss_rate']['mean']:.4f}±{c['miss_rate']['std']:.4f}"
        )
    if 'other_sensor_only' in summary:
        o = summary['other_sensor_only']
        print(
            f"Other-only:   mis={o['misclassification_rate']['mean']:.4f}±{o['misclassification_rate']['std']:.4f}, "
            f"FAR={o['false_alarm_rate']['mean']:.4f}±{o['false_alarm_rate']['std']:.4f}, "
            f"miss={o['miss_rate']['mean']:.4f}±{o['miss_rate']['std']:.4f}"
        )

    if 'path_safety' in summary:
        pb = summary['path_safety']['baseline']
        pf = summary['path_safety']['adaptive_fusion']
        pi = summary.get('path_improvement', {})
        print(
            f"Path baseline: col={pb['collision_rate']['mean']:.4f}, unsafe={pb['unsafe_path_rate']['mean']:.4f}, "
            f"clear={pb['mean_clearance_m']['mean']:.2f}m, risk={pb['mean_path_risk']['mean']:.4f}"
        )
        print(
            f"Path fusion:   col={pf['collision_rate']['mean']:.4f}, unsafe={pf['unsafe_path_rate']['mean']:.4f}, "
            f"clear={pf['mean_clearance_m']['mean']:.2f}m, risk={pf['mean_path_risk']['mean']:.4f}"
        )
        print(
            f"Path improvement: col={pi.get('collision_rate', 0.0)*100:.2f}%, "
            f"unsafe={pi.get('unsafe_path_rate', 0.0)*100:.2f}%, "
            f"clear={pi.get('mean_clearance_m', 0.0)*100:.2f}%, "
            f"risk={pi.get('mean_path_risk', 0.0)*100:.2f}%"
        )
        if 'camera_only' in summary['path_safety']:
            pc = summary['path_safety']['camera_only']
            print(
                f"Path camera:   col={pc['collision_rate']['mean']:.4f}, unsafe={pc['unsafe_path_rate']['mean']:.4f}, "
                f"clear={pc['mean_clearance_m']['mean']:.2f}m, risk={pc['mean_path_risk']['mean']:.4f}"
            )
        if 'other_sensor_only' in summary['path_safety']:
            po = summary['path_safety']['other_sensor_only']
            print(
                f"Path other:    col={po['collision_rate']['mean']:.4f}, unsafe={po['unsafe_path_rate']['mean']:.4f}, "
                f"clear={po['mean_clearance_m']['mean']:.2f}m, risk={po['mean_path_risk']['mean']:.4f}"
            )

    print(f"Saved summary: {out_json}")


if __name__ == '__main__':
    main()
