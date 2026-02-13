#!/usr/bin/env python3
"""Tune static fusion decision params to reduce miss-rate without losing mis/FAR too much."""

from __future__ import annotations

import argparse
import csv
import json
import subprocess
import time
from pathlib import Path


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
        "> /tmp/vrx_static_tune.log 2>&1 &"
    )
    subprocess.run(['bash', '-lc', launch], check=True)
    time.sleep(22)
    out = subprocess.check_output(['bash', '-lc', probe], text=True)
    if '/wamv/sensors/lidars/lidar_wamv_sensor/points' not in out:
        raise RuntimeError('VRX world failed to start; lidar topic missing')


def level_params(sev: float) -> dict:
    return {
        'dropout': 0.50 * sev,
        'noise_xy': 0.14 * sev,
        'noise_z': 0.35 * sev,
        'memory_decay_base': 0.95 - (0.95 - 0.72) * sev,
        'memory_decay_wave': 0.12 + (0.60 - 0.12) * sev,
        'occupancy_leak': 0.12 + (0.62 - 0.12) * sev,
        'obs_reliability_bias': 0.04 + (0.26 - 0.04) * sev,
    }


def base_eval_extra() -> str:
    return (
        "--goal-set=-95,30;20,-108;66,98;-38,102 "
        "--temporal-alpha 0.66 --temporal-decision-blend 0.55 "
        "--hysteresis-margin 0.06 --planner-unknown-cost-baseline 0.1 --planner-unknown-cost-fusion 4.5 "
        "--planner-occupied-cost 10.0 --planner-impassable-threshold 0.58 "
        "--motion-forget-gain 0.65 --conflict-forget-gain 0.55"
    )


def candidate_configs() -> list[dict]:
    return [
        {
            'name': 'c00_current',
            'occ_threshold': 0.75,
            'fusion_bias': 0.02,
            'temporal_recall_boost': 0.00,
            'density_recall_gain': 0.00,
            'recall_rescue_threshold': 0.82,
            'recall_density_min': 0.72,
            'recall_z_min': 1.60,
            'recall_conflict_max': 0.24,
        },
        {
            'name': 'c01_conservative_recall',
            'occ_threshold': 0.74,
            'fusion_bias': 0.01,
            'temporal_recall_boost': 0.01,
            'density_recall_gain': 0.01,
            'recall_rescue_threshold': 0.78,
            'recall_density_min': 0.64,
            'recall_z_min': 1.55,
            'recall_conflict_max': 0.30,
        },
        {
            'name': 'c02_balanced_a',
            'occ_threshold': 0.73,
            'fusion_bias': 0.00,
            'temporal_recall_boost': 0.015,
            'density_recall_gain': 0.015,
            'recall_rescue_threshold': 0.75,
            'recall_density_min': 0.60,
            'recall_z_min': 1.52,
            'recall_conflict_max': 0.32,
        },
        {
            'name': 'c03_balanced_b',
            'occ_threshold': 0.72,
            'fusion_bias': -0.01,
            'temporal_recall_boost': 0.02,
            'density_recall_gain': 0.02,
            'recall_rescue_threshold': 0.72,
            'recall_density_min': 0.56,
            'recall_z_min': 1.48,
            'recall_conflict_max': 0.34,
        },
        {
            'name': 'c04_recall_plus',
            'occ_threshold': 0.71,
            'fusion_bias': -0.015,
            'temporal_recall_boost': 0.025,
            'density_recall_gain': 0.025,
            'recall_rescue_threshold': 0.70,
            'recall_density_min': 0.52,
            'recall_z_min': 1.45,
            'recall_conflict_max': 0.36,
        },
        {
            'name': 'c05_aggressive_recall',
            'occ_threshold': 0.70,
            'fusion_bias': -0.02,
            'temporal_recall_boost': 0.03,
            'density_recall_gain': 0.03,
            'recall_rescue_threshold': 0.68,
            'recall_density_min': 0.50,
            'recall_z_min': 1.42,
            'recall_conflict_max': 0.38,
        },
        {
            'name': 'c06_occ68',
            'occ_threshold': 0.68,
            'fusion_bias': -0.02,
            'temporal_recall_boost': 0.03,
            'density_recall_gain': 0.04,
            'recall_rescue_threshold': 0.66,
            'recall_density_min': 0.45,
            'recall_z_min': 1.40,
            'recall_conflict_max': 0.42,
        },
    ]


def summarize_rows(rows: list[dict], score_alpha: float, score_beta: float, score_gamma: float) -> list[dict]:
    by_cfg: dict[str, list[dict]] = {}
    for r in rows:
        by_cfg.setdefault(r['cfg_name'], []).append(r)

    out = []
    for name, rr in by_cfg.items():
        n = max(1, len(rr))

        def m(k: str) -> float:
            return float(sum(float(x[k]) for x in rr) / n)

        entry = {
            'cfg_name': name,
            'levels': n,
            'mis_improve_pct': m('mis_improve_pct'),
            'far_improve_pct': m('far_improve_pct'),
            'miss_improve_pct': m('miss_improve_pct'),
            'baseline_mis': m('baseline_mis'),
            'fusion_mis': m('fusion_mis'),
            'baseline_far': m('baseline_far'),
            'fusion_far': m('fusion_far'),
            'baseline_miss': m('baseline_miss'),
            'fusion_miss': m('fusion_miss'),
            'path_col_improve_pct': m('path_col_improve_pct'),
            'path_clear_improve_pct': m('path_clear_improve_pct'),
        }
        entry['score'] = (
            score_alpha * entry['mis_improve_pct']
            + score_beta * entry['far_improve_pct']
            + score_gamma * entry['miss_improve_pct']
        )
        out.append(entry)

    out.sort(key=lambda x: x['score'], reverse=True)
    return out


def parse_args():
    ap = argparse.ArgumentParser(description='Tune static fusion params for miss/FAR/mis trade-off')
    ap.add_argument(
        '--model',
        default='~/vrx_ws/src/mass_perception/models_x100_long/g0120_x100_e1000/physics_guided_obstacle_best.pt',
    )
    ap.add_argument(
        '--result-root',
        default='~/vrx_ws/src/mass_perception/results/static_tune_recall_tradeoff',
    )
    ap.add_argument('--duration', type=float, default=15.0)
    ap.add_argument('--runs', type=int, default=1)
    ap.add_argument('--levels', default='0.0,0.526,1.0')
    ap.add_argument('--sim-seed-base', type=int, default=51000)
    ap.add_argument('--eval-retry-max', type=int, default=2)
    ap.add_argument('--eval-retry-wait', type=float, default=5.0)
    ap.add_argument('--min-valid-cells', type=int, default=200)
    ap.add_argument('--score-alpha', type=float, default=1.0, help='weight for mis improvement')
    ap.add_argument('--score-beta', type=float, default=1.0, help='weight for FAR improvement')
    ap.add_argument('--score-gamma', type=float, default=2.2, help='weight for miss improvement')
    ap.add_argument('--ros-setup', default='/opt/ros/humble/setup.bash')
    ap.add_argument('--ws-setup', default='~/vrx_ws/install/setup.bash')
    ap.add_argument('--ensure-world', action='store_true')
    return ap.parse_args()


def main():
    args = parse_args()
    model = str(Path(args.model).expanduser())
    root = Path(args.result_root).expanduser()
    root.mkdir(parents=True, exist_ok=True)
    levels = [float(x.strip()) for x in args.levels.split(',') if x.strip()]
    if not levels:
        raise ValueError('empty levels')

    if args.ensure_world:
        ensure_world_running(args.ros_setup, args.ws_setup.replace('~', str(Path.home())))

    runner = Path(__file__).resolve().parent / 'run_itsc_static_benchmark.py'
    cfgs = candidate_configs()
    rows = []
    base_extra = base_eval_extra()

    total = len(cfgs) * len(levels)
    idx = 0
    for c in cfgs:
        for lv_i, sev in enumerate(levels, start=1):
            idx += 1
            lp = level_params(sev)
            level_name = f's{sev:.3f}'.replace('.', 'p')
            out_dir = root / c['name'] / level_name
            out_dir.mkdir(parents=True, exist_ok=True)

            eval_extra = (
                f"{base_extra} "
                f"--memory-decay-base {lp['memory_decay_base']:.6f} "
                f"--memory-decay-wave {lp['memory_decay_wave']:.6f} "
                f"--occupancy-leak {lp['occupancy_leak']:.6f} "
                f"--obs-reliability-bias {lp['obs_reliability_bias']:.6f} "
                f"--temporal-recall-boost {c['temporal_recall_boost']:.6f} "
                f"--density-recall-gain {c['density_recall_gain']:.6f} "
                f"--recall-rescue-threshold {c['recall_rescue_threshold']:.6f} "
                f"--recall-density-min {c['recall_density_min']:.6f} "
                f"--recall-z-min {c['recall_z_min']:.6f} "
                f"--recall-conflict-max {c['recall_conflict_max']:.6f}"
            )

            sim_seed = args.sim_seed_base + 500 * (cfgs.index(c) + 1) + 50 * lv_i
            cmd = [
                'python3',
                str(runner),
                '--runs',
                str(args.runs),
                '--duration',
                str(args.duration),
                '--model',
                model,
                '--result-dir',
                str(out_dir),
                '--occ-threshold',
                f"{c['occ_threshold']:.6f}",
                '--fusion-threshold-bias',
                f"{c['fusion_bias']:.6f}",
                '--sim-dropout-rate',
                f"{lp['dropout']:.6f}",
                '--sim-noise-std',
                f"{lp['noise_xy']:.6f}",
                '--sim-noise-z-std',
                f"{lp['noise_z']:.6f}",
                '--sim-seed-base',
                str(sim_seed),
                '--eval-extra',
                eval_extra,
            ]

            print(
                f"[{idx}/{total}] cfg={c['name']} sev={sev:.3f} "
                f"occ={c['occ_threshold']:.3f} bias={c['fusion_bias']:.3f}"
            )
            sj_path = out_dir / 'itsc_summary.json'
            ok = False
            max_attempt = max(0, int(args.eval_retry_max)) + 1
            rc = 1
            for attempt in range(1, max_attempt + 1):
                if sj_path.exists():
                    sj_path.unlink()
                for stale in out_dir.glob('run_*.json'):
                    stale.unlink()

                rc = run_cmd(cmd, timeout=int(args.duration * args.runs + 260))
                if rc != 0 or not sj_path.exists():
                    if attempt < max_attempt:
                        print(f"  [retry {attempt}/{max_attempt - 1}] rc={rc} summary_exists={sj_path.exists()}")
                        time.sleep(max(0.0, float(args.eval_retry_wait)))
                        continue
                    break

                valid_total = 0
                run_files = sorted(out_dir.glob('run_*.json'))
                for rp in run_files:
                    rj = load_json(rp)
                    b = rj.get('baseline', {})
                    valid_total += int(b.get('tp', 0)) + int(b.get('tn', 0)) + int(b.get('fp', 0)) + int(b.get('fn', 0))
                if valid_total >= int(args.min_valid_cells):
                    ok = True
                    break

                if attempt < max_attempt:
                    print(
                        f"  [retry {attempt}/{max_attempt - 1}] invalid_total={valid_total} "
                        f"< min_valid_cells={int(args.min_valid_cells)}"
                    )
                    time.sleep(max(0.0, float(args.eval_retry_wait)))

            if not ok:
                cfg_name = c['name']
                raise RuntimeError(
                    f'invalid benchmark cfg={cfg_name} sev={sev:.3f} rc={rc} '
                    f'after {max_attempt} attempts'
                )

            sj = load_json(sj_path)['summary']
            imp = sj.get('improvement', {})
            path_imp = sj.get('path_improvement', {})
            row = {
                'cfg_name': c['name'],
                'severity': sev,
                'occ_threshold': c['occ_threshold'],
                'fusion_bias': c['fusion_bias'],
                'temporal_recall_boost': c['temporal_recall_boost'],
                'density_recall_gain': c['density_recall_gain'],
                'recall_rescue_threshold': c['recall_rescue_threshold'],
                'recall_density_min': c['recall_density_min'],
                'recall_z_min': c['recall_z_min'],
                'recall_conflict_max': c['recall_conflict_max'],
                'baseline_mis': float(sj['baseline']['misclassification_rate']['mean']),
                'fusion_mis': float(sj['adaptive_fusion']['misclassification_rate']['mean']),
                'baseline_far': float(sj['baseline']['false_alarm_rate']['mean']),
                'fusion_far': float(sj['adaptive_fusion']['false_alarm_rate']['mean']),
                'baseline_miss': float(sj['baseline']['miss_rate']['mean']),
                'fusion_miss': float(sj['adaptive_fusion']['miss_rate']['mean']),
                'mis_improve_pct': 100.0 * float(imp.get('misclassification_rate', 0.0)),
                'far_improve_pct': 100.0 * float(imp.get('false_alarm_rate', 0.0)),
                'miss_improve_pct': 100.0 * float(imp.get('miss_rate', 0.0)),
                'path_col_improve_pct': 100.0 * float(path_imp.get('collision_rate', 0.0)),
                'path_clear_improve_pct': 100.0 * float(path_imp.get('mean_clearance_m', 0.0)),
                'summary_file': str(sj_path),
            }
            rows.append(row)
            print(
                f"  mis={row['mis_improve_pct']:+.2f}% FAR={row['far_improve_pct']:+.2f}% "
                f"miss={row['miss_improve_pct']:+.2f}%"
            )

    ranked = summarize_rows(rows, args.score_alpha, args.score_beta, args.score_gamma)
    out_json = root / 'tune_summary.json'
    out_csv = root / 'tune_rows.csv'
    out_rank_csv = root / 'tune_ranked.csv'

    out_json.write_text(
        json.dumps(
            {
                'protocol': {
                    'model': model,
                    'duration_sec': args.duration,
                    'runs': args.runs,
                    'levels': levels,
                    'score_alpha': args.score_alpha,
                    'score_beta': args.score_beta,
                    'score_gamma': args.score_gamma,
                },
                'ranked': ranked,
            },
            indent=2,
        ),
        encoding='utf-8',
    )

    if rows:
        with out_csv.open('w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
    if ranked:
        with out_rank_csv.open('w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, fieldnames=list(ranked[0].keys()))
            w.writeheader()
            w.writerows(ranked)

    print('=== Tune Done ===')
    print(f'Saved summary: {out_json}')
    print(f'Saved rows:    {out_csv}')
    print(f'Saved ranked:  {out_rank_csv}')
    if ranked:
        b = ranked[0]
        print(
            f"Best={b['cfg_name']} score={b['score']:.3f}, "
            f"mis={b['mis_improve_pct']:+.2f}%, FAR={b['far_improve_pct']:+.2f}%, miss={b['miss_improve_pct']:+.2f}%"
        )


if __name__ == '__main__':
    main()
