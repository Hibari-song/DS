#!/usr/bin/env python3
"""Readable progress/final summary for static_gradient20_5seed runs."""

from __future__ import annotations

import argparse
import json
from pathlib import Path


def pct(x: float) -> str:
    return f'{x:.2f}%'


def parse_args():
    ap = argparse.ArgumentParser(description='Summarize static_gradient20_5seed progress/results')
    ap.add_argument(
        '--result-root',
        default='~/vrx_ws/src/mass_perception/results/static_gradient20_5seed_full',
    )
    ap.add_argument('--expected-seeds', type=int, default=5)
    ap.add_argument('--expected-levels', type=int, default=20)
    return ap.parse_args()


def load_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding='utf-8'))


def main():
    args = parse_args()
    root = Path(args.result_root).expanduser()
    total = int(args.expected_seeds * args.expected_levels)

    final_json = root / 'static_gradient20_5seed_summary.json'
    per_level_json = sorted(root.glob('seed_*/static_gradient_20_summary.json'))
    run_jsons = sorted(root.glob('seed_*/**/itsc_summary.json'))
    done = len(run_jsons)

    print(f'结果目录: {root}')
    print(f'完成进度: {done}/{total} ({(100.0 * done / max(1, total)):.1f}%)')
    print(f'已完成seed汇总: {len(per_level_json)}/{args.expected_seeds}')

    if final_json.exists():
        obj = load_json(final_json)
        ag = obj.get('aggregate_summary', {})
        macro = ag.get('macro', {})
        wr = ag.get('win_rate_by_level', {})
        hard = ag.get('hardest_level', {})
        print('\n=== 最终汇总(5-seed × 20-level) ===')
        print(
            f"误判率: {macro.get('baseline_mis_mean', 0.0):.4f} -> "
            f"{macro.get('fusion_mis_mean', 0.0):.4f} "
            f"({pct(macro.get('improve_mis_pct_mean', 0.0))})"
        )
        print(
            f"虚警率: {macro.get('baseline_far_mean', 0.0):.4f} -> "
            f"{macro.get('fusion_far_mean', 0.0):.4f} "
            f"({pct(macro.get('improve_far_pct_mean', 0.0))})"
        )
        print(
            f"漏检率: {macro.get('baseline_miss_mean', 0.0):.4f} -> "
            f"{macro.get('fusion_miss_mean', 0.0):.4f} "
            f"({pct(macro.get('improve_miss_pct_mean', 0.0))})"
        )
        print(
            f"路径碰撞率: {macro.get('path_baseline_collision_mean', 0.0):.4f} -> "
            f"{macro.get('path_fusion_collision_mean', 0.0):.4f} "
            f"({pct(macro.get('path_improve_collision_pct_mean', 0.0))})"
        )
        print(
            f"路径净空: {macro.get('path_baseline_clear_mean', 0.0):.3f}m -> "
            f"{macro.get('path_fusion_clear_mean', 0.0):.3f}m "
            f"({pct(macro.get('path_improve_clear_pct_mean', 0.0))})"
        )
        print(
            f"融合优于基线的level占比: mis={pct(100.0 * wr.get('mis', 0.0))}, "
            f"far={pct(100.0 * wr.get('far', 0.0))}, miss={pct(100.0 * wr.get('miss', 0.0))}"
        )
        if hard:
            print(
                f"最恶劣级别({hard.get('name', '-')})改进: "
                f"mis={pct(hard.get('improve_mis_pct_mean', 0.0))}, "
                f"far={pct(hard.get('improve_far_pct_mean', 0.0))}, "
                f"miss={pct(hard.get('improve_miss_pct_mean', 0.0))}"
            )
        return

    if not run_jsons:
        print('尚无可汇总结果。')
        return

    imp_mis = []
    imp_far = []
    imp_miss = []
    for p in run_jsons:
        s = load_json(p).get('summary', {})
        imp = s.get('improvement', {})
        imp_mis.append(100.0 * float(imp.get('misclassification_rate', 0.0)))
        imp_far.append(100.0 * float(imp.get('false_alarm_rate', 0.0)))
        imp_miss.append(100.0 * float(imp.get('miss_rate', 0.0)))

    print('\n=== 中间进度汇总(已完成run) ===')
    print(f"误判率平均改进: {pct(sum(imp_mis) / len(imp_mis))}")
    print(f"虚警率平均改进: {pct(sum(imp_far) / len(imp_far))}")
    print(f"漏检率平均改进: {pct(sum(imp_miss) / len(imp_miss))}")
    print(f'最近结果: {run_jsons[-1]}')


if __name__ == '__main__':
    main()
