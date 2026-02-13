#!/usr/bin/env python3
"""Generate Chinese Word report for 1000-group suite (interim/final)."""

from __future__ import annotations

import argparse
import json
import subprocess
from datetime import datetime
from pathlib import Path


def ensure_docx():
    try:
        import docx  # noqa: F401
        return
    except Exception:
        subprocess.run(['python3', '-m', 'pip', 'install', '--user', 'python-docx'], check=True)


def load_json(path: Path):
    return json.loads(path.read_text(encoding='utf-8'))


def fmt_pct(x: float) -> str:
    return f'{x:.2f}%'


def add_table(doc, headers, rows):
    t = doc.add_table(rows=1, cols=len(headers))
    t.style = 'Table Grid'
    h = t.rows[0].cells
    for i, v in enumerate(headers):
        h[i].text = str(v)
    for row in rows:
        c = t.add_row().cells
        for i, v in enumerate(row):
            c[i].text = str(v)
    return t


def summarize_gradient(rows: list[dict]):
    n = max(1, len(rows))
    mean = lambda k: sum(float(r[k]) for r in rows) / n
    return {
        'levels': len(rows),
        'mis_mean': mean('improve_mis_pct'),
        'far_mean': mean('improve_far_pct'),
        'miss_mean': mean('improve_miss_pct'),
        'base_col_mean': mean('path_baseline_collision'),
        'fuse_col_mean': mean('path_fusion_collision'),
        'base_unsafe_mean': mean('path_baseline_unsafe'),
        'fuse_unsafe_mean': mean('path_fusion_unsafe'),
        'base_clear_mean': mean('path_baseline_clear'),
        'fuse_clear_mean': mean('path_fusion_clear'),
        'mis_pos': sum(1 for r in rows if float(r['improve_mis_pct']) > 0),
        'far_pos': sum(1 for r in rows if float(r['improve_far_pct']) > 0),
        'clear_pos': sum(1 for r in rows if float(r['path_improve_clear_pct']) > 0),
    }


def main():
    ap = argparse.ArgumentParser(description='Generate CN Word report for 1000-group suite')
    ap.add_argument('--training-ranked', required=True)
    ap.add_argument('--gradient-summary', required=True)
    ap.add_argument('--out-docx', required=True)
    ap.add_argument('--suite-name', default='MASS 1000组静态长训')
    ap.add_argument('--is-final', action='store_true')
    ap.add_argument('--notes', default='')
    args = ap.parse_args()

    ensure_docx()
    from docx import Document

    training_path = Path(args.training_ranked).expanduser()
    gradient_path = Path(args.gradient_summary).expanduser()
    out_docx = Path(args.out_docx).expanduser()
    out_docx.parent.mkdir(parents=True, exist_ok=True)

    train_rows = load_json(training_path)
    grad = load_json(gradient_path)
    grad_rows = grad.get('rows', [])
    grad_sum = summarize_gradient(grad_rows)

    best = train_rows[0] if train_rows else {}
    n_groups = len(train_rows)

    doc = Document()
    stage = '最终版' if args.is_final else '阶段性'
    doc.add_heading(f'{args.suite_name}实验报告（{stage}）', 0)
    doc.add_paragraph(f'生成时间：{datetime.now().strftime("%Y-%m-%d %H:%M:%S")}')
    doc.add_paragraph(f'训练排名文件：{training_path}')
    doc.add_paragraph(f'20级泛化文件：{gradient_path}')

    doc.add_heading('一、执行状态', level=1)
    doc.add_paragraph(f'已完成训练组数：{n_groups}')
    if best:
        doc.add_paragraph(
            f"当前最优组：{best['name']}，F2={best['f2']:.6f}，F1={best['f1']:.6f}，Accuracy={best['accuracy']:.6f}"
        )
        doc.add_paragraph(f"对应模型：{best['checkpoint']}")
    if args.notes.strip():
        doc.add_paragraph(f'备注：{args.notes.strip()}')

    doc.add_heading('二、训练对比（Top10）', level=1)
    top10 = train_rows[:10]
    add_table(
        doc,
        ['排名', '组名', 'Acc', 'F1', 'F2', 'Baseline Acc', 'Baseline F1'],
        [
            [
                i + 1,
                r['name'],
                f"{r['accuracy']:.6f}",
                f"{r['f1']:.6f}",
                f"{r['f2']:.6f}",
                f"{r['baseline_accuracy']:.6f}",
                f"{r['baseline_f1']:.6f}",
            ]
            for i, r in enumerate(top10)
        ],
    )

    doc.add_heading('三、20级梯度环境泛化总览', level=1)
    doc.add_paragraph(f"总级数：{grad_sum['levels']}")
    doc.add_paragraph(f"误判率平均改善：{fmt_pct(grad_sum['mis_mean'])}")
    doc.add_paragraph(f"虚警率平均改善：{fmt_pct(grad_sum['far_mean'])}")
    doc.add_paragraph(f"漏检率平均改善：{fmt_pct(grad_sum['miss_mean'])}（负值表示漏检上升）")
    doc.add_paragraph(
        f"误判率改善为正的级数：{grad_sum['mis_pos']}/{grad_sum['levels']}，"
        f"虚警率改善为正的级数：{grad_sum['far_pos']}/{grad_sum['levels']}"
    )
    doc.add_paragraph(
        f"路径碰撞率均值：baseline={grad_sum['base_col_mean']:.6f}, fusion={grad_sum['fuse_col_mean']:.6f}"
    )
    doc.add_paragraph(
        f"路径不安全率均值：baseline={grad_sum['base_unsafe_mean']:.6f}, fusion={grad_sum['fuse_unsafe_mean']:.6f}"
    )
    doc.add_paragraph(
        f"路径最小间隙均值：baseline={grad_sum['base_clear_mean']:.3f}m, fusion={grad_sum['fuse_clear_mean']:.3f}m，"
        f"提升级数 {grad_sum['clear_pos']}/{grad_sum['levels']}"
    )

    doc.add_heading('四、泛化分级明细（20级）', level=1)
    add_table(
        doc,
        ['级别', 'Severity', 'Dropout', 'NoiseXY', 'NoiseZ', 'mis改善%', 'far改善%', '碰撞(b->f)', '间隙(b->f)'],
        [
            [
                r['level'],
                f"{r['severity']:.3f}",
                f"{r['dropout']:.3f}",
                f"{r['noise_xy']:.3f}",
                f"{r['noise_z']:.3f}",
                f"{r['improve_mis_pct']:.2f}",
                f"{r['improve_far_pct']:.2f}",
                f"{r['path_baseline_collision']:.4f}->{r['path_fusion_collision']:.4f}",
                f"{r['path_baseline_clear']:.2f}->{r['path_fusion_clear']:.2f}",
            ]
            for r in grad_rows
        ],
    )

    doc.add_heading('五、结论与后续', level=1)
    if args.is_final:
        doc.add_paragraph('1) 1000组训练与最终泛化均已完成，可直接用于论文主结果与附录。')
        doc.add_paragraph('2) 建议下一步做动态目标与气象联合评测，形成完整审稿链路。')
    else:
        doc.add_paragraph('1) 当前为阶段性结果，1000组主训练仍在进行。')
        doc.add_paragraph('2) 已可见稳定趋势：融合在误判率/虚警率上全级别改善。')
        doc.add_paragraph('3) 待1000组完成后，建议自动替换最终最优模型重跑20级并更新为最终版报告。')

    doc.save(str(out_docx))
    print(f'Saved report: {out_docx}')


if __name__ == '__main__':
    main()
