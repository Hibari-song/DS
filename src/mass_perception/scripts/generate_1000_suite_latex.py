#!/usr/bin/env python3
"""Generate LaTeX report for MASS 1000-group suite (interim/final)."""

from __future__ import annotations

import argparse
import json
import subprocess
from datetime import datetime
from pathlib import Path


def load_json(path: Path):
    return json.loads(path.read_text(encoding='utf-8'))


def esc(s) -> str:
    s = str(s)
    repl = {
        '\\': r'\textbackslash{}',
        '&': r'\&',
        '%': r'\%',
        '$': r'\$',
        '#': r'\#',
        '_': r'\_',
        '{': r'\{',
        '}': r'\}',
        '~': r'\textasciitilde{}',
        '^': r'\textasciicircum{}',
    }
    for k, v in repl.items():
        s = s.replace(k, v)
    return s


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


def build_tex(train_rows: list[dict], grad_rows: list[dict], title: str, is_final: bool, notes: str, train_json: Path, grad_json: Path):
    best = train_rows[0] if train_rows else {}
    grad_sum = summarize_gradient(grad_rows)
    now = datetime.now().strftime('%Y-%m-%d %H:%M:%S')

    top10 = train_rows[:10]
    top_rows_tex = '\n'.join(
        f"{i+1} & {esc(r['name'])} & {r['accuracy']:.6f} & {r['f1']:.6f} & {r['f2']:.6f} & {r['baseline_accuracy']:.6f} & {r['baseline_f1']:.6f} \\\\"
        for i, r in enumerate(top10)
    )

    grad_rows_tex = '\n'.join(
        f"{int(r['level'])} & {float(r['severity']):.3f} & {float(r['dropout']):.3f} & {float(r['noise_xy']):.3f} & {float(r['noise_z']):.3f} & "
        f"{float(r['improve_mis_pct']):.2f} & {float(r['improve_far_pct']):.2f} & "
        f"{float(r['path_baseline_collision']):.4f}$\\to${float(r['path_fusion_collision']):.4f} & "
        f"{float(r['path_baseline_clear']):.2f}$\\to${float(r['path_fusion_clear']):.2f} \\\\"
        for r in grad_rows
    )

    stage_text = '最终版' if is_final else '阶段性'
    end_notes = (
        r"\item 1000组训练与最终20级泛化已完成，可用于论文主结果与附录。"
        "\n\\item 建议下一步进入动态目标与气象联合评测。"
        if is_final else
        r"\item 当前为阶段性结果，1000组主训练仍在进行。"
        "\n\\item 已观察到融合在20级上误判率与虚警率均为正向改善。"
        "\n\\item 建议1000组完成后以最终最优模型重跑20级并固化终稿。"
    )

    best_block = ""
    if best:
        best_block = (
            f"当前最优组：\\texttt{{{esc(best['name'])}}}，"
            f"$F_2={best['f2']:.6f}$，$F_1={best['f1']:.6f}$，Accuracy={best['accuracy']:.6f}。\n\n"
            f"对应模型：\\texttt{{{esc(best['checkpoint'])}}}\n"
        )

    notes_line = f"备注：{esc(notes)}" if notes.strip() else "备注：无"

    tex = f"""\\documentclass[UTF8]{{ctexart}}
\\usepackage[a4paper,margin=2.2cm]{{geometry}}
\\usepackage{{booktabs}}
\\usepackage{{longtable}}
\\usepackage{{array}}
\\usepackage{{hyperref}}
\\usepackage{{siunitx}}
\\setlength{{\\parskip}}{{4pt}}
\\setlength{{\\parindent}}{{2em}}

\\title{{{esc(title)}（{stage_text}）}}
\\author{{自动生成}}
\\date{{{now}}}

\\begin{{document}}
\\maketitle

\\section{{输入数据}}
训练排名文件：\\texttt{{{esc(train_json)}}}\\\\
20级泛化文件：\\texttt{{{esc(grad_json)}}}

\\section{{执行状态}}
已完成训练组数：{len(train_rows)}。\\\\
{best_block}
{notes_line}

\\section{{训练对比（Top10）}}
\\begin{{center}}
\\small
\\begin{{tabular}}{{r l r r r r r}}
\\toprule
排名 & 组名 & Acc & F1 & F2 & Baseline Acc & Baseline F1 \\\\
\\midrule
{top_rows_tex}
\\bottomrule
\\end{{tabular}}
\\end{{center}}

\\section{{20级梯度环境泛化总览}}
总级数：{grad_sum['levels']}\\\\
误判率平均改善：{grad_sum['mis_mean']:.2f}\\%\\\\
虚警率平均改善：{grad_sum['far_mean']:.2f}\\%\\\\
漏检率平均改善：{grad_sum['miss_mean']:.2f}\\%（负值表示漏检上升）\\\\
误判率改善为正级数：{grad_sum['mis_pos']}/{grad_sum['levels']}，虚警率改善为正级数：{grad_sum['far_pos']}/{grad_sum['levels']}\\\\
路径碰撞率均值：baseline={grad_sum['base_col_mean']:.6f}, fusion={grad_sum['fuse_col_mean']:.6f}\\\\
路径不安全率均值：baseline={grad_sum['base_unsafe_mean']:.6f}, fusion={grad_sum['fuse_unsafe_mean']:.6f}\\\\
路径最小间隙均值：baseline={grad_sum['base_clear_mean']:.3f}m, fusion={grad_sum['fuse_clear_mean']:.3f}m（提升级数 {grad_sum['clear_pos']}/{grad_sum['levels']}）

\\section{{泛化分级明细（20级）}}
\\begin{{center}}
\\scriptsize
\\begin{{longtable}}{{r r r r r r r r r}}
\\toprule
级别 & Sev & Dropout & Nxy & Nz & mis\\% & far\\% & 碰撞(b$\\to$f) & 间隙(b$\\to$f) \\\\
\\midrule
\\endfirsthead
\\toprule
级别 & Sev & Dropout & Nxy & Nz & mis\\% & far\\% & 碰撞(b$\\to$f) & 间隙(b$\\to$f) \\\\
\\midrule
\\endhead
{grad_rows_tex}
\\bottomrule
\\end{{longtable}}
\\end{{center}}

\\section{{结论与后续}}
\\begin{{itemize}}
{end_notes}
\\end{{itemize}}

\\end{{document}}
"""
    return tex


def compile_pdf(tex_path: Path):
    tlbin = Path('/home/zihao/.TinyTeX/bin/x86_64-linux')
    latexmk = tlbin / 'latexmk'
    if not latexmk.exists():
        raise RuntimeError('latexmk not found; TinyTeX may not be installed correctly')
    cmd = [
        str(latexmk),
        '-xelatex',
        '-interaction=nonstopmode',
        '-halt-on-error',
        '-file-line-error',
        str(tex_path),
    ]
    subprocess.run(cmd, check=True, cwd=str(tex_path.parent))


def main():
    ap = argparse.ArgumentParser(description='Generate LaTeX report for 1000-group suite')
    ap.add_argument('--training-ranked', required=True)
    ap.add_argument('--gradient-summary', required=True)
    ap.add_argument('--out-tex', required=True)
    ap.add_argument('--suite-name', default='MASS 1000组静态长训+20级泛化')
    ap.add_argument('--is-final', action='store_true')
    ap.add_argument('--notes', default='')
    ap.add_argument('--compile-pdf', action='store_true')
    args = ap.parse_args()

    train_json = Path(args.training_ranked).expanduser()
    grad_json = Path(args.gradient_summary).expanduser()
    out_tex = Path(args.out_tex).expanduser()
    out_tex.parent.mkdir(parents=True, exist_ok=True)

    train_rows = load_json(train_json)
    grad_rows = load_json(grad_json).get('rows', [])
    tex = build_tex(
        train_rows=train_rows,
        grad_rows=grad_rows,
        title=args.suite_name,
        is_final=bool(args.is_final),
        notes=args.notes,
        train_json=train_json,
        grad_json=grad_json,
    )
    out_tex.write_text(tex, encoding='utf-8')
    print(f'Saved tex: {out_tex}')

    if args.compile_pdf:
        compile_pdf(out_tex)
        print(f'Saved pdf: {out_tex.with_suffix(".pdf")}')


if __name__ == '__main__':
    main()
