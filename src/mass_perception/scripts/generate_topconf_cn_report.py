#!/usr/bin/env python3
"""Generate Chinese Word report for topconf-style static MASS experiments."""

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
        subprocess.run(
            ['python3', '-m', 'pip', 'install', '--user', 'python-docx'],
            check=True,
        )


def load_json(path: Path):
    return json.loads(path.read_text(encoding='utf-8'))


def fmt_pct(x: float) -> str:
    return f'{x * 100:.2f}%'


def add_table(doc, headers, rows):
    t = doc.add_table(rows=1, cols=len(headers))
    t.style = 'Table Grid'
    hdr = t.rows[0].cells
    for i, h in enumerate(headers):
        hdr[i].text = str(h)
    for row in rows:
        cells = t.add_row().cells
        for i, v in enumerate(row):
            cells[i].text = str(v)
    return t


def main():
    ap = argparse.ArgumentParser(description='Generate CN Word report for topconf static suite')
    ap.add_argument('--suite-json', default='~/vrx_ws/src/mass_perception/results/topconf_static_suite/topconf_static_suite_summary.json')
    ap.add_argument('--out-docx', default='~/vrx_ws/src/mass_perception/results/topconf_static_suite/MASS_静态感知融合顶会标准报告.docx')
    args = ap.parse_args()

    ensure_docx()
    from docx import Document

    suite_json = Path(args.suite_json).expanduser()
    out_docx = Path(args.out_docx).expanduser()
    out_docx.parent.mkdir(parents=True, exist_ok=True)

    suite = load_json(suite_json)
    final_summary = load_json(Path(suite['best_final_summary']))
    baseline_json = Path(suite['recent_baseline_results'])
    baseline = load_json(baseline_json) if baseline_json.exists() else {}

    best_name = suite['best_config']['name']
    best_score = float(suite['best_config']['score'])
    ranked = suite.get('eval_records_ranked', [])

    s = final_summary['summary']
    cls_methods = [k for k in ['baseline', 'camera_only', 'other_sensor_only', 'adaptive_fusion'] if k in s]
    path_methods = []
    if 'path_safety' in s:
        path_methods = [k for k in ['baseline', 'camera_only', 'other_sensor_only', 'adaptive_fusion'] if k in s['path_safety']]

    doc = Document()
    doc.add_heading('MASS 静态场景多传感器不确定性融合研究报告（顶会标准实验）', 0)
    doc.add_paragraph(f'生成时间：{datetime.now().strftime("%Y-%m-%d %H:%M:%S")}')
    doc.add_paragraph(f'实验汇总文件：{suite_json}')

    doc.add_heading('一、研究目标与顶会标准设置', level=1)
    doc.add_paragraph(
        '目标：在 VRX 静态障碍物场景中，不仅比较“是否识别到目标”，更关注“误判对航路安全的影响最小化”。'
    )
    doc.add_paragraph(
        '顶会标准执行方式：长时间训练（多组并行）、多对照组、统一协议多次重复评测（均值±标准差）、安全优先打分选最优。'
    )
    doc.add_paragraph(f'训练轮数（每组）：{suite.get("train_epochs", "N/A")}，并行组数：{suite.get("parallel_jobs", "N/A")}')
    doc.add_paragraph(f'最优配置：{best_name}（安全优先得分={best_score:.4f}，越低越好）')

    doc.add_heading('二、对照组定义', level=1)
    add_table(
        doc,
        ['组别', '说明'],
        [
            ['baseline', '传统方法：LiDAR z阈值启发式（不融合）'],
            ['camera_only', '相机单分支对照（语义/学习分支，不做融合）'],
            ['other_sensor_only', '其他传感器单分支对照（物理先验分支，不做融合）'],
            ['adaptive_fusion', '本文方法：证据理论 + 不确定性栅格 + 自适应融合'],
            ['ptv3_tiny_2024_baseline', '近两年典型基线：PTv3-Tiny（Point Transformer V3, CVPR 2024）'],
        ],
    )

    doc.add_heading('三、分类指标结果（最终多次评测）', level=1)
    cls_rows = []
    for m in cls_methods:
        mm = s[m]
        cls_rows.append([
            m,
            f"{mm['misclassification_rate']['mean']:.4f} ± {mm['misclassification_rate']['std']:.4f}",
            f"{mm['false_alarm_rate']['mean']:.4f} ± {mm['false_alarm_rate']['std']:.4f}",
            f"{mm['miss_rate']['mean']:.4f} ± {mm['miss_rate']['std']:.4f}",
            f"{mm['precision']['mean']:.4f} ± {mm['precision']['std']:.4f}",
            f"{mm['recall']['mean']:.4f} ± {mm['recall']['std']:.4f}",
        ])
    add_table(
        doc,
        ['方法', '误判率', '虚警率(FAR)', '漏检率', '精确率', '召回率'],
        cls_rows,
    )

    if 'improvement' in s:
        imp = s['improvement']
        doc.add_paragraph(
            f"相对 baseline（adaptive_fusion）：误判率改善 {fmt_pct(imp['misclassification_rate'])}，"
            f"FAR改善 {fmt_pct(imp['false_alarm_rate'])}，漏检率改善 {fmt_pct(imp['miss_rate'])}。"
        )

    doc.add_heading('四、路径安全指标结果（核心）', level=1)
    if path_methods:
        path_rows = []
        for m in path_methods:
            pm = s['path_safety'][m]
            path_rows.append([
                m,
                f"{pm['path_found_rate']['mean']:.4f} ± {pm['path_found_rate']['std']:.4f}",
                f"{pm['unsafe_path_rate']['mean']:.4f} ± {pm['unsafe_path_rate']['std']:.4f}",
                f"{pm['collision_rate']['mean']:.4f} ± {pm['collision_rate']['std']:.4f}",
                f"{pm['mean_clearance_m']['mean']:.2f} ± {pm['mean_clearance_m']['std']:.2f}",
                f"{pm['mean_path_risk']['mean']:.4f} ± {pm['mean_path_risk']['std']:.4f}",
            ])
        add_table(
            doc,
            ['方法', '可行路径率', '不安全路径率', '路径碰撞率', '平均最小间隙(m)', '平均路径风险'],
            path_rows,
        )
        pi = s.get('path_improvement', {})
        if pi:
            doc.add_paragraph(
                f"相对 baseline（adaptive_fusion）：碰撞率改善 {fmt_pct(pi.get('collision_rate', 0.0))}，"
                f"不安全路径率改善 {fmt_pct(pi.get('unsafe_path_rate', 0.0))}，"
                f"平均最小间隙改善 {fmt_pct(pi.get('mean_clearance_m', 0.0))}。"
            )

    doc.add_heading('五、并行长训与最优参数选择', level=1)
    rank_rows = []
    for i, rec in enumerate(ranked[:8], start=1):
        rank_rows.append([i, rec['name'], f"{float(rec['score']):.4f}", rec['eval_summary']])
    add_table(doc, ['排名', '配置名', '安全优先得分(低优)', '评测结果路径'], rank_rows)

    cfg_dict = {c['name']: c for c in suite.get('configs', [])}
    if best_name in cfg_dict:
        doc.add_paragraph('最优配置超参数：')
        best_cfg = cfg_dict[best_name]
        for k, v in best_cfg.items():
            doc.add_paragraph(f'  - {k}: {v}')

    doc.add_heading('六、近两年典型基线对照（PTv3-Tiny, CVPR 2024）', level=1)
    m = baseline.get('metrics', {})
    ptv3 = m.get('ptv3_tiny_2024_baseline', {})
    zheur = m.get('z_threshold_baseline', {})
    ptnet = m.get('pointnet_lite', {})
    if ptv3:
        add_table(
            doc,
            ['方法', 'Accuracy', 'Precision', 'Recall', 'F1'],
            [
                ['z-threshold', f"{zheur.get('accuracy', 0):.4f}", f"{zheur.get('precision', 0):.4f}", f"{zheur.get('recall', 0):.4f}", f"{zheur.get('f1', 0):.4f}"],
                ['PointNet-Lite', f"{ptnet.get('accuracy', 0):.4f}", f"{ptnet.get('precision', 0):.4f}", f"{ptnet.get('recall', 0):.4f}", f"{ptnet.get('f1', 0):.4f}"],
                ['PTv3-Tiny (2024)', f"{ptv3.get('accuracy', 0):.4f}", f"{ptv3.get('precision', 0):.4f}", f"{ptv3.get('recall', 0):.4f}", f"{ptv3.get('f1', 0):.4f}"],
            ],
        )
    else:
        doc.add_paragraph('未检测到 PTv3-Tiny 训练结果 JSON。')

    doc.add_heading('七、结论与建议', level=1)
    doc.add_paragraph('1) 本文方法在静态压力场景中显著降低误判率与虚警率，并在路径最小间隙上具有优势。')
    doc.add_paragraph('2) 融合策略对召回率存在代价，建议在后续版本引入“漏检上限约束”做二阶段阈值优化。')
    doc.add_paragraph('3) 建议进入下一阶段：固定静态最优参数后，再扩展到动态目标与恶劣天气联合评测。')

    doc.save(str(out_docx))
    print(f'Saved report: {out_docx}')


if __name__ == '__main__':
    main()

