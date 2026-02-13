#!/usr/bin/env bash
set -euo pipefail

SUITE_DIR="${1:-$HOME/vrx_ws/src/mass_perception/results/topconf_static_1000_suite}"
GRAD_DIR="${2:-$HOME/vrx_ws/src/mass_perception/results/static_gradient20_from_1000_best}"
OUT_DOCX="${3:-$SUITE_DIR/MASS_1000组_最终中文报告.docx}"
POLL_SEC="${4:-120}"

TRAIN_JSON="$SUITE_DIR/training_ranked.json"
GRAD_JSON="$GRAD_DIR/static_gradient_20_summary.json"
LOG_FILE="$SUITE_DIR/final_word_trigger.log"

echo "[word-trigger] start $(date '+%F %T')" >> "$LOG_FILE"
echo "[word-trigger] wait train=$TRAIN_JSON grad=$GRAD_JSON" >> "$LOG_FILE"

while [[ ! -f "$TRAIN_JSON" || ! -f "$GRAD_JSON" ]]; do
  echo "[word-trigger] waiting... $(date '+%F %T')" >> "$LOG_FILE"
  sleep "$POLL_SEC"
done

python3 "$HOME/vrx_ws/src/mass_perception/scripts/generate_1000_suite_cn_report.py" \
  --training-ranked "$TRAIN_JSON" \
  --gradient-summary "$GRAD_JSON" \
  --out-docx "$OUT_DOCX" \
  --suite-name "MASS 1000组静态长训+20级泛化" \
  --is-final \
  --notes "自动触发：1000组训练与最终20级泛化已完成。" >> "$LOG_FILE" 2>&1

echo "[word-trigger] done $(date '+%F %T')" >> "$LOG_FILE"
