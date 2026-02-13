#!/usr/bin/env bash
set -euo pipefail

SUITE_DIR="${1:-$HOME/vrx_ws/src/mass_perception/results/topconf_static_1000_suite}"
GRAD_DIR="${2:-$HOME/vrx_ws/src/mass_perception/results/static_gradient20_from_1000_best}"
OUT_TEX="${3:-$SUITE_DIR/MASS_1000组_最终中文报告.tex}"
POLL_SEC="${4:-120}"

TRAIN_JSON="$SUITE_DIR/training_ranked.json"
GRAD_JSON="$GRAD_DIR/static_gradient_20_summary.json"
LOG_FILE="$SUITE_DIR/final_latex_trigger.log"

echo "[latex-trigger] start $(date '+%F %T')" >> "$LOG_FILE"
echo "[latex-trigger] wait train=$TRAIN_JSON grad=$GRAD_JSON" >> "$LOG_FILE"

while [[ ! -f "$TRAIN_JSON" || ! -f "$GRAD_JSON" ]]; do
  echo "[latex-trigger] waiting... $(date '+%F %T')" >> "$LOG_FILE"
  sleep "$POLL_SEC"
done

python3 "$HOME/vrx_ws/src/mass_perception/scripts/generate_1000_suite_latex.py" \
  --training-ranked "$TRAIN_JSON" \
  --gradient-summary "$GRAD_JSON" \
  --out-tex "$OUT_TEX" \
  --suite-name "MASS 1000组静态长训+20级泛化" \
  --is-final \
  --notes "自动触发：1000组训练与最终20级泛化已完成。" \
  --compile-pdf >> "$LOG_FILE" 2>&1

echo "[latex-trigger] done $(date '+%F %T')" >> "$LOG_FILE"
