#!/usr/bin/env bash
set -euo pipefail

SUITE_DIR="${1:-$HOME/vrx_ws/src/mass_perception/results/topconf_static_1000_suite}"
OUT_ROOT="${2:-$HOME/vrx_ws/src/mass_perception/results/static_gradient20_from_1000_best}"
POLL_SEC="${3:-120}"

SUMMARY_JSON="$SUITE_DIR/static_1000_groups_suite_summary.json"
LOG_FILE="$OUT_ROOT/trigger.log"

mkdir -p "$OUT_ROOT"
echo "[trigger] start $(date '+%F %T')" >> "$LOG_FILE"
echo "[trigger] wait summary: $SUMMARY_JSON" >> "$LOG_FILE"

while [[ ! -f "$SUMMARY_JSON" ]]; do
  echo "[trigger] waiting... $(date '+%F %T')" >> "$LOG_FILE"
  sleep "$POLL_SEC"
done

BEST_MODEL="$(python3 - <<'PY' "$SUMMARY_JSON"
import json,sys
p=sys.argv[1]
j=json.loads(open(p,'r',encoding='utf-8').read())
print(j['best_group']['checkpoint'])
PY
)"

echo "[trigger] summary found $(date '+%F %T')" >> "$LOG_FILE"
echo "[trigger] best model: $BEST_MODEL" >> "$LOG_FILE"

python3 "$HOME/vrx_ws/src/mass_perception/scripts/run_static_gradient_generalization_20.py" \
  --model "$BEST_MODEL" \
  --result-root "$OUT_ROOT" \
  --levels 20 \
  --runs-per-level 1 \
  --duration 12 \
  --ensure-world >> "$LOG_FILE" 2>&1

echo "[trigger] done $(date '+%F %T')" >> "$LOG_FILE"
