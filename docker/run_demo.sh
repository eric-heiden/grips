#!/bin/bash
# Default demo: Dubins and Reeds-Shepp steering, 50x50 corridor maps, six planners, five smoothers.
set -eu
OUT_DIR=${OUT_DIR:-$(mktemp -d)}
export OUT_DIR
echo "[demo] GRIPS benchmark on ${DEMO_MAPS:-5} maps per steer function, output in $OUT_DIR"
GRIPS_OFFSCREEN_PNG="$OUT_DIR/shortening_test.png" timeout 300 shortening_test > "$OUT_DIR/shortening_test.log" 2>&1
run_rows.sh "dubins rs" corridor50 "${DEMO_MAPS:-5}"
evaluate.py demo "$OUT_DIR"
