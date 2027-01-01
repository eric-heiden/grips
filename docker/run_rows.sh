#!/bin/bash
# Table I: run_rows.sh "<steers>" "<environments>" <maps> [first seed]
# One process per map; a map whose run throws is replaced by the next seed, as in mainBenchmark.cpp.
# Finished maps are skipped, so the script can be restarted. Output: $OUT_DIR/<steer>_<env>/
set -u
STEERS=${1:-dubins}
ENVS=${2:-corridor50}
MAPS=${3:-20}
FIRST=${4:-1001}
OUT_DIR=${OUT_DIR:-$(mktemp -d)}
for env in $ENVS; do
  for steer in $STEERS; do
    dir="$OUT_DIR/${steer}_${env}"
    mkdir -p "$dir"
    seed=$FIRST
    done_maps=0
    failed=0
    while [ "$done_maps" -lt "$MAPS" ] && [ "$failed" -lt 20 ]; do
      if [ ! -f "$dir/$seed.rc" ]; then
        begin=$(date +%s.%N)
        timeout "${MAP_TIMEOUT:-900}" osrr_bench bench "$steer" "$env" "$seed" "$dir/$seed" > "$dir/$seed.log" 2>&1
        rc=$?
        gzip -f "$dir/$seed.paths" "$dir/$seed.log"
        echo "$rc $begin $(date +%s.%N) load $(cut -d' ' -f1-3 /proc/loadavg)" > "$dir/$seed.rc"
      fi
      if [ "$(cut -d' ' -f1 "$dir/$seed.rc")" = 0 ]; then
        done_maps=$((done_maps + 1))
      else
        failed=$((failed + 1))
        echo "[rows] $steer $env seed $seed: exit code $(cut -d' ' -f1 "$dir/$seed.rc"), next seed"
      fi
      seed=$((seed + 1))
    done
    echo "[rows] $steer $env: $done_maps maps, $failed replaced ($(date +%T))"
  done
done
