#!/usr/bin/env bash
# Keep every attempt, independent of the outcome. Never overwrite a series.
set -eu
cd "$(dirname "$0")"
root="$PWD/verification/${1:-$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$PWD/verification"
mkdir "$root"
mode="${2:-clean}"
failed=0
tasks=(task1 task2)
if [[ -n "${3:-}" ]]; then
    case "$3" in task1|task2) tasks=("$3");; *) exit 2;; esac
fi
for task in "${tasks[@]}"; do
    previous=0
    for run in 1 2 3; do
        export VERIFY_DIR="$root/${task}_$run"
        mkdir "$VERIFY_DIR"
        start=$(date +%s)
        gap=0
        if (( previous )); then gap=$((start-previous)); fi
        export CAPTURE_VISION=1
        result=0
        bash verify_simulation.sh "$task" esp32 "$((170+run))" "$mode" "$VERIFY_DIR/bag" > "$VERIFY_DIR/summary.log" 2>&1 || result=$?
        previous=$(date +%s)
        printf '%s %s %s %s %s %s\n' "$task" "$run" "$start" "$previous" "$gap" "$result" | tee -a "$root/attempts.txt"
        if (( result != 0 || gap > 300 )); then failed=1; fi
    done
done
exit "$failed"
