#!/usr/bin/env bash
# Root-owned private validation ONLY. Preparation never executes this file.
set -eo pipefail
bundle=/tmp/cse180-e7-stop53-current-d4-run-20261203
[[ $# == 3 && $1 == --root-reviewed-e7-stop53 ]] || { printf 'Usage: run.sh --root-reviewed-e7-stop53 NEW_ABSOLUTE_RUN ACTUAL_REVIEW.json\n' >&2; exit 2; }
run=$2; review=$3
[[ $run == /* && $review == /* && ! -e $run ]]
ruby "$bundle/readiness.rb" "$review"
mkdir -p -- "$run"
cp -- "$review" "$run/root-review.json"
exec bash /MRTP/CSE180/src/CSE_180_Project/scripts/owned-session.sh "$run/driver-owner" -- \
 timeout --signal=INT --kill-after=120 1800 bash "$bundle/driver.sh" "$run"
