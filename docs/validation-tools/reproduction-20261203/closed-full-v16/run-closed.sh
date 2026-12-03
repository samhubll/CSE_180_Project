#!/usr/bin/env bash
# CLOSED OFFLINE FILES ONLY. No world/fixture/node/control launch.
set -eo pipefail
[[ $# == 2 && $1 == /* && $2 == /* && ! -e $2 ]] || { echo 'Usage run-closed.sh CLOSED_ABSOLUTE_RUN NEW_ABSOLUTE_OUTPUT' >&2;exit 2; }
bundle=/tmp/cse180-depth10-full74-closed-audit-9df-v16-20261203
run=$1;out=$2
ruby "$bundle/verify-freeze.rb"
ruby "$bundle/closed_guards.rb" "$run"
mkdir -p "$out"
trap 'rc=$?; printf "%s\n" "$rc" > "$out/analysis-driver.exit"' EXIT
source /tmp/cse180-validation/runtime-env.bash
ruby "$bundle/prepare_conversion.rb" "$run" "$out/conversion" > "$out/prepare-conversion.log" 2>&1
set +e
nice -n15 ros2 bag convert -i "$out/conversion/input-copy" -o "$out/conversion/convert.yaml" > "$out/conversion/convert.log" 2>&1
convert_rc=$?
printf '%s\n' "$convert_rc" > "$out/conversion/convert.exit"
set -e
[[ $convert_rc == 0 ]]
ruby "$bundle/closed_guards.rb" "$run" > "$out/closed-after-convert.json"
ruby "$bundle/guard-derivative.rb" "$out/conversion" > "$out/derivative-closed-before-SQL.json"
nice -n15 ruby "$bundle/decode_selected.rb" "$run" "$out/conversion" "$out/decoded" > "$out/decode.log" 2>&1
nice -n15 python3 "$bundle/analyze.py" "$run" "$out/decoded" "$out/report" > "$out/analysis.log" 2>&1
set +e
nice -n15 python3 "$bundle/actual-admission-crosscheck.py" "$run" "$out" > "$out/actual-admission-crosscheck.log" 2>&1
admission_rc=$?
printf '%s\n' "$admission_rc" > "$out/actual-admission-crosscheck.exit"
set -e
nice -n15 python3 "$bundle/summarize.py" "$run" "$out" > "$out/summary.log" 2>&1
ruby "$bundle/verify-freeze.rb" > "$out/freeze-after.json"
printf 'Closed full-default evidence decoded at %s; unverified/failed acceptance remains explicit.\n' "$out"
