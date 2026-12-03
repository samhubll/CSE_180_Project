#!/usr/bin/env bash
# Pure regression: extract ONLY alive() and replace kill/Ruby with mocks.
# No complete runner sourcing, process queries, signals, ROS or simulation.
set -euo pipefail
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source_file="$script_dir/fault-cases/run-case.sh"
function_text=$(python3 - "$source_file" <<'PY'
from pathlib import Path
import re,sys
text=Path(sys.argv[1]).read_text()
m=re.search(r'^alive\(\)\s*\{',text,re.M)
if not m:raise SystemExit('Missing actual alive function')
start=m.start();depth=1;i=m.end()
while i<len(text) and depth:
 if text[i]=='{':depth+=1
 elif text[i]=='}':depth-=1
 i+=1
if depth:raise SystemExit('Unbalanced alive function')
print(text[start:i])
PY
)
[[ $function_text == 'alive()'* ]] || { echo 'Refusing unexpected extracted definition' >&2;exit 2; }
helper=MOCK_HELPER
MOCK_KILL_FIRST=0
MOCK_KILL_SECOND=1
MOCK_KILL_CALLS=0
MOCK_RUBY_EXIT=0
MOCK_STATE=R
kill() {
 [[ ${1:-} == -0 ]] || { echo 'Mock refused non-query kill' >&2;return 2; }
 MOCK_KILL_CALLS=$((MOCK_KILL_CALLS+1))
 if [[ $MOCK_KILL_CALLS == 1 ]];then return "$MOCK_KILL_FIRST";fi
 return "$MOCK_KILL_SECOND"
}
ruby() { [[ -z $MOCK_STATE ]] || printf '%s\n' "$MOCK_STATE";return "$MOCK_RUBY_EXIT"; }
# The old predicate failed to recheck a PID that disappeared during the query.
historical_alive() { [[ -n ${1:-} ]] && kill -0 "$1" 2>/dev/null && [[ "$(ruby "$helper" state "$1" 2>/dev/null || true)" != Z ]]; }
MOCK_RUBY_EXIT=1;MOCK_STATE=
if ! historical_alive 12345;then echo 'Historical empty-state bug not reproduced' >&2;exit 1;fi
checks=1
# Defining the extracted function executes no part of its body.
eval "$function_text"
function_sha=$(printf '%s' "$function_text" | sha256sum)
printf 'Actual extracted alive() SHA256: %s\n' "${function_sha%% *}"
check_case() {
 local label=$1 expected=$2 actual
 MOCK_KILL_FIRST=$3;MOCK_KILL_SECOND=$4;MOCK_RUBY_EXIT=$5;MOCK_STATE=$6;MOCK_KILL_CALLS=0
 if alive 12345;then actual=0;else actual=$?;fi
 [[ $actual == "$expected" ]] || { printf 'FAIL %s: actual=%s expected=%s\n' "$label" "$actual" "$expected" >&2;exit 1; }
 checks=$((checks+1))
}
check_case 'running process' 0 0 0 0 R
check_case 'sleeping process' 0 0 0 0 S
check_case 'zombie is retired' 1 0 0 0 Z
check_case 'dead state is retired' 1 0 0 0 X
check_case 'empty query and disappeared PID is retired' 1 0 1 0 ''
check_case 'empty query and present PID keeps waiting' 0 0 0 0 ''
check_case 'failed query and disappeared PID is retired' 1 0 1 1 ''
check_case 'failed query and present PID keeps waiting' 0 0 0 1 ''
check_case 'initially missing process' 1 1 0 0 R
MOCK_KILL_CALLS=0
if alive '';then echo 'FAIL empty PID' >&2;exit 1;fi
[[ $MOCK_KILL_CALLS == 0 ]] || { echo 'FAIL emptyPID reached mock kill' >&2;exit 1; }
checks=$((checks+1))
printf '%s pure retirement checks passed; historical bug reproduced, actual function checked; no real process/ROS calls.\n' "$checks"
