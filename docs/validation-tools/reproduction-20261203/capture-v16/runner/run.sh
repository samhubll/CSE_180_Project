#!/usr/bin/env bash
# TEMPLATE ONLY. The simulator owner reviews and runs this after smoke/source freeze.
set -eo pipefail
source /tmp/cse180-validation/runtime-env.bash
set -u
exec ruby "$(dirname -- "${BASH_SOURCE[0]}")/capture.rb" "$@"
