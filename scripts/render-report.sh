#!/usr/bin/env bash
# Build and render the two-page report from actual full-route evidence.
set -euo pipefail
project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
synthetic=()
if [[ ${1:-} == --synthetic-layout ]]; then synthetic=(--synthetic-layout); shift; fi
if (($# < 4 || $# > 5)); then
  printf 'Usage: bash scripts/render-report.sh [--synthetic-layout] FULL.json SCORE.json ENV.json COVERAGE.json [OUTPUT.pdf]\n' >&2
  exit 2
fi
mission=$(realpath -- "$1")
score=$(realpath -- "$2")
environment=$(realpath -- "$3")
coverage=$(realpath -- "$4")
output=$(realpath -m -- "${5:-$project_dir/docs/report.pdf}")
if ((${#synthetic[@]})) && [[ $output != /tmp/* ]]; then
  printf 'Synthetic layout output is confined to /tmp/ and cannot create a submission report.\n' >&2; exit 2
fi
for command in ruby pdflatex pdfinfo pdftoppm sha256sum rg; do
  command -v "$command" >/dev/null || { printf 'Missing report dependency: %s\n' "$command" >&2; exit 2; }
done
build=$(mktemp -d /tmp/cse180-report.XXXXXX)
ruby "$project_dir/scripts/report-data.rb" "${synthetic[@]}" \
  "$mission" "$score" "$environment" "$coverage" "$build"
cp -- "$project_dir/docs/report.tex" "$build/report.tex"
cp -- "$project_dir/docs/assets/coverage-plan.png" "$build/coverage-plan.png"
for pass in 1 2; do
  (cd -- "$build" && pdflatex -interaction=nonstopmode -halt-on-error report.tex) \
    >"$build/latex-$pass.log" 2>&1 || {
      tail -n 30 "$build/latex-$pass.log" >&2
      printf 'LaTeX failed; retained build: %s\n' "$build" >&2; exit 2;
    }
done
pages=$(pdfinfo "$build/report.pdf" | awk '/^Pages:/ {print $2}')
if [[ ! $pages =~ ^[12]$ ]]; then
  printf 'Report has %s pages; assignment permits at most two. Build: %s\n' "$pages" "$build" >&2; exit 2
fi
if rg -q 'Overfull \\[hv]box' "$build/report.log"; then
  rg 'Overfull \\[hv]box' "$build/report.log" >&2
  printf 'Report has an overfull text box; inspect and fix layout. Build: %s\n' "$build" >&2; exit 2
fi
pdftoppm -png -r 125 "$build/report.pdf" "$build/report-page" >"$build/render.log" 2>&1
mkdir -p -- "$(dirname -- "$output")"
cp -- "$build/report.pdf" "$output"
ruby -rjson -rdigest -e '
  record = JSON.parse(File.read(ARGV[0]))
  record["pdf"] = {"path" => ARGV[1], "pages" => ARGV[2].to_i,
    "bytes" => File.size(ARGV[1]), "sha256" => Digest::SHA256.file(ARGV[1]).hexdigest}
  record["render_directory"] = ARGV[3]
  File.write(ARGV[4], JSON.pretty_generate(record) + "\n")
' "$build/report-provenance.json" "$output" "$pages" "$build" "${output%.pdf}-provenance.json"
printf 'Report: %s (%s pages)\nRendered pages and complete build: %s\n' "$output" "$pages" "$build"
sha256sum "$output"
printf 'PDF layout and readability remain MANUAL/PENDING until the rendered pages are visually inspected.\n'
