#!/usr/bin/env bash
# Archive the actual whole workspace, then verify and build a separate extraction.
# Required source/configuration is retained; every regenerable exclusion below
# is also copied into the artifact's manifest. Archives stay outside the source.
set -uo pipefail
project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
workspace=$(cd -- "$project_dir/../.." && pwd)
external_mrtp=${CSE180_MRTP_WORKSPACE:-/MRTP/MRTP}
output_dir=${CSE180_SUBMISSION_DIR:-/MRTP/submissions}
stamp=$(date -u +%Y%m%dT%H%M%SZ)
short_commit=$(git -C "$project_dir" rev-parse --short HEAD)
archive="$output_dir/CSE180-$stamp-$short_commit.zip"
extract_dir="${CSE180_EXTRACTION_DIR:-/tmp/CSE180-extracted-$stamp}"
build_extraction=true
while (($#)); do
  case "$1" in
    --archive) archive=$2; shift 2 ;;
    --extract-dir) extract_dir=$2; shift 2 ;;
    --no-extracted-build) build_extraction=false; shift ;;
    *) printf 'Usage: %s [--archive FILE.zip] [--extract-dir NEW_DIR] [--no-extracted-build]\n' "$0" >&2; exit 2 ;;
  esac
done
mkdir -p -- "$(dirname -- "$archive")"
archive=$(realpath -m -- "$archive")
extract_dir=$(realpath -m -- "$extract_dir")
case "$archive" in "$workspace"|"$workspace"/*) printf 'Archive must be outside the workspace.\n' >&2; exit 2 ;; esac
case "$extract_dir" in "$workspace"|"$workspace"/*) printf 'Extraction must be separate from the workspace.\n' >&2; exit 2 ;; esac
if [[ -e "$archive" || -e "$extract_dir" ]]; then
  printf 'Refusing to overwrite an existing archive or extraction directory.\n' >&2
  exit 2
fi
for required in zip unzip ruby timeout sha256sum; do
  command -v "$required" >/dev/null || { printf 'Missing packaging dependency: %s\n' "$required" >&2; exit 2; }
done
if [[ ! -f "$external_mrtp/install/setup.bash" ]]; then
  printf 'Required external MRTP overlay missing: %s/install/setup.bash\n' "$external_mrtp" >&2
  exit 2
fi
artifact_dir="${archive%.zip}.verification"
mkdir -p -- "$artifact_dir"
export CSE180_PACKAGE_PROJECT="$project_dir"
export CSE180_PACKAGE_WORKSPACE="$workspace"
export CSE180_PACKAGE_ARTIFACT_DIR="$artifact_dir"
export CSE180_PACKAGE_ARCHIVE="$archive"
export CSE180_PACKAGE_EXTRACTION="$extract_dir"
export CSE180_PACKAGE_MRTP="$external_mrtp"
export CSE180_PACKAGE_BUILD_EXTRACTION="$build_extraction"
export CSE180_PACKAGE_SOURCE_IDENTITY
CSE180_PACKAGE_SOURCE_IDENTITY=$(ruby "$project_dir/scripts/acceptance-results.rb" --identity)
# Git metadata, build trees, detector weights and raw experiment logs are
# regenerable/non-submission files. Keep every actual workspace source package.
excludes=(
  '*/build/*' '*/install/*' '*/log/*' '*/.git/*' '*/setup-logs/*'
  '*/__pycache__/*' '*/.pytest_cache/*' '*/.venv/*' '*/venv/*'
  '*/.cache/*' '*/.mypy_cache/*' '*/.ruff_cache/*' '*.pyc' '*.pyo'
  '*/models/*' '*.pt' '*.onnx' '*/.ssh/*' '*/.aws/*' '*/.azure/*'
  '*/.config/gcloud/*' '*/.netrc' '*/.pypirc' '*/.env' '*/.env.*'
  '*/node_modules/*' '*/.DS_Store'
)
printf '%s\n' "${excludes[@]}" >"$artifact_dir/exclusions.txt"
ruby - <<'RUBY'
require 'json'
require 'digest'
require 'find'
workspace = ENV.fetch('CSE180_PACKAGE_WORKSPACE')
excluded = %w[build install log .git setup-logs __pycache__ .pytest_cache .venv venv .cache
              .mypy_cache .ruff_cache models .ssh .aws .azure node_modules]
inventory = []
Find.find(File.join(workspace, 'src')) do |path|
  if File.directory?(path) && excluded.include?(File.basename(path))
    Find.prune
  elsif File.symlink?(path)
    resolved = File.realpath(path)
    abort "External source symlink would make extraction incomplete: #{path} -> #{resolved}" unless
      resolved.start_with?(workspace + '/')
  elsif File.file?(path) && File.basename(path) == 'package.xml'
    inventory << { 'path' => path.delete_prefix(workspace + '/'),
                   'sha256' => Digest::SHA256.file(path).hexdigest }
  end
end
abort 'No workspace source packages discovered' if inventory.empty?
File.write(File.join(ENV.fetch('CSE180_PACKAGE_ARTIFACT_DIR'), 'source-packages.json'), JSON.pretty_generate(inventory) + "\n")
RUBY
inventory_rc=$?
if ((inventory_rc != 0)); then exit "$inventory_rc"; fi
(
  cd -- "$(dirname -- "$workspace")" || exit 2
  zip -q -r -9 "$archive" "$(basename -- "$workspace")" -x "${excludes[@]}"
) >"$artifact_dir/archive.log" 2>&1
archive_rc=$?
integrity_rc=125
paths_rc=125
extraction_rc=125
build_rc=125
extracted_identity=unverified
if ((archive_rc == 0)); then
  unzip -t "$archive" >"$artifact_dir/integrity.log" 2>&1
  integrity_rc=$?
  unzip -Z1 "$archive" >"$artifact_dir/archive-paths.txt"
  ruby - <<'RUBY'
require 'json'
workspace_name = File.basename(ENV.fetch('CSE180_PACKAGE_WORKSPACE'))
dir = ENV.fetch('CSE180_PACKAGE_ARTIFACT_DIR')
paths = File.readlines(File.join(dir, 'archive-paths.txt'), chomp: true)
packages = JSON.parse(File.read(File.join(dir, 'source-packages.json')))
missing = packages.map { |entry| "#{workspace_name}/#{entry['path']}" }.reject { |path| paths.include?(path) }
required = %w[src/CSE_180_Project/search/package.xml src/CSE_180_Project/detector/package.xml
              src/CSE_180_Project/README.md src/CSE_180_Project/SETUP.md
              src/CSE_180_Project/scripts/setup-detector.sh]
missing.concat(required.map { |path| "#{workspace_name}/#{path}" }.reject { |path| paths.include?(path) })
pdfs = paths.select { |path| path.match?(%r{^#{Regexp.escape(workspace_name)}/src/CSE_180_Project/.*\.pdf$}) }
missing << 'final report PDF' if pdfs.empty?
unsafe = paths.select { |path| path.start_with?('/') || path.split('/').include?('..') }
result = { 'whole_workspace' => true, 'source_packages' => packages.size,
           'package_paths' => packages.map { |entry| entry['path'] }, 'report_pdfs' => pdfs,
           'missing_required_paths' => missing, 'unsafe_paths' => unsafe,
           'expected_paths_verified' => missing.empty? && unsafe.empty? }
File.write(File.join(dir, 'path-verification.json'), JSON.pretty_generate(result) + "\n")
abort "Missing/unsafe archive paths: #{(missing + unsafe).join(', ')}" unless result['expected_paths_verified']
RUBY
  paths_rc=$?
  mkdir -p -- "$extract_dir"
  unzip -q "$archive" -d "$extract_dir" >"$artifact_dir/extraction.log" 2>&1
  extraction_rc=$?
  if ((extraction_rc == 0)); then
    extracted_identity=$(ruby "$extract_dir/$(basename -- "$workspace")/src/CSE_180_Project/scripts/acceptance-results.rb" --identity)
    if [[ "$extracted_identity" != "$CSE180_PACKAGE_SOURCE_IDENTITY" ]]; then
      printf 'Source changed during packaging; extracted source identity differs.\n' >&2
      extraction_rc=1
    fi
  fi
  if ((extraction_rc == 0)) && [[ "$build_extraction" == true ]]; then
    (
      set -eo pipefail
      unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
      unset LD_LIBRARY_PATH ROS_PACKAGE_PATH PKG_CONFIG_PATH
      source /opt/ros/jazzy/setup.bash
      source "$external_mrtp/install/setup.bash"
      source /opt/cse180-project-venv/bin/activate
      cd -- "$extract_dir/$(basename -- "$workspace")"
      # No extracted or original CSE180 install/build is sourced. Rebuild ALL
      # archived workspace packages, including course packages outside this repo.
      python3 -m colcon list
      timeout --signal=TERM --kill-after=10 "${CSE180_EXTRACTED_BUILD_TIMEOUT_SEC:-2400}" \
        python3 -m colcon build --event-handlers console_direct+
    ) >"$artifact_dir/extracted-build.log" 2>&1
    build_rc=$?
  else
    printf 'NOT RUN: extraction failed or --no-extracted-build was requested.\n' >"$artifact_dir/extracted-build.log"
  fi
fi
export CSE180_PACKAGE_ARCHIVE_RC="$archive_rc"
export CSE180_PACKAGE_INTEGRITY_RC="$integrity_rc"
export CSE180_PACKAGE_PATHS_RC="$paths_rc"
export CSE180_PACKAGE_EXTRACTION_RC="$extraction_rc"
export CSE180_PACKAGE_BUILD_RC="$build_rc"
export CSE180_PACKAGE_EXTRACTED_IDENTITY="$extracted_identity"
ruby - <<'RUBY'
require 'json'
require 'digest'
require 'time'
archive = ENV.fetch('CSE180_PACKAGE_ARCHIVE')
dir = ENV.fetch('CSE180_PACKAGE_ARTIFACT_DIR')
codes = %w[ARCHIVE INTEGRITY PATHS EXTRACTION BUILD].to_h { |key| [key.downcase, ENV.fetch("CSE180_PACKAGE_#{key}_RC").to_i] }
result = { 'schema_version' => 1, 'source_identity' => ENV.fetch('CSE180_PACKAGE_SOURCE_IDENTITY'),
           'extracted_source_identity' => ENV.fetch('CSE180_PACKAGE_EXTRACTED_IDENTITY'),
           'created_at_utc' => Time.now.utc.iso8601, 'archive' => archive,
           'archive_bytes' => File.file?(archive) ? File.size(archive) : 0,
           'archive_sha256' => File.file?(archive) ? Digest::SHA256.file(archive).hexdigest : nil,
           'workspace' => ENV.fetch('CSE180_PACKAGE_WORKSPACE'),
           'extraction' => ENV.fetch('CSE180_PACKAGE_EXTRACTION'),
           'external_mrtp' => ENV.fetch('CSE180_PACKAGE_MRTP'), 'whole_workspace' => true,
           'exclusions_documented' => true, 'regenerable_exclusions' => File.readlines(File.join(dir, 'exclusions.txt'), chomp: true),
           'integrity_verified' => codes['integrity'].zero?,
           'expected_paths_verified' => codes['paths'].zero?,
           'separate_extraction' => codes['extraction'].zero?,
           'source_build_passed' => codes['build'].zero?, 'command_exit_codes' => codes,
           'pass' => codes.values.all?(&:zero?) }
File.write(File.join(dir, 'packaging.json'), JSON.pretty_generate(result) + "\n")
File.write(archive + '.sha256', "#{result['archive_sha256']}  #{File.basename(archive)}\n") if result['archive_sha256']
puts JSON.pretty_generate(result)
exit(result['pass'] ? 0 : 1)
RUBY
