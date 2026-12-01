#!/usr/bin/env bash
# Build/check the current source, then require observed scenario artifacts.
# This command never substitutes a smoke run for a full-mission record.
set -uo pipefail
project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
mode=full
evidence_dir="$project_dir/docs/acceptance-evidence"
output_dir="$project_dir/setup-logs/acceptance/$(date -u +%Y%m%dT%H%M%SZ)"
evaluate_only=false
while (($#)); do
  case "$1" in
    --full) mode=full; shift ;;
    --automated) mode=automated; shift ;;
    --evidence-dir) evidence_dir=$2; shift 2 ;;
    --output-dir) output_dir=$2; shift 2 ;;
    --evaluate-only) evaluate_only=true; shift ;;
    *) printf 'Usage: %s [--full|--automated] [--evidence-dir DIR] [--output-dir DIR] [--evaluate-only]\n' "$0" >&2; exit 2 ;;
  esac
done
mkdir -p -- "$evidence_dir" "$output_dir"
evidence_dir=$(realpath -- "$evidence_dir")
output_dir=$(realpath -- "$output_dir")
export CSE180_ACCEPTANCE_ROOT="$project_dir"
export CSE180_ACCEPTANCE_EVIDENCE="$evidence_dir"
export CSE180_ACCEPTANCE_OUTPUT="$output_dir"
export CSE180_ACCEPTANCE_IDENTITY_BEGIN
CSE180_ACCEPTANCE_IDENTITY_BEGIN=$(ruby "$project_dir/scripts/acceptance-results.rb" --identity)
if [[ "$evaluate_only" != true ]]; then
  printf 'Building the current checkout and running fresh scoped package checks.\n'
  timeout --signal=TERM --kill-after=10 "${CSE180_BUILD_TIMEOUT_SEC:-1800}" \
    bash "$project_dir/scripts/project.sh" build >"$output_dir/build.log" 2>&1
  build_rc=$?
  # The sourced environment is needed even when a failed build leaves useful
  # diagnostic checks available. No existing install tree certifies extraction.
  set +u
  source "$project_dir/scripts/ros-env.bash" >"$output_dir/environment.log" 2>&1
  environment_rc=$?
  set -u
  test_rc=125
  search_result_rc=125
  detector_result_rc=125
  install_rc=125
  for pending_log in package-tests search-tests detector-tests; do
    printf 'NOT RUN: project environment is not yet verified.\n' >"$output_dir/$pending_log.log"
  done
  if ((environment_rc == 0)); then
    (
      cd -- "$CSE180_WS" || exit 125
      AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 timeout --signal=TERM --kill-after=10 \
        "${CSE180_TEST_TIMEOUT_SEC:-900}" python3 -m colcon test \
        --packages-select search detector --return-code-on-test-failure \
        --event-handlers console_direct+
    ) >"$output_dir/package-tests.log" 2>&1
    test_rc=$?
    python3 -m colcon test-result --test-result-base "$CSE180_WS/build/search/test_results" \
      --verbose >"$output_dir/search-tests.log" 2>&1
    search_result_rc=$?
    python3 -m colcon test-result --test-result-base "$CSE180_WS/build/detector" \
      --verbose >"$output_dir/detector-tests.log" 2>&1
    detector_result_rc=$?
    (
      set -e
      ros2 pkg executables search
      ros2 pkg executables detector
      test -x "$CSE180_WS/install/search/lib/search/search"
      test -x "$CSE180_WS/install/search/lib/search/navigator_worker"
      test -x "$CSE180_WS/install/search/lib/search/score_mission"
      test -x "$CSE180_WS/install/search/lib/search/coverage_map"
      test -x "$CSE180_WS/install/detector/lib/detector/detector"
      test -f "$CSE180_WS/install/search/share/search/config/people.rviz"
      test -s /opt/cse180-models/yolov8n.pt
      sha256sum /opt/cse180-models/yolov8n.pt
      ros2 pkg prefix navigation
      ros2 pkg prefix nav2_msgs
    ) >"$output_dir/installed-resources.log" 2>&1
    install_rc=$?
  fi
  export CSE180_ACCEPTANCE_BUILD_RC="$build_rc"
  export CSE180_ACCEPTANCE_ENV_RC="$environment_rc"
  export CSE180_ACCEPTANCE_TEST_RC="$test_rc"
  export CSE180_ACCEPTANCE_SEARCH_RC="$search_result_rc"
  export CSE180_ACCEPTANCE_DETECTOR_RC="$detector_result_rc"
  export CSE180_ACCEPTANCE_INSTALL_RC="$install_rc"
  ruby - "$project_dir" <<'RUBY'
root = ARGV.shift
require File.join(root, 'scripts/acceptance-results.rb')
out = ENV.fetch('CSE180_ACCEPTANCE_OUTPUT')
evidence = ENV.fetch('CSE180_ACCEPTANCE_EVIDENCE')
workspace = File.expand_path('../..', root)
codes = %w[BUILD ENV TEST SEARCH DETECTOR INSTALL].to_h do |name|
  [name.downcase, ENV.fetch("CSE180_ACCEPTANCE_#{name}_RC").to_i]
end
identity_stable = ENV.fetch('CSE180_ACCEPTANCE_IDENTITY_BEGIN') == source_identity
codes['source_identity_unchanged'] = identity_stable
write_json(File.join(out, 'command-results.json'), codes)
build_status = codes['build'].zero? && identity_stable ? 'PASS' : 'FAIL'
write_json(File.join(evidence, 'A1.json'), record('A1', build_status, 'build-tests',
  "Documented build exit #{codes['build']}", [File.join(out, 'build.log'), File.join(out, 'command-results.json')], codes))
paths = Dir.glob(File.join(workspace, 'build/search/test_results/**/*.xml')) +
        Dir.glob(File.join(workspace, 'build/detector/**/pytest*.xml'))
test_pass = identity_stable && %w[build env test search detector].all? { |name| codes[name].zero? }
summary = {}
begin
  summary = xml_test_summary(paths)
  test_pass &&= summary['tests'].positive? && summary['failures'].zero? && summary['errors'].zero?
rescue StandardError => error
  summary['parse_error'] = error.message
  test_pass = false
end
%w[A2 B1 C1 C2 C3].each do |gate|
  required_test = gate.start_with?('C') ? 'test_mission' : 'test_perception'
  required_test = 'test_coverage_plan' if gate == 'A2'
  test_xml = paths.select { |path| File.basename(path).include?(required_test) }
  gate_pass = test_pass && !test_xml.empty?
  record_paths = %w[package-tests.log search-tests.log detector-tests.log command-results.json].map { |name| File.join(out, name) }
  record_paths.concat(test_xml)
  write_json(File.join(evidence, "#{gate}.json"), record(gate, gate_pass ? 'PASS' : 'FAIL',
    'build-tests', "Fresh scoped checks; #{required_test} XML #{test_xml.empty? ? 'missing' : 'present'}. " +
    "#{summary.fetch('tests', 0)} cases, #{summary.fetch('failures', '?')} failures, " +
    "#{summary.fetch('errors', '?')} errors, #{summary.fetch('skipped', '?')} explicit skips.",
    record_paths, summary.merge(codes)))
end
resource_log = File.join(out, 'installed-resources.log')
File.write(resource_log, 'Environment could not be sourced; resources unverified.') unless File.exist?(resource_log)
write_json(File.join(evidence, 'A3.json'), record('A3', codes['install'].zero? && identity_stable ? 'PASS' : 'BLOCKED',
  'build-tests', "Installed resource/model check exit #{codes['install']}", [resource_log], codes))
RUBY
fi
ruby "$project_dir/scripts/acceptance-results.rb" --mode "$mode" \
  --evidence-dir "$evidence_dir" --output-dir "$output_dir"
