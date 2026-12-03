#!/usr/bin/env ruby
# Pure offline CLI-response mocks. No real ROS/timeout command is launched.
require 'json'
require 'tmpdir'
require 'open3'
require 'shellwords'
require 'digest'
require 'time'

helper = File.expand_path('arming.bash', __dir__)
root = Dir.mktmpdir('cse180-f4-prephase-mocks-')
checks = []
[
  ['both_true', 'true', 0, true, 2],
  ['search_false', 'search_false', 1, false, 2],
  ['probe_timeout', 'timeout', 1, false, 1],
  ['untyped_true', 'untyped', 1, false, 1]
].each do |name, behavior, expected_exit, reaches_offset, replies|
  directory = File.join(root, name)
  Dir.mkdir(directory)
  escaped = Shellwords.escape(directory)
  script = <<~BASH
    set -euo pipefail
    source #{Shellwords.escape(helper)}
    timeout() {
      printf '%s\\0' "$@" >> #{escaped}/mock-arguments.nul
      case #{behavior} in
        true) printf 'Boolean value is: True\\n'; return 0 ;;
        search_false)
          if [[ ${7} == /search ]]; then printf 'Boolean value is: False\\n';
          else printf 'Boolean value is: True\\n'; fi
          return 0 ;;
        timeout) return 124 ;;
        untyped) printf 'true\\n'; return 0 ;;
      esac
    }
    arm_f4_parameter_executor #{escaped} /f4_prephase_probe prephase-probe
    arm_f4_parameter_executor #{escaped} /search search
    printf 'offset_after_both_replies\\n' > #{escaped}/mock-offset.txt
  BASH
  stdout, stderr, status = Open3.capture3('bash', '-c', script)
  actual_exit = status.exitstatus
  offset_seen = File.file?(File.join(directory, 'mock-offset.txt'))
  raise "#{name}: wrong exit #{actual_exit}" unless actual_exit == expected_exit
  raise "#{name}: offset ordering failed" unless offset_seen == reaches_offset
  command_receipts = Dir.glob(File.join(directory, '*-armed.command.json')).sort
  raise "#{name}: wrong response count" unless command_receipts.size == replies
  arguments = File.binread(File.join(directory, 'mock-arguments.nul')).split("\0")
  expected_nodes = replies == 2 ? ['/f4_prephase_probe', '/search'] : ['/f4_prephase_probe']
  expected_arguments = expected_nodes.flat_map do |node|
    ['--signal=TERM', '--kill-after=3', '30', 'ros2', 'param', 'get', node, 'use_sim_time']
  end
  raise "#{name}: wrong bounded parameter-get arguments" unless arguments == expected_arguments
  if name == 'probe_timeout'
    reply = JSON.parse(File.read(command_receipts.first))
    raise 'Timeout exit was not retained' unless reply['actual_exit'] == 124
  end
  checks << {name: name, actual_exit: actual_exit, expected_exit: expected_exit,
             mock_parameter_replies: replies, offset_reached: offset_seen,
             expected_offset_reached: reaches_offset, passed: true,
             real_ROS_or_timeout_process_launched: false}
end

result = {utc: Time.now.utc.iso8601(6),
          scope: 'Pure mocked CLI responses and ordering/refusal only; no live executor or F4 acceptance',
          helper_sha256: Digest::SHA256.file(helper).hexdigest,
          checks: checks, all_mock_checks_passed: true,
          runtime_evidence_directory: root,
          actual_ROS_parameter_requests_sent: 0,
          simulation_or_SQL_or_build_or_Git_actions: false}
puts JSON.pretty_generate(result)
