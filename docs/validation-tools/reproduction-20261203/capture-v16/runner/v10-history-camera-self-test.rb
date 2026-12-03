# Pure simulated-time orchestration fixtures; never spawns processes or ROS.
require 'json'
source = File.join(__dir__, 'capture.rb')
eval(File.read(source).split('# Do not run this template until', 2).first, TOPLEVEL_BINDING, source)
class MockHistoryClock
  attr_accessor :time
  def initialize(time); @time = time; end
end
class MockHistoryJob
  attr_reader :began, :signals
  def initialize(clock, began:, natural_exit:, exit_code: 0, stubborn: false)
    @clock, @began, @natural_exit, @exit, @stubborn = clock, began, natural_exit, exit_code, stubborn
    @signals, @terminated = [], false
  end
  def alive?; !@terminated && @clock.time < @natural_exit; end
  def poll; alive? ? nil : @exit; end
  def stop(signal, grace)
    @signals << {signal: signal, at: @clock.time, grace: grace}
    unless @stubborn; @terminated = true; @exit = 143; end
  end
end
checks = []
check = ->(name, truth) { raise "FAILED #{name}" unless truth; checks << {name: name, passed: true} }
run = lambda do |entered:, natural_exit:, exit_code: 0, cancellation: nil, stubborn: false, terminal_status: nil|
  clock = MockHistoryClock.new(entered)
  job = MockHistoryJob.new(clock, began: 100.0, natural_exit: natural_exit, exit_code: exit_code, stubborn: stubborn)
  receipt = FullHistoryClosure.close(job, minimum_wall_sec: 1800.0,
    now: -> {clock.time}, pause: ->(seconds) {raise 'negative sleep' if seconds.negative?; clock.time += seconds},
    interrupted: -> {cancellation}, mission_terminal_status: terminal_status)
  [receipt, job]
end
r,j=run.call(entered:110.0,natural_exit:1901.0,terminal_status:'completed')
check.call('completed mission waits real cohort deadline then natural closure',r[:waited_wall_sec]>=1791.0&&j.signals.empty?&&r[:cohort_exit_observed]==0)
check.call('natural closure remains no collection/acceptance claim',r[:collection_or_acceptance_pass_claimed]==false&&r[:missing_counts_overridden]==false&&r[:collector_metadata_rewritten]==false)
r,j=run.call(entered:110.0,natural_exit:Float::INFINITY)
check.call('hung cohort TERM only after1800 duration plus30 finalization',j.signals.one?&&j.signals[0][:signal]=='TERM'&&j.signals[0][:at]>=1930.0&&r[:declared_duration_observed_before_signal])
check.call('TERM remains explicit partial with actual nonzero exit',r[:partial_termination_requested]&&r[:cohort_exit_observed]==143&&r[:termination_reason].end_with?('_partial'))
r,j=run.call(entered:110.0,natural_exit:110.0,exit_code:1)
check.call('already failed history is not re-signalled or relabelled',j.signals.empty?&&r[:cohort_exit_observed]==1&&!r[:declared_duration_observed_before_signal])
r,j=run.call(entered:2100.0,natural_exit:1900.0)
check.call('already complete history does not wait or signal',j.signals.empty?&&r[:waited_wall_sec]==0.0&&r[:cohort_exit_observed]==0)
r,j=run.call(entered:110.0,natural_exit:Float::INFINITY,cancellation:'INT')
check.call('explicit cancellation bounded early partial separately recorded',j.signals[0][:at]==110.0&&r[:explicit_driver_interruption]=='INT'&&!r[:declared_duration_observed_before_signal]&&r[:partial_termination_requested])
r,j=run.call(entered:110.0,natural_exit:1901.0,exit_code:2)
check.call('nonzero natural finalization preserved',j.signals.empty?&&r[:cohort_exit_observed]==2)
r,j=run.call(entered:2000.0,natural_exit:Float::INFINITY,stubborn:true)
check.call('unreaped history remains explicitly alive/nonpassing',r[:owner_still_alive]&&r[:cohort_exit_observed].nil?&&r[:partial_termination_requested])
%w[failed cancelled].each do |status|
  r,j=run.call(entered:110.0,natural_exit:Float::INFINITY,terminal_status:status)
  check.call("closed #{status} mission intentionally TERM partial without1800 delay",j.signals.one?&&j.signals[0][:at]==110.0&&r[:intentional_failed_mission_partial]&&r[:cohort_exit_observed]==143&&r[:termination_reason]=="mission_terminal_#{status}_intentional_partial"&&!r[:declared_duration_observed_before_signal])
end
r,j=run.call(entered:110.0,natural_exit:1901.0,terminal_status:'unverified')
check.call('unknown terminal cannot take early failed shortcut',j.signals.empty?&&r[:waited_wall_sec]>=1791.0&&!r[:intentional_failed_mission_partial])
metadata=JSON.parse(File.read('/tmp/cse180-validation/20261202-camera-v5-stationary-01/camera/manifest.json'))
check.call('actual closed V5 relevant QoS/accounting accepted without other defaults equality',camera_v5_accounting!(metadata))
mutations={
 'missing actual QoS'=>->(x){x.delete('RGB_subscription_qos')},
 'actual best effort refused'=>->(x){x['RGB_subscription_qos']['actual']['reliability']='best_effort'},
 'actual depth5 refused'=>->(x){x['RGB_subscription_qos']['actual']['depth']=5},
 'wrong actual readback source refused'=>->(x){x['RGB_subscription_qos']['actual_source']='assumed'},
 'inherited future RGB pending refused'=>->(x){x['future_rgb_pending_at_finish']=1}
}
mutations.each do |name,mutate|
  x=Marshal.load(Marshal.dump(metadata));mutate.call(x);refused=false
  begin;camera_v5_accounting!(x);rescue StandardError;refused=true;end
  check.call(name,refused)
end
puts JSON.pretty_generate({scope:'Pure closure/QoS static checks only; simulated job clock, no process/ROS/Gazebo invocation',checks:checks.size,passed:true,results:checks,full_driver_runtime_validated:false})
