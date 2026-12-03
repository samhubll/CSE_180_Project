# Offline-testable orchestration only. This never rewrites collector evidence.
module FullHistoryClosure
  def self.close(job, minimum_wall_sec:, finalization_grace_sec: 30.0, mission_terminal_status: nil,
                 now: -> { Process.clock_gettime(Process::CLOCK_MONOTONIC) },
                 pause: ->(seconds) { sleep seconds }, progress: -> {},
                 interrupted: -> { nil })
    raise 'Invalid declared history duration/grace' unless
      minimum_wall_sec.is_a?(Numeric) && minimum_wall_sec.finite? && minimum_wall_sec.positive? &&
      finalization_grace_sec.is_a?(Numeric) && finalization_grace_sec.finite? && finalization_grace_sec >= 0
    start = job.began
    deadline = start + minimum_wall_sec
    entered = now.call
    # A closed, same-context failed/cancelled full mission cannot pass. The
    # caller may intentionally stop this cohort early, preserving partial data.
    # Completed/unknown status keeps the independent real declared deadline.
    intentional_failed_terminal = %w[failed cancelled].include?(mission_terminal_status)
    while job.alive? && now.call < deadline && !interrupted.call && !intentional_failed_terminal
      progress.call
      pause.call([0.2, deadline - now.call].min.clamp(0.0, 0.2))
    end
    duration_observed = now.call >= deadline
    # The collector may need a bounded moment to write final evidence and exit.
    close_deadline = [deadline, now.call].max + finalization_grace_sec
    while job.alive? && now.call < close_deadline && !interrupted.call && !intentional_failed_terminal
      progress.call
      pause.call([0.2, close_deadline - now.call].min.clamp(0.0, 0.2))
    end
    partial = job.alive?
    signal_at = partial ? now.call : nil
    signal_reason = if partial
      if interrupted.call
        'explicit_driver_interruption_partial'
      elsif intentional_failed_terminal
        "mission_terminal_#{mission_terminal_status}_intentional_partial"
      else
        'declared_history_deadline_and_finalization_grace_exhausted_partial'
      end
    end
    # TERM requests the collector's existing interrupted/partial finalization;
    # OwnedJob still owns bounded escalation/reaping. Do not relabel its exit.
    job.stop('TERM', 30) if partial
    ended = now.call
    {
      protocol: 'full-history-closure-v1', cohort_start_monotonic_sec: start,
      declared_minimum_wall_sec: minimum_wall_sec, declared_deadline_monotonic_sec: deadline,
      closure_entered_monotonic_sec: entered, closure_finished_monotonic_sec: ended,
      waited_wall_sec: ended - entered, observed_elapsed_wall_sec: ended - start,
      declared_duration_observed_before_signal: duration_observed,
      finalization_grace_sec: finalization_grace_sec,
      partial_termination_requested: partial, termination_signal: partial ? 'TERM' : nil,
      signal_requested_monotonic_sec: signal_at, termination_reason: signal_reason,
      explicit_driver_interruption: interrupted.call, mission_terminal_status: mission_terminal_status,
      intentional_failed_mission_partial: partial && intentional_failed_terminal,
      cohort_exit_observed: job.poll, owner_still_alive: job.alive?,
      collector_metadata_rewritten: false, missing_counts_overridden: false,
      collection_or_acceptance_pass_claimed: false
    }
  end
end
