# Positive fault startup failures

Both initial current9df attempts exited1 and earn no acceptance credit. Their
closed evidence remains separate from any later retry. No main Search source
or fault pass criteria changed.

- F3 recorded two fresh real positive images (20642400000000 and
  20642901000000ns), then its adapted validation helper raised `NameError`
  while verifying the owned depth relay: the executable check used an
  undefined `pid` rather than the already verified process row. Search had
  not started and the relay had not been stopped.
- F4 recorded six real positive detector samples but its prephase collector
  had received RGB for only the last relevant source,20702400000000ns. Its
  actual matched positive count was1, below the required2. Dynamic TF was
  withheld from the isolated receivers and the static optical mount was
  available. The prephase correctly refused to proceed; the TF relay and
  recovery mission never started. The five earlier detector samples predated
  the collector's first received RGB.

Root verified closure before reviewing results: F3 had60 exact PID/start
tokens retired and55selected inodes with no writable descriptors; F4 had53
tokens and49inodes. Both outer owners reported zero survivors. No SQL was
opened. No robot motion was commanded by either failed attempt; F4's Search
ran only in perception mode.

The targeted retries will fix the F3 variable binding and establish F4
collector/Search service readiness before counting its six detector samples.
Two matched positive images, historical-TF rejection and all original cleanup
and recovery conditions remain required. Those fixes and retries are pending
at this record's creation.

[Exact results, closed-file hashes and artifact paths](data/depth10-positive-fault-startup-failures-20261203.json).
