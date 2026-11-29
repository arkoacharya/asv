# One task of a mission run, as the mission executive reports it (asv_mission, T-701).

string id                     # task id from the mission file, e.g. "T1_entry", "T3"
string name
string tier                   # none | core | advanced | disruptive (attempted tier)

string STATE_PENDING = "PENDING"
string STATE_RUNNING = "RUNNING"
string STATE_SUCCEEDED = "SUCCEEDED"
string STATE_FAILED = "FAILED"
string STATE_SKIPPED = "SKIPPED"      # dropped by the time-budget manager or a fallback (R5)
string STATE_ABORTED = "ABORTED"
string state

string detail                 # one line: why it failed, which fallback rung, what was reported
