# State of the mission executive, published at 2 Hz on /mission/status and as the feedback of
# RunMission. The operator console's mission tile, timeline and run lock read it.

std_msgs/Header header

string run_id                 # from the goal (console: YYYYmmdd-HHMMSS-<mission>)
string mission                # mission file id

string STATE_IDLE = "IDLE"
string STATE_WAITING_RUN_START = "WAITING_RUN_START"   # goal accepted, held until RunStart (RoboCommand)
string STATE_RUNNING = "RUNNING"                       # autonomous: the console's run lock applies
string STATE_HOLDING = "HOLDING"                       # SafeHold after a fault, still autonomous
string STATE_SUCCEEDED = "SUCCEEDED"
string STATE_FAILED = "FAILED"
string STATE_ABORTED = "ABORTED"
string state

string task                   # current task name ("" between tasks)
string node                   # current behaviour-tree node or skill feedback, one line
float32 elapsed_s             # since RUNNING
float32 budget_s              # from the goal; 0 = none
string message                # last noteworthy event, one line

TaskStatus[] tasks
