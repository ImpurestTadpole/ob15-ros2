# One status for the whole robot UI (/ob15/status, 2 Hz and on change).
builtin_interfaces/Time stamp
string mode          # idle | going_to_zone | navigating | task | stopping
string phase         # what it is doing now: "driving", or the running task step (go-predock, dock, policy, ...); "" when idle
string zone          # the zone of the current or last request
string task          # the task of the current or last request ("" for a go-to-zone)
string last_error    # the last failure or refusal, with its reason; kept until the next accepted request
string detail        # one line for humans (the source's own message)
bool estop           # the software e-stop is latched
bool estop_known     # false until /e_stop has been heard (then estop is not trustworthy)
float32 remaining_m  # distance still to drive; NaN when unknown
