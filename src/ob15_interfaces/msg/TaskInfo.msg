# One task the operator can start (a row of /ob15/tasks).
string name          # what is chosen: "blockpass"
string station       # the predefined location it runs at (predock + signature)
string zone          # the zone of that station
string policy        # policy profile
string task          # the text given to the policy
float32 duration_s   # how long the policy runs
bool runnable        # can it run on the map loaded now (station taught, profile exists, predock recorded on this map)
string reason        # when not runnable: why
