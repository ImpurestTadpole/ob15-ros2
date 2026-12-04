# One saved position (a row of /ob15/positions).
string name
float32 x
float32 y
float32 yaw_deg
string map_id        # the map it was saved on ("" = saved before maps were tracked)
bool usable          # can the robot drive there on the map loaded now
string reason        # when not usable: why
string note
