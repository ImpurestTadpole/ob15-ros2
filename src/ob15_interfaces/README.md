# ob15_interfaces

Typed messages for operating the OB15 from a UI (used by `ob15_foxglove`'s `ob15_api` node): `msg/Status` (`/ob15/status`), `msg/Zones` (`/ob15/zones`), `msg/Tasks` + `msg/TaskInfo` (`/ob15/tasks`), `msg/Positions` + `msg/Position` (`/ob15/positions`), `srv/DoTask` (`/ob15/do_task`), `srv/SavePosition` (`/ob15/save_position`), `srv/SaveMap` (`/ob15/save_map`).
`/ob15/stop` is a plain `std_srvs/Trigger`. See `ob15_foxglove/README.md`, "The simple operator interface".
Build: `colcon build --packages-select ob15_interfaces` (before `ob15_foxglove`), then `source install/setup.bash`.
