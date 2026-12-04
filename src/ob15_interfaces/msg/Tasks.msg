# The tasks the operator can choose from (/ob15/tasks, latched; re-published when the map or the task file changes).
ob15_interfaces/TaskInfo[] tasks
string current_map   # the map id the check used ("" = could not be told)
string[] problems    # entries of tasks.yaml that were ignored, and why
