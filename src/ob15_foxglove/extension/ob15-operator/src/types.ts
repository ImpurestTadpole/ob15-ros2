// Message and service shapes of the ob15_interfaces package (src/ob15_interfaces): field names are exactly the .msg / .srv names.
// test/contract.test.ts checks them against those files, so a renamed field breaks the build instead of the robot UI.

export type Status = {
  mode: string; // idle | going_to_zone | navigating | task | stopping
  phase: string;
  zone: string;
  task: string;
  last_error: string;
  detail: string;
  estop: boolean;
  estop_known: boolean;
  remaining_m: number; // NaN when unknown
};

export type Position = {
  name: string;
  x: number;
  y: number;
  yaw_deg: number;
  map_id: string;
  usable: boolean;
  reason: string;
  note: string;
};
export type Positions = { positions: Position[]; current_map: string };

export type TaskInfo = {
  name: string;
  station: string;
  zone: string;
  policy: string;
  task: string;
  duration_s: number;
  runnable: boolean;
  reason: string;
};
export type Tasks = { tasks: TaskInfo[]; current_map: string; problems: string[] };

export type DoTaskRequest = { zone: string; dry_run: boolean; skip_policy: boolean; task: string; waypoint: string };
export type DoTaskResponse = { accepted: boolean; message: string; steps: string[] };
export type SavePositionRequest = { name: string; overwrite: boolean };
export type SaveMapRequest = { name: string; overwrite: boolean };
export type SaveResponse = { ok: boolean; message: string; map_id: string };
export type TriggerResponse = { success: boolean; message: string };

export const TOPICS = {
  status: "/ob15/status",
  positions: "/ob15/positions",
  tasks: "/ob15/tasks",
} as const;
export const SERVICES = {
  doTask: "/ob15/do_task",
  stop: "/ob15/stop",
  savePosition: "/ob15/save_position",
  saveMap: "/ob15/save_map",
} as const;

/** What a service call shows the operator. */
export type Outcome = { ok: boolean; message: string; steps: string[]; at: number };
