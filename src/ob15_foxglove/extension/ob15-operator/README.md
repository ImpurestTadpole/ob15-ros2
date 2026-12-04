# OB15 Operator (Foxglove extension panel)

One panel for the OB15 on the Foxglove desktop app (3.7): status, e-stop, STOP, saved positions (dropdown + GO TO POSITION + SAVE POSITION HERE),
tasks (dropdown + PLAN + START with a confirm), SAVE MAP, and the last reply / error. It replaces typing JSON into the raw buttons.

It uses only what `ob15_foxglove`'s bridge already exposes (topics `/ob15/status`, `/ob15/positions`, `/ob15/tasks`; services `/ob15/do_task`,
`/ob15/stop`, `/ob15/save_position`, `/ob15/save_map`). It cannot clear the e-stop and cannot drive: the robot makes every safety decision, the panel only
greys out what the robot would refuse (and shows the robot's reason).

## Install (on the laptop that runs Foxglove)

1. Get `ob15.ob15-operator-0.1.0.foxe` (built by `npm run package`).
2. Foxglove: drag the `.foxe` file onto the Foxglove window (or Extensions > Install local extension).
3. Connect to the robot with the Foxglove WebSocket connection (`ws://<robot>:8766`), launched with `interact` / `drive` / `tasks` (service calls need one of them).
4. Add panel > **OB15 Operator** (put it on the Navigate & Tasks tab next to the 3D view).

## Develop

    npm install
    npm test            # logic + the contract with src/ob15_interfaces (field names of the .msg/.srv files)
    npm run typecheck
    npm run package     # -> ob15.ob15-operator-<version>.foxe

`test/contract.test.ts` reads `../../ob15_interfaces` (or `OB15_INTERFACES=/path/to/ob15_interfaces`): rename a field in a `.srv` and the build fails here.
Design: `src/logic.ts` (all decisions, no React), `src/api.ts` (service calls: never throw, 20 s timeout, 130 s for SAVE MAP), `src/Panel.tsx` (view).
