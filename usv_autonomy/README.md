# USV autonomy v2

Task workflow is implemented by BehaviorTree.CPP in `usv_autonomy_bt/trees`.
This package supplies single-writer lifecycle/checkpoint primitives, an
independent output-gate process, a read-only FCU authority adapter and maritime
history evaluation. It does not embed navigation workflow in a dispatcher.

## Processes and interfaces

| Process | Input / API | Output |
| --- | --- | --- |
| `mission` | `autonomy/manage` (`ManageMission`), `manage_task` (`ManageTask` Action), task-BT and Nav2 contract services | `autonomy/state`, `autonomy/permit`, `task_progress`, native navigation Actions |
| `task_tree` (`usv_autonomy_bt`) | state snapshots, `trees/task.xml` | bounded primitive calls and `autonomy/bt_heartbeat` |
| `motion_gate` | identity-bound commands, permit, FCU authority, direct odometry / raw radar sector / point cloud / emergency inputs, BT heartbeat | `control/actuator_command`, `autonomy/safety`, `autonomy/gate_state` |
| `regular_safety` | odometry pose/covariance and configured `health/input` sources | `autonomy/regular_safety`, with stable recovery and capability/speed restrictions |
| `maritime_rules` | complete stamped `SituationReportArray` | aggregate `autonomy/maritime` decision |
| `authority_adapter` | `mavros/state` | `control/authority`; never arms or switches FCU mode |

All relative names are scoped by vessel namespace. TF in the launch file is
remapped to the vessel's `tf`/`tf_static`. Radar is transformed into the base
frame at observation time; missing TF, nonfinite data and oversized input make
observations invalid. The raw `RadarSector` is the primary independent input
because it publishes continuously (an empty sector means clear), while the
filtered point cloud only appears when there are returns. `require_radar=false` is for tests/deployments with
an explicitly different independent protection input, not the normal profile.

## Launch

After the v2 overlay is built into the workspace `install/` prefix and sourced:

```bash
ros2 launch usv_autonomy autonomy.launch.py \
  namespace:=usv_1 nav2_params:=/absolute/path/to/radar_nav2_param.yaml
```

The launch owns planner, controller, navigator and Wait-only behavior server.
Localization, map/keepout data, TS services, odometry, radar, maritime situation
assessment and FCU state are deployment inputs. Do not also launch the old
Nav2 stack or a bare-Twist actuator bridge. V2 bypasses the old smoother chain;
identity and epoch reach the command producer and final gate directly.

The current simulator entry is
`ros2 launch usv_sim_full CCS_Certified_Simulation_Environment.launch.py`.
CCS enables v2 and the managed RViz panel by default, preserving the existing
three-vision/mmwave scene, localization/map readiness and PID parameters.
Its optional simulation controls begin in manual authority; click the panel's
simulation-autonomy button before starting a task. Disabling
`enable_autonomy_test_controls` requires an external authority source.
Generic `nav2_sim_full_bringup` remains opt-in with `autonomy_v2:=true`.
The Gazebo thrust bridge is not a real-FCU neutral-thrust implementation.

The RViz panel and waypoint tool are documented in
[`nav2_rviz_plugins/README.md`](../nav2_rviz_plugins/README.md).
Simulation test inputs use separate blockers and a startup-read-only enable
flag; they never publish over the real maritime or regular-safety decision.

## Management

Read `autonomy/state` to obtain `boot_id` and optionally `revision`. Every
`ManageMission`/`ManageTask` request must name that boot; `request_id` is an
idempotency key and cannot be reused with a different payload. Map-frame
poses require unit quaternions. Example (replace `BOOT`):

```bash
ros2 service call /usv_1/autonomy/manage usv_interfaces/srv/ManageMission \
"{command: start, request_id: route-001-start, expected_boot_id: BOOT,
  task_id: route-001, mode: NAVIGATION, waypoint_policy: REQUIRED,
  goals: [{header: {frame_id: map}, pose: {position: {x: 20.0, y: 0.0},
    orientation: {w: 1.0}}}]}"
```

- `start`/`switch`: 202 acknowledges an accepted transition, not physical task
  completion. Watch the state and `task_progress` for activation/completion.
  Navigation goals do not implicitly leave HOLD (including legacy goal inputs).
  Select NAVIGATION explicitly and wait for old-execution cleanup before starting
  a navigation task. RViz goals in HOLD only edit draft waypoints.
- `pause`/`resume`: explicit user intent. Automatic risk/health recovery never
  writes RUN intent over a manual pause.
  Resume returns 409 with concrete admission/exit obstacles, or 202 while an
  old execution is still exiting. A resolved cancel timeout can only be cleared
  by explicit resume after complete exit evidence; other faults remain latched.
- `stop`: terminal cancellation; resume is refused. A new run needs a new ID.
- `resume_task`: selects a stored suspended task, preserving original goals,
  progress, HOLD anchor and budget. Restarted tasks require this explicit step.
- `resume_navigation`: switches to the navigation route saved when entering
  HOLD in PAUSE, preserving goals/progress/budgets. Explicit `resume` is required
  before it executes. Falls back to the latest resumable
  navigation task for older records. If no resumable source exists, selects a
  paused, empty navigation context instead of resuming an unrelated route.
  This context cannot Continue; set a goal or start a new route after selection.
  Creating a runnable route remains an explicit start, not an effect of the mode button.
- Switching back to an existing HOLD associated with that navigation task selects
  it in PAUSE, preserving options, return count, elapsed time and budget, but
  explicitly updates the anchor from this mode-entry request. `use_current_pose`
  captures a fresh current pose on every entry; false selects a manual map point.
  Continue and stored-task resume do not recapture the anchor. Retransmitting one
  request ID cannot capture a different anchor.
- `reset_fault`: only succeeds after all execution/gate/producer evidence is
  quiet. It does not replenish budgets or resolve uncertain persistence.
- `DOCK` / `UNDOCK` use the reserved task-tree interfaces to call the
  `usv_docking/action/Dock` / `usv_undocking/action/Undock` servers. `ManageMission`
  accepts exactly one map-frame `goals` pose; loop execution is rejected.
  `ManageTask` also accepts `task.mode=BERTHING`, `task.berthing.operation=DOCK`
  or `UNDOCK`, `dock_pose` as the final target and `dock_id` as the berth identifier.
  The stored/task-tree mode is normalized to DOCK or UNDOCK. `executor_plugin`
  and `resume_phase` remain reserved and must be empty. Resume replans from the
  measured current pose using the original target; it does not restore an internal
  algorithm phase.
- The BT v2 RViz panel's `DOCK` / `UNDOCK` buttons send `switch` with
  `mode=DOCK` or `UNDOCK` and no goals. This selects a paused context and
  cancels the old execution through the normal handoff; it never sends an Action
  or resumes a previous target. Click **靠离泊打点** and drag a map target; the
  dedicated `USV Berthing Goal` tool publishes `/autonomy/berthing_goal_pose`
  and the panel submits a single-target DOCK/UNDOCK `start` request. The
  dedicated tool never edits navigation waypoints, speed, policy or looping.
  Session resume with no target returns 409. As a fallback, a pose on
  `/autonomy/goal_pose` is also consumed while a berthing mode is paused, and
  the old waypoint-table editor is not used for berthing. Navigation waypoints
  are independent.
- The panel also has a simulation-only **改变船位置** button. It selects the
  dedicated RViz pose tool publishing `/<vessel>/sim/initialpose`; releasing a
  drag stops current tasks and moves the Gazebo boat through `pose_placement`.
  The button is disabled when `Simulation Tests` is false.
- Build `usv_berthing_support`, `usv_docking` and `usv_undocking` before using these branches. The default
  names resolve under the vessel namespace: `dock`, `undock`,
  `docking_bridge/status`, `undocking_bridge/status`. Override `dock_action`,
  `undock_action`, `dock_status_topic`, `undock_status_topic` for other deployments;
  `berthing_timeout` defaults to 300 seconds. The action server and a fresh,
  active, input-ready orchestrator heartbeat must exist before admission, otherwise
  the request returns 501 without replacing the active task.
- Managed Gazebo bringup (`usv_bringup` navigation with `autonomy_v2=true`)
  now starts both backends by default (`launch_berthing=true`). For a standalone
  `autonomy.launch.py`, explicitly set `launch_berthing:=true` together with
  `simulation_thrusters:=true` or `simulation_backend:=true`. Do not additionally
  start the standalone docking/undocking launches: their default output topics
  target actuators directly.
- Modular `usv_bringup` navigation defaults to `berthing_map_source=auto`:
  simulation launches a live **Gazebo collision-geometry** map at 0.10 m on
  `/<vessel>/docking/planning_map`, shared by Dock and Undock. It is simulation
  truth, not sensor reconstruction. The same main RViz displays this input;
  no trial script, saved snapshot, extra RViz, or precomputed test route is used.
  The whole-system launch owns startup/shutdown. See
  [地图接入说明](../../../docs/BERTHING_MAP_INTEGRATION.md).
  Non-simulation `auto` retains sensor fusion. A direct `autonomy.launch.py`
  invocation retains its previous `sensor` default; explicitly request `auto`
  for simulation collision maps.
- `berthing_map_source=sensor` selects previous chart+LiDAR fusion;
  `provided` uses `berthing_map_topic` (default `/map`). The existing
  `berthing_sensor_map=false` still selects the provided map under `auto`/`sensor`.
  Collision-map mode keeps measured evidence on the separate sensor topic,
  prohibits unknown-as-free, and uses a default 3 s map-age limit. Capture stamps
  are never refreshed merely by republishing; request/TF/geometry failures do
  not fall back to the coarse chart. `berthing_world_name` can select a world;
  empty requires exactly one running world. This backend builds a persistent
  native read-only client against Harmonic's `libgz-transport13-dev`; it does not
  use Python Transport RPC. Initial discovery has a separate bootstrap budget;
  map freshness is still checked against the conservative request-start stamp.
  Both algorithms consume real joint
  feedback on `/model/<vessel>/joint_state`. A GZ-to-ROS bridge forwards actual
  `/vrx/contacts` events to `/<vessel>/berthing/contacts`, preserving required
  contact monitoring. Planning and tracking paths are published by the backend on
  the docking/undocking `path` and `trajectory` topics.
  The measured 0.05 m/s and 0.05 rad/s stop criteria remain; the handoff allows
  120 wall seconds because slow Gazebo simulation can advance only ~6 physics
  seconds during the previous 30-second limit. Terminal codes/messages also
  appear in `autonomy/state.reason` and `task_progress`.
  The orchestrators keep STOP during planning, trajectory fitting and input
  refresh, and select the algorithm source only after a matching-run TRACKING
  status. The arbiter's short candidate watchdog therefore starts when the
  controller is ready to produce commands; planning/input failures remain bounded
  by the existing start and total Action timeouts.
- Managed backend arbiters publish only private candidates. The existing
  `cmd_vel_to_thruster` bridge remains the **single final actuator publisher**;
  in DOCK/UNDOCK it selects the current backend's atomic four-channel sample.
  Output requires matching current execution/attempt/epoch identities, an active
  MotionPermit, fresh independent GateState permission, a live gate command,
  a matching orchestrator run token and fresh odometry. Revocation, stale data,
  overspeed or invalid/out-of-range candidates produce zero output. Navigation
  continues to use the existing velocity controller. This launch path supports
  the managed Gazebo backend; real-vessel actuator arbitration requires its own
  deployment integration. Each backend Action task_id is the unique execution
  token; the business task ID remains in autonomy/state and task_progress.
- Pause, stop, safety preemption and authority loss cancel the active berthing
  goal, including late acceptance. Cleanup requires both the Action terminal
  result and a later matching-task orchestrator heartbeat proving no active goal,
  no active algorithm, STOP source and zero arbiter output. Failure/stale status
  blocks execution. The packaged `cancel_timeout` is 10 seconds, covering the
  backend's default 5-second cancellation bound. Missing exit evidence leaves
  the existing cancel-timeout fault latched. Success requires both the ROS succeeded status and result success/code=0.
- `SURVEY` runs FollowReferencePath lawnmower surveying (default geometry from
  `survey.*` parameters, or `goals` as an explicit reference path). Wait timeout /
  stuck / `MANUAL_HANDOVER` latches `maritime_handover` so `MaritimeManualTakeover`
  preempts the survey branch. Events append to
  `~/.ros/survey_journals/<run_id>.jsonl` with a `*_summary.json` skip summary.

An independent child Action GetResult watcher continues collecting terminal
results after BT halt, using exact UUID and execution/attempt/epoch identities.
The sender reserves and registers the actual wire UUID before sending the goal,
so collection does not depend on the BT receiving the SendGoal acknowledgement.
UNKNOWN results and UUID-specific cancellation are retried at bounded intervals
to cover a goal accepted after its BT acknowledgement deadline or an early cancel.
Unknown results and cancellation acknowledgements are not exit evidence.
If registration acknowledgement times out before `async_send_goal` was called,
the sender reports exact `not_sent` evidence; an accepted Goal cannot be retired
this way, and a tombstone rejects any delayed registration of that same send.
Navigation admission also requires a fresh ACTIVE `bt_navigator/get_state`
response (`navigation_backend` blocker while unavailable).

Regional HOLD returns stop as soon as fresh position is within the inner
radius; they do not wait for Nav2's point/yaw goal checker. Each completed
return revokes/cancels the old execution and resumes region monitoring. The
anchor and cumulative retry budget persist; a normal return is not a retry.

`autonomy/hold_region` publishes a transient-local MarkerArray at 5 Hz: green inner
circle, orange outer circle, anchor and radius text. It uses the selected task's
saved anchor/options, remains visible while paused/suspended and deletes its four
markers when leaving HOLD or ending the task. CCS adds its RViz display automatically.

The VO planner throws a typed `PlannerTransientException` for explicitly missing/
stale COLREGS snapshots and service timeouts. The planner server returns
`usv_retryable=true`; navigation stops, proves exit and uses bounded Wait recovery.
Malformed or mismatched responses and inescapable decisions remain nonretryable.

`REQUIRED` navigates and confirms goals individually. `VIA` uses native
NavigateThroughPoses with transactional passed-goal commits before filtering;
the final goal is always explicitly confirmed. `via_radius` defaults to 8 m.
Looping stores a lap number and preserves task-level retry totals. Speeds are
nonnegative limits; zero/empty uses configured safe speed.

`ManageTask` and the `ExecuteAutoTask` compatibility adapter convert geographic
waypoints through the actual `fromLL` localization service. Conversion is
bounded and never invents a second map origin. The compatibility Action's
result acknowledges management (202/200); physical completion is reported on
`task_progress`. Use the v2 management API when boot fencing is required.

## HOLD and safety

### Stand-on route / physical occupancy separation

`left_crossing_stand_on=true` no longer hides the selected target from the
public global costmap. `TSProjectionLayer` always renders tracked occupancy;
the legacy `stand_on_policy_topic` parameter is accepted but has no masking effect.

On stand-on entry, mission freezes the latest approved normal-navigation `plan`
for that task/leg/lap and target. `StandOnPath` retrieves it through the
execution/attempt/epoch-scoped `autonomy/stand_on_path` service. The stand-on trees
follow that geometry without periodic GridBased replanning or an obstacle-free
copy of the map. VIA intermediate-point confirmations remain active.

An initial reference must be no older than `stand_on_path_max_age` (default 10 wall
seconds), finite, in the expected frame and end at the selected goal. If absent
or mismatched, `stand_on_reference` inhibits motion; no straight-line fallback is
invented. The frozen route is not reused for another task, lap, REQUIRED leg or
target. A retry may trim a traversed prefix, never create a new bypass segment.

Public static/dynamic obstacles, local-controller footprint collision checks,
independent radar protection, authority/health admission and maritime
wait/takeover remain in force. A new obstacle on the frozen route can stop
execution rather than silently reroute during stand-on. This simulation policy
is not a certification of full COLREGS or real-vessel collision avoidance.

Regular safety and independent emergency protection publish separate
constraints. The task service and final gate merge them by capability
intersection and minimum speed, not by latest-writer-wins. Localization
covariance/validity/age is monitored by default. Additional GNSS, perception
or environment monitors publish `NavigationInputState` on `health/input`;
enable the comma-separated source names in `required_health_sources`.
A missing/invalid/stale enabled source inhibits navigation and HOLD until
stable recovery; source status enums are never guessed from raw device bytes.

HOLD is regional: inside the outer boundary use neutral thrust, outside it
plan a return to the saved anchor, then stop. Inner radius must cover the
configured navigation goal tolerance. Return timeout, per-return and task
budgets bound failure recovery; duration counts active HOLD time. It is not
continuous dynamic positioning or a hard geofence.

Maritime waiting always means neutral propulsion and permitted drift. Waiting
targets persist across rule-process restart; missing targets, invalid CPA,
invalid assessment and ID changes cannot silently clear them. A passed,
separating target must remain beyond the configured release range for the
clear interval. There is no speculative thrust pulse to test resumption.
After release, normal planning is rerun from actual position.

Final `ActuatorCommand` distinguishes DISABLED, NEUTRAL and VELOCITY_CONTROL.
NEUTRAL must bypass speed/yaw PID; DISABLED means release the autonomous FCU
channel. The included Gazebo bridge writes simulated thrust. Actual FCU input
selection, neutral protocol and hardware watchdog must be implemented and
verified against the vessel interface before real actuation is connected.

## Persistence and failure recovery

SQLite WAL/full-synchronous transactions save tasks, completion checkpoints,
retry reservations and an execution journal. DB and maritime-checkpoint paths
must be distinct for each vessel. The mission DB has a single-writer lock.
Rule waiting IDs are atomically stored before the decision is published.

Cancel acknowledgement is not exit acknowledgement. Pending child sends,
outer result, current producer loop exit and gate revocation are checked
separately. Cancel timeout stays inhibited. If terminal evidence cannot be
recovered, keep the gate restricted, stop/restart the affected Nav2 stack,
then restart the coordinator and explicitly resume the stored task only after
fresh idle/authority/safety evidence. Never clear unresolved records by timer.

An open recovery interval at an unclean restart is marked budget-uncertain;
it cannot silently become zero. A new explicit task or a separately reviewed
budget-reconciliation procedure is needed. `reset_fault` does not hide it.

In the modular `feat/bt-v2` workspace, scripts `build_bt_v2.sh`, `test_bt_v2.sh`
and `report_autonomy_v2.py` build, verify and export the journal.
`usv_bringup/docs/BT_V2_MIGRATION.md` records the integration, verification
scope and deployment limitations. The system entry is
`ros2 launch usv_bringup system.launch.py`; do not also start the legacy CCS stack.
