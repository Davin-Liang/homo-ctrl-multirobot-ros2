# Automatic Trial Preposition and Synchronized Recording Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a one-command real-robot workflow that returns Leader and Follower to fixed absolute `map` poses, synchronously starts motion and recording, then stops and saves safely.

**Architecture:** A pure Python state machine owns deterministic prepositioning and safety decisions; a thin rclpy coordinator bridges it to ROS. Existing Leader, 6D Map-HPC Artstein Follower, and recorder nodes start paused, publish READY heartbeats, and consume transient-local trial events before resetting and running.

**Tech Stack:** ROS 2 Humble, Python 3.10/rclpy, C++17/rclcpp, `geometry_msgs`, `std_msgs`, Eigen, pytest, CTest/colcon.

## Global Constraints

- Run `colcon` only from `/home/l1anggmgo/ros-projects/homo_multirobot_ws` after sourcing `/opt/ros/humble/setup.bash`.
- Scope automatic operation to `leader_circle_closed_loop_map.py`, `formation_control_node_6d_map_hpc_artstein`, and `record_trajectory.py`.
- Require mocap/localization and both hardware bringup stacks before the experiment launch.
- Position Leader first, then Follower; no path planner or obstacle avoidance is added.
- Refuse motion unless six target-pose values are finite and `targets_configured: true`.
- Paused experiment nodes publish no `/cmd_vel`; the coordinator alone owns commands during prepositioning.
- New trigger parameters default off so all current manual commands remain compatible.
- Preserve `{tag}_{timestamp}` output naming; `trial_id` is metadata/event identity only.
- Preserve the user's existing YAML edits and untracked `homogeneous_control_bundle*`; stage only task files/hunks.
- Commit messages are concise Chinese. Never run `git push`.

## File Map

- `scripts/experiment_trial_core.py`: ROS-independent command math and state machine.
- `scripts/experiment_sync.py`: Python event protocol and QoS.
- `scripts/experiment_trial_coordinator.py`: ROS coordinator wrapper.
- `include/homo_multirobot_formation_control/experiment_sync_gate.hpp`: C++ duplicate-safe trial gate.
- `config/formation_real_auto_trial.yaml`: locked real-trial target/config template.
- `launch/formation_real_auto_trial.launch.py`: one-command orchestration.
- Existing Leader/Follower/recorder files: only gating, reset, READY, and metadata changes.

---

### Task 1: Pure positioning math and state machine

**Files:**
- Create: `homo_multirobot_formation_control/scripts/experiment_trial_core.py`
- Create: `homo_multirobot_formation_control/test/test_experiment_trial_core.py`
- Modify: `homo_multirobot_formation_control/CMakeLists.txt`

**Interfaces:**
- Produces `PlanarState`, `PoseTarget`, `PositioningConfig`, `ReadyTimes`, `Phase`, `TickResult`, `compute_pose_command()`, `pose_is_stable()`, and `TrialCoordinatorCore.tick()`.
- A command is `(vx_body, vy_body, wz)`; `None` means do not publish, while `(0,0,0)` means publish an explicit stop.

- [ ] **Step 1: Write failing math/stability tests**

Create an importlib-based test matching existing script tests, then add:

```python
def test_map_error_rotates_to_body_and_saturates():
    cfg = core.PositioningConfig(max_linear_vel=0.08, max_angular_vel=0.25)
    command = core.compute_pose_command(
        core.PlanarState(0, 0, math.pi / 2, 0, 0, 0, 1.0),
        core.PoseTarget(1, 0, math.pi), cfg)
    assert command == pytest.approx((0.0, -0.08, 0.25))


def test_stability_requires_pose_and_twist():
    cfg = core.PositioningConfig()
    target = core.PoseTarget(1.0, 2.0, 0.1)
    assert core.pose_is_stable(
        core.PlanarState(1.01, 1.99, 0.12, 0, 0, 0, 1.0), target, cfg)
    assert not core.pose_is_stable(
        core.PlanarState(1.01, 1.99, 0.12, 0.03, 0, 0, 1.0), target, cfg)
```

- [ ] **Step 2: Run and confirm failure**

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest -q homo_multirobot_formation_control/test/test_experiment_trial_core.py
```

Expected: FAIL because the module is absent.

- [ ] **Step 3: Implement the exact public types/defaults**

```python
class Phase(Enum):
    WAIT_STATE = auto()
    POSITION_LEADER = auto()
    POSITION_FOLLOWER = auto()
    SETTLE = auto()
    WAIT_READY = auto()
    RUNNING = auto()
    WAIT_RECORDING_DONE = auto()
    FINISHED = auto()
    ABORT = auto()


@dataclass(frozen=True)
class PlanarState:
    x: float; y: float; yaw: float
    vx: float; vy: float; omega: float
    received_sec: float


@dataclass(frozen=True)
class PoseTarget:
    x: float; y: float; yaw: float


@dataclass(frozen=True)
class PositioningConfig:
    kp_position: float = 0.8
    kp_yaw: float = 1.5
    max_linear_vel: float = 0.08
    max_angular_vel: float = 0.25
    max_linear_accel: float = 0.12
    max_angular_accel: float = 0.5
    position_tolerance: float = 0.03
    yaw_tolerance: float = 0.05
    speed_tolerance: float = 0.02
    yaw_rate_tolerance: float = 0.05
    stable_duration: float = 1.0
    state_timeout: float = 0.15
    positioning_timeout: float = 60.0
    minimum_separation: float = 0.40
    command_handoff_duration: float = 0.10
    ready_timeout: float = 1.0
    duration: float = 30.0
    recording_done_timeout: float = 30.0
```

Implement wrapped yaw error, vector-norm linear saturation, map-to-body rotation, and per-cycle linear/angular acceleration limiting. Reject non-finite values and non-positive limits/tolerances.

- [ ] **Step 4: Add failing sequence/safety tests**

Drive explicit timestamps and assert the exact phase order:

```python
expected = [
    core.Phase.POSITION_LEADER,
    core.Phase.POSITION_FOLLOWER,
    core.Phase.SETTLE,
    core.Phase.WAIT_READY,
    core.Phase.RUNNING,
    core.Phase.WAIT_RECORDING_DONE,
    core.Phase.FINISHED,
]
```

Also test stale state, minimum separation, each positioning timeout, READY expiry,
`context` emitted once on entry to `WAIT_READY`, handoff returning `None`
commands before start, stop emitted once at duration, mismatched done ignored, and
done timeout abort.

- [ ] **Step 5: Implement the state-machine API**

Add frozen `ReadyTimes(leader_sec, follower_sec, recorder_sec)` and
`TickResult(phase, leader_cmd, follower_cmd, event=None, reason="",
context=None)` dataclasses. `context` is populated only with the serializable
target/measured/error/timing mapping emitted on the `context` event.
Implement constructor `TrialCoordinatorCore(trial_id, leader_target,
follower_target, config)` and method
`TrialCoordinatorCore.tick(now_sec, leader, follower, ready_times,
recording_done_trial) -> TickResult` with phase-local stable timers, phase
deadlines, a handoff timer, run timer, and done deadline. No ROS API is allowed
in this module. Emit `context`, `start`, `stop`, and `abort` only once each.

- [ ] **Step 6: Run/register tests and commit**

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest -q homo_multirobot_formation_control/test/test_experiment_trial_core.py
git add homo_multirobot_formation_control/scripts/experiment_trial_core.py \
  homo_multirobot_formation_control/test/test_experiment_trial_core.py \
  homo_multirobot_formation_control/CMakeLists.txt
git commit -m "增加自动实验归位状态机"
```

Expected: PASS before commit.

---

### Task 2: Event protocol and ROS coordinator wrapper

**Files:**
- Create: `homo_multirobot_formation_control/scripts/experiment_sync.py`
- Create: `homo_multirobot_formation_control/scripts/experiment_trial_coordinator.py`
- Create: `homo_multirobot_formation_control/test/test_experiment_sync.py`
- Create: `homo_multirobot_formation_control/test/test_experiment_trial_coordinator.py`
- Create: `homo_multirobot_formation_control/config/formation_real_auto_trial.yaml`
- Modify: `homo_multirobot_formation_control/CMakeLists.txt`
- Modify: `homo_multirobot_formation_control/package.xml`

**Interfaces:**
- Consumes all Task 1 types and `TrialCoordinatorCore.tick()`.
- Produces `event_qos()`, `ExperimentGate`, `format_abort()`, `parse_abort()`,
  `format_context()`, `parse_context()`, and executable
  `experiment_trial_coordinator.py`.
- Publishes direct preposition commands only when the core returns a non-`None` command.

- [ ] **Step 1: Write failing protocol tests**

```python
def test_gate_accepts_matching_start_once_then_stop():
    gate = sync.ExperimentGate(True, "trial_01")
    assert not gate.accept_start("trial_02")
    assert gate.accept_start("trial_01")
    assert not gate.accept_start("trial_01")
    assert gate.running
    assert gate.accept_stop("trial_01")
    assert not gate.running


def test_abort_round_trip():
    payload = sync.format_abort("trial_01", "state timeout")
    assert sync.parse_abort(payload) == ("trial_01", "state timeout")


def test_context_round_trip_keeps_trial_and_pose_values():
    payload = sync.format_context({
        "trial_id": "trial_01",
        "target_initial_poses": {"leader": {"x": 0.0, "y": 0.0, "yaw": 0.0}},
    })
    assert sync.parse_context(payload)["trial_id"] == "trial_01"
```

- [ ] **Step 2: Run and confirm missing-module failure**

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest -q homo_multirobot_formation_control/test/test_experiment_sync.py
```

- [ ] **Step 3: Implement shared protocol exactly**

```python
def event_qos() -> QoSProfile:
    return QoSProfile(depth=1,
                      reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


def format_abort(trial_id: str, reason: str) -> str:
    return f"{trial_id}\t{reason.replace(chr(9), ' ')}"


def parse_abort(payload: str) -> tuple[str, str]:
    trial_id, separator, reason = payload.partition("\t")
    if not separator or not trial_id or not reason:
        raise ValueError("abort payload must be '<trial_id>\\t<reason>'")
    return trial_id, reason
```

`ExperimentGate(wait_for_start, trial_id)` must expose `running` plus duplicate-safe `accept_start`, `accept_stop`, and `accept_abort`. Manual mode starts running.
Implement `format_context(mapping)` with deterministic `json.dumps` and
`parse_context(payload)` with strict object/trial-ID validation.

- [ ] **Step 4: Write failing coordinator-wrapper tests**

Test these exact boundaries without live hardware:

- `targets_configured=False` raises before any nonzero-capable publisher is created.
- pose/twist caches become a `PlanarState` with receive time.
- `publish_command(None, publisher)` makes zero publisher calls.
- `publish_command((0,0,0), publisher)` publishes one zero `Twist`.
- `start` publishes the exact `trial_id`; `abort` publishes `format_abort()` and both zeros.
- `context` publishes one JSON message containing target/measured poses, errors,
  positioning duration, and stable duration before READY can complete.
- shutdown publishes at least three explicit zero messages per robot.

- [ ] **Step 5: Implement `ExperimentTrialCoordinator`**

Declare every target, limit, tolerance, timeout, namespace, topic, duration, and `trial_id` parameter. Validate all configuration before enabling motion. Subscribe to both robots' `mocap/pose` and `mocap/twist` with sensor-data QoS and tick the core at 20 Hz.

Use these global topics:

```python
START_TOPIC = "/experiment/start"
STOP_TOPIC = "/experiment/stop"
ABORT_TOPIC = "/experiment/abort"
CONTEXT_TOPIC = "/experiment/context"
LEADER_READY_TOPIC = "/experiment/leader_ready"
FOLLOWER_READY_TOPIC = "/experiment/follower_ready"
RECORDER_READY_TOPIC = "/experiment/recorder_ready"
RECORDING_DONE_TOPIC = "/experiment/recording_done"
```

On the core's `context` event, serialize `TickResult.context` and publish the
transient-local JSON context before
accepting recorder READY. Exit success only after `FINISHED`; after abort,
publish zeros for three timer cycles and exit nonzero.

- [ ] **Step 6: Add the locked YAML and build metadata**

Create `experiment_trial_coordinator.ros__parameters` with all Task 1 defaults, both namespaces, `trial_id: trial_01`, six example pose numbers, and `targets_configured: false`. Add `find_package(std_msgs REQUIRED)`, the package dependency, install the coordinator as a program, install both helper modules as files in `lib/${PROJECT_NAME}`, and register both pytest files.

- [ ] **Step 7: Verify and commit**

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest -q \
  homo_multirobot_formation_control/test/test_experiment_sync.py \
  homo_multirobot_formation_control/test/test_experiment_trial_coordinator.py
python3 -m py_compile \
  homo_multirobot_formation_control/scripts/experiment_sync.py \
  homo_multirobot_formation_control/scripts/experiment_trial_core.py \
  homo_multirobot_formation_control/scripts/experiment_trial_coordinator.py
git add homo_multirobot_formation_control/scripts/experiment_sync.py \
  homo_multirobot_formation_control/scripts/experiment_trial_coordinator.py \
  homo_multirobot_formation_control/config/formation_real_auto_trial.yaml \
  homo_multirobot_formation_control/test/test_experiment_sync.py \
  homo_multirobot_formation_control/test/test_experiment_trial_coordinator.py \
  homo_multirobot_formation_control/CMakeLists.txt \
  homo_multirobot_formation_control/package.xml
git commit -m "增加自动实验协调节点"
```

Expected: tests PASS and compilation exits 0.

---

### Task 3: C++ gate and Follower reset

**Files:**
- Create: `homo_multirobot_formation_control/include/homo_multirobot_formation_control/experiment_sync_gate.hpp`
- Create: `homo_multirobot_formation_control/test/test_experiment_sync_gate.cpp`
- Modify: `homo_multirobot_formation_control/include/homo_multirobot_formation_control/leader_command_delta_feedforward.hpp`
- Modify: `homo_multirobot_formation_control/test/test_leader_command_delta_feedforward.cpp`
- Modify: `homo_multirobot_formation_control/include/homo_multirobot_formation_control/formation_control_node_6d_map_hpc_artstein.hpp`
- Modify: `homo_multirobot_formation_control/src/formation_control_node_6d_map_hpc_artstein.cpp`
- Modify only synchronization hunks: `homo_multirobot_formation_control/config/formation_single_follower_6d_map_hpc_artstein.yaml`
- Modify: `homo_multirobot_formation_control/launch/formation_single_follower_6d_map_hpc_artstein.launch.py`
- Modify: `homo_multirobot_formation_control/test/test_6d_map_hpc_artstein_forward_prediction.py`
- Modify: `homo_multirobot_formation_control/CMakeLists.txt`
- Modify: `homo_multirobot_formation_control/package.xml`

**Interfaces:**
- Consumes global start/stop/abort topics and current `trial_id`.
- Produces `/experiment/follower_ready` heartbeat only while paused with fresh state.
- Adds `LeaderCommandDeltaFeedforward::reset()`.

- [ ] **Step 1: Write/register the failing pure gate test**

```cpp
formation_control::ExperimentSyncGate gate(true, "trial_01");
assert(!gate.running());
assert(!gate.handle_start("trial_02"));
assert(gate.handle_start("trial_01"));
assert(gate.running());
assert(!gate.handle_start("trial_01"));
assert(gate.handle_stop("trial_01"));
assert(!gate.running());
const auto parsed = formation_control::parse_abort("trial_01\tstate timeout");
assert(parsed.first == "trial_01");
assert(parsed.second == "state timeout");
```

Register `test_experiment_sync_gate`, build with `-DBUILD_TESTING=ON`, and expect failure because the header is absent.

- [ ] **Step 2: Implement the header-only gate**

Provide constructor, `running()`, duplicate-safe `handle_start/stop/abort`, `reset()`, and strict first-tab abort parsing. A gate with `wait_for_start=false` starts running.

- [ ] **Step 3: Test and implement feedforward reset**

Append this failing test before implementation:

```cpp
formation_control::LeaderCommandDeltaFeedforward value(true, 0.1, 1.0);
value.ingest(Eigen::Vector2d::Zero(), 1.0);
value.ingest(Eigen::Vector2d(0.2, 0.0), 1.1);
value.reset();
assert(value.consume(1.1, 0.15).isZero(1e-12));
value.ingest(Eigen::Vector2d(0.3, 0.0), 2.0);
assert(value.consume(2.0, 0.15).isZero(1e-12));
```

`reset()` clears flags, pending state, timestamps, previous command, raw delta, and filtered delta.

- [ ] **Step 4: Add failing Follower source-contract assertions**

Require parameter declarations for `wait_for_experiment_start` and `trial_id`, a `reset_for_experiment_start()` declaration, both history clears, feedforward reset, paused early-return before publish, and follower READY publication.

- [ ] **Step 5: Integrate Follower gating/reset**

Add event subscriptions and READY publisher using `rclcpp::QoS(1).reliable().transient_local()`. While paused, verify mocap freshness, heartbeat READY, and return without publishing `cmd_vel`. On accepted start:

```cpp
controller_initialized_ = false;
follower_vcmd_map_hist_.clear();
follower_wcmd_hist_.clear();
last_vcmd_map_.setZero();
last_wcmd_ = 0.0;
processed_leader_cmd_sequence_ = leader_cmd_sequence_;
if (leader_cmd_feedforward_) leader_cmd_feedforward_->reset();
```

The next existing initialization cycle must seed histories from measured Follower velocity. Stop/abort publishes one zero then returns to paused. Add matching YAML/launch parameters with defaults disabled.
Add `std_msgs` to the Follower target's `ament_target_dependencies`.

- [ ] **Step 6: Build/test and commit focused hunks**

```bash
cd /home/l1anggmgo/ros-projects/homo_multirobot_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select homo_multirobot_formation_control \
  --symlink-install --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select homo_multirobot_formation_control \
  --ctest-args -R 'test_experiment_sync_gate|test_leader_command_delta_feedforward|test_6d_map_hpc_artstein_forward_prediction'
colcon test-result --verbose
```

Expected: all three tests PASS. Stage listed files normally, but use:

```bash
git add -p homo_multirobot_formation_control/config/formation_single_follower_6d_map_hpc_artstein.yaml
```

Select only new synchronization hunks, then commit with message `增加编队控制同步触发与状态复位`.

---

### Task 4: Trigger-gated Leader circle

**Files:**
- Modify: `homo_multirobot_formation_control/scripts/leader_circle_closed_loop_map.py`
- Modify: `homo_multirobot_formation_control/launch/leader_circle_closed_loop_map.launch.py`
- Create: `homo_multirobot_formation_control/test/test_leader_circle_closed_loop_map.py`
- Modify: `homo_multirobot_formation_control/CMakeLists.txt`

**Interfaces:**
- Consumes `ExperimentGate`, event QoS, and global experiment topics.
- Produces `/experiment/leader_ready` with matching `trial_id` while paused and localization-fresh.

- [ ] **Step 1: Write failing reset/gating tests**

Import the map Leader script and assert:

```python
def test_start_reset_uses_current_pose_and_zero_history():
    node = SimpleNamespace(
        position=np.array([1.0, 2.0]), velocity_map=np.zeros(2), yaw=0.3,
        p0=np.array([9.0, 9.0]), start_time=4.0,
        command_history=deque([np.array([0.4, 0.0])], maxlen=4),
        last_command_map=np.array([0.2, 0.0]), last_omega_command=0.4,
        now_seconds=lambda: 10.0)
    module.LeaderCircleClosedLoop.reset_for_experiment_start(node)
    assert node.p0 == pytest.approx([1.0, 2.0])
    assert node.start_time == 10.0
    assert all(np.linalg.norm(item) == 0.0 for item in node.command_history)
    assert node.last_command_map == pytest.approx([0.0, 0.0])
    assert node.last_omega_command == 0.0
```

Also require default trigger-disabled behavior, exact trial filtering, no paused publish, READY only for fresh state, and one zero on stop/abort.

- [ ] **Step 2: Run and confirm failure**

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest -q homo_multirobot_formation_control/test/test_leader_circle_closed_loop_map.py
```

- [ ] **Step 3: Implement Leader gating**

Declare `wait_for_experiment_start`, `trial_id`, event topics, READY topic, and `ready_rate`. Keep state callbacks active while paused, but return from `timer_callback()` before any command publication. On accepted start, set `p0` to current position, reset `start_time`, fill command history with zero vectors, and clear both command limiters. Begin publishing on the next timer tick. Stop/abort publishes zero and pauses.

- [ ] **Step 4: Expose launch args, register, test, and commit**

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest -q \
  homo_multirobot_formation_control/test/test_leader_circle_closed_loop_map.py \
  homo_multirobot_formation_control/test/test_leader_circle_closed_loop.py
python3 -m py_compile homo_multirobot_formation_control/scripts/leader_circle_closed_loop_map.py
git add homo_multirobot_formation_control/scripts/leader_circle_closed_loop_map.py \
  homo_multirobot_formation_control/launch/leader_circle_closed_loop_map.launch.py \
  homo_multirobot_formation_control/test/test_leader_circle_closed_loop_map.py \
  homo_multirobot_formation_control/CMakeLists.txt
git commit -m "增加领航轨迹同步启动功能"
```

Expected: tests PASS and compilation exits 0.

---

### Task 5: Triggered recorder and experiment metadata

**Files:**
- Modify: `homo_multirobot_formation_control/scripts/record_trajectory.py`
- Modify: `homo_multirobot_formation_control/config/record_trajectory.yaml`
- Modify: `homo_multirobot_formation_control/test/test_record_trajectory_yaml.py`

**Interfaces:**
- Consumes context/start/stop/abort plus `trial_id` through `ExperimentGate`.
- Produces `/experiment/recorder_ready` heartbeat and one `/experiment/recording_done` after files close.
- Keeps `_build_experiment_dir()` independent of `trial_id`.

- [ ] **Step 1: Write failing trigger and naming tests**

```python
def test_triggered_recording_requires_matching_start():
    recorder = SimpleNamespace(
        experiment_gate=module.ExperimentGate(True, "trial_01"),
        recording_active=False, done=False, t0=None,
        _clear_samples=lambda: None, get_logger=lambda: FakeLogger())
    module.TrajectoryRecorder.handle_start(recorder, "trial_02")
    assert not recorder.recording_active
    module.TrajectoryRecorder.handle_start(recorder, "trial_01")
    assert recorder.recording_active
    assert recorder.t0 is not None


def test_directory_name_excludes_trial_id(tmp_path):
    recorder = SimpleNamespace(out_dir=str(tmp_path), mode="real",
                               tag="controller", trial_id="trial_03")
    path = module.TrajectoryRecorder._build_experiment_dir(recorder)
    assert "trial_03" not in Path(path).name
```

Also test matching context is required before READY, start clears every array,
stop saves/publishes done once, abort persists status/reason, trigger mode
ignores `check_done()`, and legacy mode still starts on first state.

- [ ] **Step 2: Run and confirm new tests fail**

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest -q homo_multirobot_formation_control/test/test_record_trajectory_yaml.py
```

- [ ] **Step 3: Add exact trigger defaults**

Add to both built-ins and YAML:

```python
"triggered_recording": False,
"experiment_start_topic": "/experiment/start",
"experiment_stop_topic": "/experiment/stop",
"experiment_abort_topic": "/experiment/abort",
"experiment_context_topic": "/experiment/context",
"experiment_ready_topic": "/experiment/recorder_ready",
"experiment_done_topic": "/experiment/recording_done",
"ready_rate": 2.0,
```

Extract `_clear_samples()`. In triggered mode, callbacks cache state but append
only while `recording_active`; parse and retain only matching context, and do not
publish READY without it. Only accepted start clears arrays and sets `t0`. Only
stop saves a completed trial and publishes done. Abort saves diagnostic data
with reason. `check_done()` remains legacy-only.

- [ ] **Step 4: Extend metadata**

Keep top-level `trial_id`, and add `experiment` mapping fields: `status`, target/measured initial poses, initial errors, ready/start/stop/save times, positioning/stable durations, and abort reason. Do not alter `_build_experiment_dir()` naming logic.

- [ ] **Step 5: Test, compile, and commit**

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest -q homo_multirobot_formation_control/test/test_record_trajectory_yaml.py
python3 -m py_compile homo_multirobot_formation_control/scripts/record_trajectory.py
git add homo_multirobot_formation_control/scripts/record_trajectory.py \
  homo_multirobot_formation_control/config/record_trajectory.yaml \
  homo_multirobot_formation_control/test/test_record_trajectory_yaml.py
git commit -m "增加轨迹记录同步触发模式"
```

Expected: PASS.

---

### Task 6: One-command launch wiring

**Files:**
- Create: `homo_multirobot_formation_control/launch/formation_real_auto_trial.launch.py`
- Create: `homo_multirobot_formation_control/test/test_formation_real_auto_trial_launch.py`
- Modify: `homo_multirobot_formation_control/CMakeLists.txt`

**Interfaces:**
- Consumes all nodes/configs from Tasks 2–5.
- Produces launch args `experiment_config`, `trial_id`, namespaces, and existing controller/recorder config paths.

- [ ] **Step 1: Write failing static launch tests**

```python
def test_launch_wires_all_four_nodes_and_shutdown():
    source = LAUNCH_PATH.read_text(encoding="utf-8")
    for executable in (
        "experiment_trial_coordinator.py",
        "leader_circle_closed_loop_map.py",
        "formation_control_node_6d_map_hpc_artstein",
        "record_trajectory.py",
    ):
        assert executable in source
    assert '"state_source": "mocap"' in source
    assert '"wait_for_experiment_start": True' in source
    assert '"triggered_recording": True' in source
    assert "OnProcessExit" in source
    assert "Shutdown" in source
```

Also assert identical `LaunchConfiguration("trial_id")` reaches every node, no `sim_motor_delay.py` appears, and recorder directory code does not reference `trial_id`.

- [ ] **Step 2: Run and confirm missing-launch failure**

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest -q homo_multirobot_formation_control/test/test_formation_real_auto_trial_launch.py
```

- [ ] **Step 3: Implement launch**

Use `OpaqueFunction` to require an existing absolute `experiment_config`. Launch coordinator, gated Leader, gated Follower, and triggered recorder concurrently with `use_sim_time=False`, `state_source=mocap`, and identical `trial_id`. Load the existing 6D Map-HPC Artstein YAML into Follower and existing recorder YAML into recorder. Do not launch bringup, mocap adapter, or delay simulation. Register `OnProcessExit` for all four processes: coordinator exit performs normal `Shutdown`; any other process exit also shuts down the launch so the coordinator shutdown hook publishes zeros.

- [ ] **Step 4: Test, compile, register, and commit**

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest -q homo_multirobot_formation_control/test/test_formation_real_auto_trial_launch.py
python3 -m py_compile homo_multirobot_formation_control/launch/formation_real_auto_trial.launch.py
git add homo_multirobot_formation_control/launch/formation_real_auto_trial.launch.py \
  homo_multirobot_formation_control/test/test_formation_real_auto_trial_launch.py \
  homo_multirobot_formation_control/CMakeLists.txt
git commit -m "增加实物实验一键启动入口"
```

Expected: PASS.

---

### Task 7: Operator documentation and regression contract

**Files:**
- Modify: `homo_multirobot_formation_control/README.md`
- Modify: `homo_multirobot_formation_control/BUG_RECORD.md`
- Modify: `homo_multirobot_formation_control/test/test_formation_real_auto_trial_launch.py`

**Interfaces:**
- Documents the exact installed behavior and safety contract from Tasks 1–6.

- [ ] **Step 1: Add failing documentation assertions**

Require README to contain the automatic launch name, `targets_configured`, all six target-pose keys, sequential Leader/Follower positioning, event-driven `t=0`, unchanged directory naming, and a cleared-field/emergency-stop warning. Require BUG_RECORD to identify nondeterministic preposition/start timing as the prior cause.

- [ ] **Step 2: Run and confirm documentation assertions fail**

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest -q homo_multirobot_formation_control/test/test_formation_real_auto_trial_launch.py
```

- [ ] **Step 3: Document the exact operator workflow**

Include this command and prerequisites:

```bash
# Start mocap and both real-robot bringup stacks first.
# Copy the locked template, fill target poses, set targets_configured: true,
# clear the field, and keep emergency stop available.
ros2 launch homo_multirobot_formation_control \
  formation_real_auto_trial.launch.py \
  experiment_config:=/absolute/path/to/experiment_real.yaml \
  trial_id:=trial_01
```

Document phase logs, successful completion, abort behavior, repeated trial IDs, and `{tag}_{timestamp}` output naming.

- [ ] **Step 4: Test and commit documentation**

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest -q \
  homo_multirobot_formation_control/test/test_formation_real_auto_trial_launch.py \
  homo_multirobot_formation_control/test/test_record_trajectory_yaml.py
git add homo_multirobot_formation_control/README.md \
  homo_multirobot_formation_control/BUG_RECORD.md \
  homo_multirobot_formation_control/test/test_formation_real_auto_trial_launch.py
git commit -m "补充自动归位实验操作说明"
```

Expected: PASS.

---

### Task 8: Full build, regression, and safe acceptance

**Files:**
- Verify all files from Tasks 1–7; modify only the focused file responsible for a discovered failure.

**Interfaces:**
- Produces final build/test evidence and two-trial real-robot acceptance evidence.

- [ ] **Step 1: Run all focused Python tests from source**

```bash
cd /home/l1anggmgo/ros-projects/homo_multirobot_ws/src/homo-ctrl-multirobot-ros2
source /opt/ros/humble/setup.bash
python3 -m pytest -q \
  homo_multirobot_formation_control/test/test_experiment_trial_core.py \
  homo_multirobot_formation_control/test/test_experiment_sync.py \
  homo_multirobot_formation_control/test/test_experiment_trial_coordinator.py \
  homo_multirobot_formation_control/test/test_leader_circle_closed_loop_map.py \
  homo_multirobot_formation_control/test/test_record_trajectory_yaml.py \
  homo_multirobot_formation_control/test/test_formation_real_auto_trial_launch.py \
  homo_multirobot_formation_control/test/test_6d_map_hpc_artstein_forward_prediction.py
```

Expected: all PASS.

- [ ] **Step 2: Build/test from the workspace root**

```bash
cd /home/l1anggmgo/ros-projects/homo_multirobot_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select homo_multirobot_formation_control \
  --symlink-install --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select homo_multirobot_formation_control
colcon test-result --verbose
```

Expected: build succeeds and zero tests fail.

- [ ] **Step 3: Verify installed launch arguments without motion**

```bash
ros2 launch homo_multirobot_formation_control \
  formation_real_auto_trial.launch.py --show-args
```

Expected: shows `experiment_config`, `trial_id`, namespaces, and config-path arguments without starting nodes.

- [ ] **Step 4: Prove the locked template cannot command motion**

With wheels lifted or motor power disabled, launch using the unedited template. Expected: coordinator exits before any nonzero command and reports `targets_configured: false`.

- [ ] **Step 5: Run one cleared-field low-speed trial**

Use measured targets and retain `0.08 m/s`/`0.25 rad/s` limits. Confirm log order:

```text
WAIT_STATE -> POSITION_LEADER -> POSITION_FOLLOWER -> SETTLE
-> WAIT_READY -> RUNNING -> WAIT_RECORDING_DONE -> FINISHED
```

Confirm no experiment node commands before start, initial position errors are at most `0.03 m`, yaw errors are at most `0.05 rad`, and recorded initial samples precede motion.

- [ ] **Step 6: Repeat with `trial_id:=trial_02`**

Confirm both metadata files have identical targets and distinct IDs, both directories remain `{tag}_{timestamp}`, and the two measured Follower start poses differ by at most `0.03 m` and `0.05 rad`.

- [ ] **Step 7: Review scope and finish**

```bash
cd /home/l1anggmgo/ros-projects/homo_multirobot_ws/src/homo-ctrl-multirobot-ros2
git diff --check
git status --short
git log --oneline -10
```

Expected: only the user's pre-existing YAML/bundle changes remain outside feature commits. If verification required a correction, commit only that focused correction with a concise Chinese message; otherwise create no empty commit.
