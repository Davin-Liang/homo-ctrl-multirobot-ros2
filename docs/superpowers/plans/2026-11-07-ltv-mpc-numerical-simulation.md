# 航向耦合 Delay-Aware LTV-MPC 数值仿真实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 建立一套可独立运行、可重复验证的 Python 数值仿真，在同一非线性 body 系延迟对象上公平比较 map 系线性 Delay-Aware MPC 与航向耦合 LTV-MPC。

**Architecture:** 新代码全部位于 `homo_multirobot_formation_control/ltv_mpc_sim/`，采用解析一阶响应与航向更新、Gauss–Legendre 位置求积、7 步实际 body 命令队列、偏差形式 LTV 增广预测和直接 OSQP 凝聚 QP。参考生成、控制器、真实对象、仿真时间线和报告模块彼此隔离；现有 ROS/Gazebo 与 `mpc_sim/` 不修改。

**Tech Stack:** Python 3.10、NumPy 2.x、SciPy 1.15、OSQP 1.1、PyYAML、Matplotlib、pytest、CSV、Markdown。

## Global Constraints

- 设计依据为 `docs/superpowers/specs/2026-11-06-ltv-mpc-numerical-simulation-design.md`。
- 仅创建 `homo_multirobot_formation_control/ltv_mpc_sim/`、对应测试和 `.gitignore` 条目；不得修改现有 ROS 2 控制节点、Gazebo、`mpc_sim/`、HPC、Artstein 或 HOCBF。
- 默认 `dt=0.05 s`、`Td=0.35 s`、`d=7`、`tau=[0.43,0.43,0.43] s`，并测试 `N=20,30,40`。
- 实际执行队列始终保存已发布 body 命令；控制器预测队列不得作为真实对象状态。
- 非线性离散映射内部不 wrap 航向；仅误差与输出指标 wrap 到 `[-pi,pi]`。
- 标称实验不允许优化器外命令缩放；QP 失败时重复上一条合法 body 命令并记录回退原因。
- 两个控制器使用相同非线性对象类、Leader 轨迹、固定编队点、初值、硬约束和指标。
- 主实验是确定性单次试验；没有随机扰动时不得输出伪造标准差。
- 每个生产行为严格执行 RED→GREEN→REFACTOR；必须先看到目标测试因缺少行为而失败。
- 所有提交消息使用中文；不得执行 `git push`。

---

### Task 1: 包骨架、配置与坐标变换

**Files:**
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/__init__.py`
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/config/default.yaml`
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/config.py`
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/transforms.py`
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/tests/conftest.py`
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/tests/test_config.py`
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/tests/test_transforms.py`
- Modify: `.gitignore`

**Interfaces:**
- Produces `SimulationConfig.from_yaml(path: Path) -> SimulationConfig` with immutable NumPy arrays and cross-field validation.
- Produces `rotation(theta)`, `body_to_map(theta, velocity)`, `map_to_body(theta, velocity)`, `wrap_to_pi(angle)`, `align_angle(reference, anchor)`.
- `rotation` and transforms must preserve complex dtype for complex-step differentiation.

- [ ] **Step 1: Write failing configuration and transform tests**

```python
def test_default_config_uses_seven_delay_steps(default_config_path):
    config = SimulationConfig.from_yaml(default_config_path)
    assert config.model.dt == pytest.approx(0.05)
    assert config.model.delay == pytest.approx(0.35)
    assert config.model.delay_steps == 7
    assert config.mpc.horizon == 20

def test_body_map_transforms_are_inverse_for_real_and_complex_values():
    theta = 1.1
    velocity = np.array([0.3 + 1e-20j, -0.2])
    mapped = body_to_map(theta, velocity)
    assert_allclose(map_to_body(theta, mapped), velocity, rtol=0.0, atol=1e-15)
    assert np.iscomplexobj(mapped)

def test_align_angle_uses_equivalent_branch_nearest_anchor():
    assert align_angle(-np.pi + 0.1, np.pi - 0.1) == pytest.approx(np.pi + 0.1)
```

- [ ] **Step 2: Run tests and verify RED**

Run:

```bash
python3 -m pytest \
  homo_multirobot_formation_control/ltv_mpc_sim/tests/test_config.py \
  homo_multirobot_formation_control/ltv_mpc_sim/tests/test_transforms.py -v
```

Expected: collection fails because `ltv_mpc_sim.config` and `ltv_mpc_sim.transforms` do not exist.

- [ ] **Step 3: Add the complete default YAML**

```yaml
seed: 20261107
model:
  dt: 0.05
  delay: 0.35
  tau: [0.43, 0.43, 0.43]
  quadrature_order: 5
mpc:
  horizon: 20
  horizons: [20, 30, 40]
  q: [80.0, 80.0, 16.0, 8.0, 8.0, 4.0]
  q_terminal: [400.0, 400.0, 60.0, 14.0, 14.0, 7.0]
  r: [0.18, 0.18, 0.10]
  r_delta: [1.8, 1.8, 0.7]
  osqp:
    eps_abs: 1.0e-5
    eps_rel: 1.0e-5
    max_iter: 4000
    polish: false
constraints:
  command_abs: [0.45, 0.45, 0.8]
  command_rate: [2.0, 2.0, 2.0]
  actual_velocity_rate: [0.6, 0.6, 1.0]
formation:
  point_count: 4
  radius: 1.0
leader:
  circle_radius: 0.6
  linear_speed: 0.25
simulation:
  duration: 24.0
  tail_window: 10.0
  initial_follower_state: [-0.2, -0.6, 0.4, 0.0, 0.0, 0.0]
output:
  root: results
  language: en
```

- [ ] **Step 4: Implement validated immutable configuration objects**

```python
@dataclass(frozen=True)
class ModelConfig:
    dt: float
    delay: float
    tau: np.ndarray
    quadrature_order: int

    @property
    def delay_steps(self) -> int:
        steps = self.delay / self.dt
        rounded = int(round(steps))
        if not np.isclose(steps, rounded, atol=1e-12):
            raise ValueError("nominal controller delay must be an integer sample count")
        return rounded

@dataclass(frozen=True)
class BoundsConfig:
    command_abs: np.ndarray
    command_rate: np.ndarray
    actual_velocity_rate: np.ndarray

@dataclass(frozen=True)
class MpcConfig:
    horizon: int
    horizons: tuple[int, ...]
    q: np.ndarray
    q_terminal: np.ndarray
    r: np.ndarray
    r_delta: np.ndarray
    osqp: dict[str, float | int | bool]

@dataclass(frozen=True)
class SimulationConfig:
    seed: int
    model: ModelConfig
    mpc: MpcConfig
    constraints: BoundsConfig
    formation: dict[str, float | int]
    leader: dict[str, float]
    simulation: dict[str, object]
    output: dict[str, str]

    @classmethod
    def from_yaml(cls, path: Path) -> "SimulationConfig":
        document = yaml.safe_load(path.read_text(encoding="utf-8"))
        model = ModelConfig(
            dt=float(document["model"]["dt"]),
            delay=float(document["model"]["delay"]),
            tau=_positive_array(document["model"]["tau"], 3, "tau"),
            quadrature_order=int(document["model"]["quadrature_order"]),
        )
        if model.dt <= 0.0 or model.delay < 0.0 or model.quadrature_order < 2:
            raise ValueError("invalid model sampling, delay, or quadrature order")
        mpc = _load_mpc(document["mpc"])
        bounds = _load_bounds(document["constraints"])
        _ = model.delay_steps
        return cls(int(document["seed"]), model, mpc, bounds,
                   dict(document["formation"]), dict(document["leader"]),
                   dict(document["simulation"]), dict(document["output"]))
```

Implement `_positive_array`, `_load_mpc`, and `_load_bounds` so every vector has the exact required shape, all bounds/time constants are positive, all weights are non-negative, `R/R_delta` are strictly positive, and every horizon exceeds `delay_steps`.

- [ ] **Step 5: Implement dtype-preserving transforms**

```python
def rotation(theta):
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s], [s, c]])

def body_to_map(theta, velocity):
    return rotation(theta) @ np.asarray(velocity)

def map_to_body(theta, velocity):
    return rotation(theta).T @ np.asarray(velocity)

def wrap_to_pi(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))

def align_angle(reference, anchor):
    return anchor + wrap_to_pi(reference - anchor)
```

- [ ] **Step 6: Run Task 1 tests and verify GREEN**

Run: `python3 -m pytest homo_multirobot_formation_control/ltv_mpc_sim/tests/test_config.py homo_multirobot_formation_control/ltv_mpc_sim/tests/test_transforms.py -v`

Expected: all tests pass without warnings.

- [ ] **Step 7: Ignore generated results and commit**

Add exactly:

```gitignore
homo_multirobot_formation_control/ltv_mpc_sim/results/
```

Run:

```bash
git add .gitignore homo_multirobot_formation_control/ltv_mpc_sim
git commit -m "新增LTV-MPC仿真配置与坐标变换"
```

### Task 2: 非线性离散对象与 Jacobian

**Files:**
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/dynamics.py`
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/linearization.py`
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/tests/test_dynamics.py`
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/tests/test_linearization.py`

**Interfaces:**
- Produces `continuous_rhs(x, u, tau) -> ndarray(6,)`.
- Produces `continuous_jacobians(x, u, tau) -> (A(6,6), B(6,3))`.
- Produces `discrete_step(x, u, dt, tau, quadrature_order=5) -> ndarray(6,)`.
- Produces `discrete_jacobians(x, u, model) -> (Ad(6,6), Bd(6,3))` using complex step.

- [ ] **Step 1: Write failing analytic dynamics tests**

```python
def test_nonzero_heading_rotates_body_x_velocity_into_map_y():
    x = np.array([0.0, 0.0, np.pi / 2, 0.4, 0.0, 0.0])
    rhs = continuous_rhs(x, np.array([0.4, 0.0, 0.0]), np.ones(3))
    assert rhs[0] == pytest.approx(0.0, abs=1e-14)
    assert rhs[1] == pytest.approx(0.4)

def test_discrete_velocity_and_heading_match_analytic_first_order_solution():
    x = np.array([0.0, 0.0, 0.2, 0.3, -0.1, 0.4])
    u = np.array([-0.2, 0.2, -0.1])
    dt, tau = 0.05, np.array([0.43, 0.43, 0.43])
    result = discrete_step(x, u, dt, tau)
    decay = np.exp(-dt / tau)
    assert_allclose(result[3:], u + decay * (x[3:] - u), atol=1e-14)
    expected_theta = x[2] + u[2] * dt + tau[2] * (x[5] - u[2]) * (1.0 - decay[2])
    assert result[2] == pytest.approx(expected_theta)

def test_discrete_position_matches_high_accuracy_solve_ivp():
    x = np.array([0.2, -0.3, 1.1, 0.35, -0.22, 0.7])
    u = np.array([-0.1, 0.25, -0.4])
    actual = discrete_step(x, u, 0.05, np.array([0.43] * 3), quadrature_order=5)
    expected = solve_ivp_reference(x, u, 0.05, np.array([0.43] * 3))
    assert_allclose(actual, expected, rtol=0.0, atol=2e-11)
```

- [ ] **Step 2: Verify dynamics tests fail for missing functions**

Run: `python3 -m pytest homo_multirobot_formation_control/ltv_mpc_sim/tests/test_dynamics.py -v`

Expected: import failure for `continuous_rhs`/`discrete_step`.

- [ ] **Step 3: Implement continuous dynamics and analytic discrete update**

```python
def continuous_rhs(x, u, tau):
    x, u, tau = np.asarray(x), np.asarray(u), np.asarray(tau)
    out = np.empty(6, dtype=np.result_type(x, u, tau))
    out[:2] = body_to_map(x[2], x[3:5])
    out[2] = x[5]
    out[3:] = (u - x[3:]) / tau
    return out

def discrete_step(x, u, dt, tau, quadrature_order=5):
    x, u, tau = np.asarray(x), np.asarray(u), np.asarray(tau)
    nodes, weights = np.polynomial.legendre.leggauss(quadrature_order)
    samples = 0.5 * dt * (nodes + 1.0)
    delta_p = np.zeros(2, dtype=np.result_type(x, u, tau))
    for sample, weight in zip(samples, weights):
        decay = np.exp(-sample / tau)
        nu = u + decay * (x[3:] - u)
        theta = x[2] + u[2] * sample + tau[2] * (x[5] - u[2]) * (1.0 - decay[2])
        delta_p += weight * body_to_map(theta, nu[:2])
    final_decay = np.exp(-dt / tau)
    result = np.empty(6, dtype=np.result_type(x, u, tau))
    result[:2] = x[:2] + 0.5 * dt * delta_p
    result[2] = x[2] + u[2] * dt + tau[2] * (x[5] - u[2]) * (1.0 - final_decay[2])
    result[3:] = u + final_decay * (x[3:] - u)
    return result
```

Keep `solve_ivp_reference` in the test only, using `rtol=1e-12`, `atol=1e-14`, and `DOP853`.

- [ ] **Step 4: Write failing Jacobian tests**

```python
def test_continuous_analytic_jacobians_match_central_difference():
    x = np.array([0.2, -0.3, 1.1, 0.35, -0.22, 0.7])
    u = np.array([-0.1, 0.25, -0.4])
    tau = np.array([0.43, 0.51, 0.37])
    a, b = continuous_jacobians(x, u, tau)
    assert_allclose(a, finite_difference_x(continuous_rhs, x, u, tau), atol=2e-7)
    assert_allclose(b, finite_difference_u(continuous_rhs, x, u, tau), atol=2e-7)
    expected_heading_column = rotation(x[2]) @ np.array([[0.0, -1.0], [1.0, 0.0]]) @ x[3:5]
    assert_allclose(a[:2, 2], expected_heading_column)

def test_complex_step_discrete_jacobians_match_central_difference():
    model = ModelConfig(0.05, 0.35, np.array([0.43, 0.51, 0.37]), 5)
    x = np.array([0.2, -0.3, 1.1, 0.35, -0.22, 0.7])
    u = np.array([-0.1, 0.25, -0.4])
    ad, bd = discrete_jacobians(x, u, model)
    assert_allclose(ad, central_discrete_x(x, u, model), atol=2e-7)
    assert_allclose(bd, central_discrete_u(x, u, model), atol=2e-7)
```

- [ ] **Step 5: Implement continuous and discrete Jacobians**

```python
def continuous_jacobians(x, u, tau):
    theta, velocity = x[2], x[3:5]
    a = np.zeros((6, 6), dtype=float)
    b = np.zeros((6, 3), dtype=float)
    j = np.array([[0.0, -1.0], [1.0, 0.0]])
    a[:2, 2] = rotation(theta) @ j @ velocity
    a[:2, 3:5] = rotation(theta)
    a[2, 5] = 1.0
    a[3:, 3:] = -np.diag(1.0 / np.asarray(tau))
    b[3:, :] = np.diag(1.0 / np.asarray(tau))
    return a, b

def discrete_jacobians(x, u, model):
    step = 1e-20
    ad = np.empty((6, 6))
    bd = np.empty((6, 3))
    for column in range(6):
        perturbed = np.asarray(x, dtype=complex).copy()
        perturbed[column] += 1j * step
        ad[:, column] = np.imag(discrete_step(
            perturbed, u, model.dt, model.tau, model.quadrature_order)) / step
    for column in range(3):
        perturbed = np.asarray(u, dtype=complex).copy()
        perturbed[column] += 1j * step
        bd[:, column] = np.imag(discrete_step(
            x, perturbed, model.dt, model.tau, model.quadrature_order)) / step
    return ad, bd
```

- [ ] **Step 6: Run all dynamics/Jacobian tests and commit**

Run: `python3 -m pytest homo_multirobot_formation_control/ltv_mpc_sim/tests/test_dynamics.py homo_multirobot_formation_control/ltv_mpc_sim/tests/test_linearization.py -v`

Expected: all tests pass; maximum discrete Jacobian difference is below `2e-7`.

Commit:

```bash
git add homo_multirobot_formation_control/ltv_mpc_sim
git commit -m "实现航向耦合非线性离散模型与雅可比"
```

### Task 3: 整数/分数时延与 LTV 增广预测

**Files:**
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/delay.py`
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/prediction.py`
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/tests/test_delay.py`
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/tests/test_prediction.py`

**Interfaces:**
- Produces `DelayLine(dt, delay, initial_command)` with `snapshot()`, `interval_segments(new_command)`, and oldest-to-newest ordering.
- Produces `DelayedNonlinearPlant(model, initial_state, initial_command)` with independent queue and `step(command)`.
- Produces `augment_delay_model(ad, bd, delay_steps) -> (Az,Bz)`.
- Produces `condense_ltv(a_sequence, b_sequence, state_rows=6) -> (Phi,Gamma)`.

- [ ] **Step 1: Write failing delay-index and fractional-delay tests**

```python
def test_seven_step_command_first_changes_x_k_plus_8():
    plant = DelayedNonlinearPlant(model_config(delay=0.35), np.zeros(6), np.zeros(3))
    command = np.array([0.4, 0.0, 0.0])
    states = [plant.state.copy()]
    applied = []
    for _ in range(8):
        state, segments = plant.step(command)
        states.append(state)
        applied.append(segments)
    for index in range(7):
        assert_allclose(states[index + 1], 0.0)
    assert states[8][3] > 0.0
    assert_allclose(applied[6][0].command, 0.0)
    assert_allclose(applied[7][0].command, command)

def test_fractional_delay_splits_one_sample_at_exact_switch_time():
    line = DelayLine(0.05, 0.375, np.zeros(3))
    for _ in range(8):
        segments = line.interval_segments(np.ones(3))
    assert [segment.duration for segment in segments] == pytest.approx([0.025, 0.025])
    assert_allclose(segments[0].command, np.zeros(3))
    assert_allclose(segments[1].command, np.ones(3))
```

- [ ] **Step 2: Verify delay tests fail, then implement the queue**

Implement exact semantics:

```python
class DelayLine:
    def __init__(self, dt, delay, initial_command):
        self.dt = float(dt)
        full = int(np.floor(delay / dt + 1e-12))
        self.remainder = float(delay - full * dt)
        if np.isclose(self.remainder, 0.0, atol=1e-12):
            self.remainder = 0.0
        self.full_steps = full
        length = full if self.remainder == 0.0 else full + 1
        self.history = deque([np.asarray(initial_command, dtype=float).copy()
                              for _ in range(length)])

    def snapshot(self):
        return np.asarray(self.history, dtype=float).copy()

    def interval_segments(self, new_command):
        command = np.asarray(new_command, dtype=float).copy()
        if not self.history:
            return (AppliedSegment(self.dt, command),)
        if self.remainder == 0.0:
            segments = (AppliedSegment(self.dt, self.history[0].copy()),)
        else:
            segments = (
                AppliedSegment(self.remainder, self.history[0].copy()),
                AppliedSegment(self.dt - self.remainder, self.history[1].copy()),
            )
        self.history.popleft()
        self.history.append(command)
        return segments
```

`DelayedNonlinearPlant.step` must sequentially call `discrete_step` once per segment, with the segment duration, and return copied state plus applied segments.

- [ ] **Step 3: Write failing augmented and condensed prediction tests**

```python
def test_augmented_seven_step_model_has_expected_dimensions_and_shift():
    ad = np.eye(6)
    bd = np.arange(18, dtype=float).reshape(6, 3)
    az, bz = augment_delay_model(ad, bd, 7)
    assert az.shape == (27, 27)
    assert bz.shape == (27, 3)
    z = np.r_[np.zeros(6), np.arange(21, dtype=float)]
    command = np.array([30.0, 31.0, 32.0])
    next_z = az @ z + bz @ command
    assert_allclose(next_z[:6], bd @ z[6:9])
    assert_allclose(next_z[6:-3], z[9:])
    assert_allclose(next_z[-3:], command)

def test_condensed_prediction_matches_stepwise_ltv_recursion():
    rng = np.random.default_rng(7)
    a_sequence = [np.eye(9) + 0.01 * rng.normal(size=(9, 9)) for _ in range(4)]
    b_sequence = [0.02 * rng.normal(size=(9, 3)) for _ in range(4)]
    z0, controls = rng.normal(size=9), rng.normal(size=12)
    phi, gamma = condense_ltv(a_sequence, b_sequence, state_rows=6)
    expected = stepwise_prediction(a_sequence, b_sequence, z0, controls)[:, :6].reshape(-1)
    assert_allclose(phi @ z0 + gamma @ controls, expected, atol=1e-12)
```

- [ ] **Step 4: Implement augmented and condensed prediction**

```python
def augment_delay_model(ad, bd, delay_steps):
    size = 6 + 3 * delay_steps
    az, bz = np.zeros((size, size)), np.zeros((size, 3))
    az[:6, :6] = ad
    if delay_steps == 0:
        bz[:6] = bd
        return az, bz
    az[:6, 6:9] = bd
    for index in range(delay_steps - 1):
        az[6 + 3 * index:9 + 3 * index,
           9 + 3 * index:12 + 3 * index] = np.eye(3)
    bz[-3:, :] = np.eye(3)
    return az, bz

def condense_ltv(a_sequence, b_sequence, state_rows=6):
    horizon, state_size = len(a_sequence), a_sequence[0].shape[0]
    input_size = b_sequence[0].shape[1]
    phi = np.zeros((state_rows * horizon, state_size))
    gamma = np.zeros((state_rows * horizon, input_size * horizon))
    transition = np.eye(state_size)
    effects = []
    for step, (a, b) in enumerate(zip(a_sequence, b_sequence)):
        transition = a @ transition
        effects = [a @ effect for effect in effects] + [b]
        phi[state_rows * step:state_rows * (step + 1)] = transition[:state_rows]
        for control, effect in enumerate(effects):
            gamma[state_rows * step:state_rows * (step + 1),
                  input_size * control:input_size * (control + 1)] = effect[:state_rows]
    return phi, gamma
```

- [ ] **Step 5: Verify all Task 3 tests and commit**

Run: `python3 -m pytest homo_multirobot_formation_control/ltv_mpc_sim/tests/test_delay.py homo_multirobot_formation_control/ltv_mpc_sim/tests/test_prediction.py -v`

Commit:

```bash
git add homo_multirobot_formation_control/ltv_mpc_sim
git commit -m "实现输入时延对象与LTV增广预测"
```

### Task 4: Leader 参考、固定编队点与前馈

**Files:**
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/reference.py`
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/tests/test_reference.py`

**Interfaces:**
- Produces `LeaderSample(state, map_acceleration)`.
- Produces `CircleLeader(radius, speed, heading_mode).sample(time)` for `fixed` and `tangent` heading.
- Produces `select_fixed_offset(leader_position, follower_position, point_count, radius)`.
- Produces `build_reference_horizon(leader, offset, start_time, horizon, model)` returning state and body feedforward sequences.

- [ ] **Step 1: Write failing trajectory, fixed target, and feedforward tests**

```python
def test_circle_leader_has_requested_radius_and_speed():
    leader = CircleLeader(0.6, 0.25, "fixed")
    sample = leader.sample(1.7)
    assert np.linalg.norm(sample.state[:2]) == pytest.approx(0.6)
    assert np.linalg.norm(sample.map_velocity) == pytest.approx(0.25)
    assert sample.state[2] == pytest.approx(0.0)

def test_tangent_heading_matches_velocity_direction():
    sample = CircleLeader(0.6, 0.25, "tangent").sample(2.3)
    assert wrap_to_pi(sample.state[2] - np.arctan2(sample.map_velocity[1], sample.map_velocity[0])) == pytest.approx(0.0)

def test_formation_offset_is_selected_once_from_initial_positions():
    selection = select_fixed_offset(np.zeros(2), np.array([-0.8, 0.1]), 4, 1.0)
    assert selection.index == 2
    assert_allclose(selection.offset, [-1.0, 0.0])

def test_feedforward_compensates_delay_and_first_order_response():
    leader = CircleLeader(0.6, 0.25, "fixed")
    states, commands = build_reference_horizon(leader, np.array([-1.0, 0.0]), 0.0, 20, model_config())
    expected_time = 0.35
    desired = leader.follower_body_velocity(expected_time)
    derivative = leader.follower_body_velocity_derivative(expected_time)
    assert_allclose(commands[0], desired + np.array([0.43] * 3) * derivative)
```

- [ ] **Step 2: Implement analytic circle samples and fixed selection**

Use `angular_rate=speed/radius`, with

```python
position = radius * np.array([np.cos(phase), np.sin(phase)])
map_velocity = speed * np.array([-np.sin(phase), np.cos(phase)])
map_acceleration = -(speed**2 / radius) * np.array([np.cos(phase), np.sin(phase)])
```

For `fixed`, set `theta=0`, `omega=0`; for `tangent`, set continuous `theta=phase+pi/2`, `omega=angular_rate`. Construct `v_body=R(theta).T @ map_velocity` and its analytic derivative including `-omega J v_body`.

- [ ] **Step 3: Implement horizon reference and feasibility flags**

For each publish time `t+j*dt`, evaluate desired body velocity and derivative at `t+j*dt+Td`, then compute `u_ref=nu_ref+T*nu_ref_dot`. Return unmodified feedforward plus Boolean component-wise feasibility against command and slew bounds; do not clip the cost reference.

- [ ] **Step 4: Verify Task 4 and commit**

Run: `python3 -m pytest homo_multirobot_formation_control/ltv_mpc_sim/tests/test_reference.py -v`

Commit:

```bash
git add homo_multirobot_formation_control/ltv_mpc_sim
git commit -m "实现解析Leader参考与固定编队点"
```

### Task 5: 凝聚跟踪 QP 与直接 OSQP 工作区

**Files:**
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/qp.py`
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/tests/test_qp.py`

**Interfaces:**
- Produces `first_difference(horizon, channels=3)`.
- Produces `TrackingQpBuilder.build(...) -> QpData(P,q,A,l,u,timings)` for deviation commands.
- Produces `OsqpWorkspace.solve(qp, warm_start) -> QpSolution` with fixed full sparsity.

- [ ] **Step 1: Write failing Hessian and constraint tests**

```python
def test_tracking_hessian_is_symmetric_positive_definite():
    builder = make_identity_prediction_builder(horizon=5)
    qp = builder.build(zero_tracking_problem())
    assert_allclose(qp.p, qp.p.T, atol=1e-12)
    assert np.linalg.eigvalsh(qp.p).min() > 0.0

def test_first_slew_constraint_uses_previous_published_body_command():
    problem = zero_tracking_problem(previous_body=np.array([0.2, -0.1, 0.3]))
    qp = make_identity_prediction_builder(horizon=3).build(problem)
    zero_delta = np.zeros(9)
    values = qp.a @ zero_delta
    slew_slice = qp.slices["command_slew"]
    assert np.all(values[slew_slice] >= qp.l[slew_slice] - 1e-12)
    assert np.all(values[slew_slice] <= qp.u[slew_slice] + 1e-12)

def test_osqp_solution_obeys_body_command_and_rate_bounds():
    solution = OsqpWorkspace().solve(make_active_constraint_qp(), np.zeros(12))
    assert solution.acceptable
    assert solution.max_primal_violation <= 2e-5
```

- [ ] **Step 2: Implement cost construction in deviation coordinates**

Given `X=x_nominal+G*delta_U`, `U_body=T*(u_nominal+delta_U)`, reference `Xr/Ur`, and difference matrix `D`, construct:

```python
state_error = x_nominal - x_reference
input_error = transform @ u_nominal - u_reference_body
slew_nominal = difference @ (transform @ u_nominal) - previous_vector
p = 2.0 * (
    g.T @ qbar @ g
    + transform.T @ rbar @ transform
    + (difference @ transform).T @ rdbar @ (difference @ transform)
)
q = 2.0 * (
    g.T @ qbar @ state_error
    + transform.T @ rbar @ input_error
    + (difference @ transform).T @ rdbar @ slew_nominal
)
p = 0.5 * (p + p.T)
```

Build stacked constraints for body command, body command slew, and actual body velocity rate. Store named row slices for diagnostics.

- [ ] **Step 3: Implement fixed-pattern direct OSQP**

Create full upper-triangular CSC storage for `P` and full column-major CSC storage for `A`. On first shape, call `solver.setup`; on later calls with identical shape, call `solver.update(Px=..., Ax=..., q=..., l=..., u=...)`. Enable warm start, `polishing`, configured tolerances and maximum iterations. Accept only statuses `solved` and `solved inaccurate`, finite solutions, and primal violation at most `10*eps_abs`.

- [ ] **Step 4: Record separate timings**

Use `perf_counter_ns()` around numeric QP construction, OSQP setup/update, and `solve()`. Store seconds plus `result.info.iter`, status, objective, primal/dual residuals and maximum explicitly recomputed constraint violation.

- [ ] **Step 5: Verify Task 5 and commit**

Run: `python3 -m pytest homo_multirobot_formation_control/ltv_mpc_sim/tests/test_qp.py -v`

Commit:

```bash
git add homo_multirobot_formation_control/ltv_mpc_sim
git commit -m "实现凝聚跟踪QP与直接OSQP求解"
```

### Task 6: body LTV-MPC 与 map 系线性基准

**Files:**
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/controllers.py`
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/tests/test_controllers.py`

**Interfaces:**
- Produces `ControlResult(body_command, native_command, status, fallback, predicted_states, timings, diagnostics)`.
- Produces `BodyLtvMpc.solve(state, body_history, reference, previous_body)`.
- Produces `MapLinearMpc.solve(state, body_history, publication_yaws, reference, previous_body)`.
- Both expose `reset(previous_body)` and never mutate the physical plant.

- [ ] **Step 1: Write failing LTV nominal-rollout and zero-equilibrium tests**

```python
def test_ltv_nominal_rollout_starts_from_measured_augmented_state():
    controller = make_ltv_controller(horizon=20)
    state = np.array([0.2, -0.1, 0.4, 0.1, -0.05, 0.2])
    history = np.tile([0.03, -0.02, 0.01], (7, 1))
    nominal = controller.build_nominal(state, history, zero_reference(20))
    assert_allclose(nominal.states[0], state)
    assert_allclose(nominal.histories[0], history)
    assert_allclose(
        nominal.states[1], discrete_step(state, history[0], 0.05, np.array([0.43] * 3)))

def test_ltv_zero_equilibrium_returns_zero_without_fallback():
    result = make_ltv_controller().solve(
        np.zeros(6), np.zeros((7, 3)), zero_reference(20), np.zeros(3))
    assert result.acceptable
    assert not result.fallback
    assert_allclose(result.body_command, 0.0, atol=2e-6)
```

- [ ] **Step 2: Implement body LTV nominal rollout and solve**

Shift the previous optimal body sequence, append terminal feedforward, and roll the nonlinear nominal state with the supplied actual history. At every prediction step compute `Ad/Bd`, form `Az/Bz`, condense the physical six rows, align reference yaw to nominal yaw, and call `TrackingQpBuilder` with identity native-to-body transform.

Construct the actual velocity-rate constraint using a stacked selector `V`:

```python
velocity_nominal = np.vstack([state[3:], nominal.states[1:, 3:]]).reshape(-1)
velocity_map = stacked_velocity_selector @ gamma
rate_matrix = velocity_difference @ velocity_map / dt
rate_offset = velocity_difference @ velocity_nominal / dt
```

If fixed history rows already violate bounds, set diagnostic `history_unavoidable_violation=True`. If OSQP rejects the QP, return `previous_body` and do not replace the stored optimal sequence.

- [ ] **Step 3: Write failing map-baseline execution and fairness tests**

```python
def test_map_baseline_outputs_body_command_using_current_heading():
    controller = make_map_controller(horizon=20)
    state = np.array([0.0, 0.0, np.pi / 2, 0.0, 0.0, 0.0])
    result = controller.solve(state, np.zeros((7, 3)), np.zeros(7),
                              constant_map_reference(vx=0.2), np.zeros(3))
    assert result.acceptable
    expected = map_to_body(state[2], result.native_command[:2])
    assert_allclose(result.body_command[:2], expected, atol=2e-6)

def test_both_controllers_use_identical_body_bounds():
    for controller in (make_ltv_controller(), make_map_controller()):
        result = solve_large_error(controller)
        assert np.all(np.abs(result.body_command) <= np.array([0.45, 0.45, 0.8]) + 2e-5)
```

- [ ] **Step 4: Implement exact map ZOH and body-frame constraints**

Use the existing analytic linear blocks

```python
decay = np.exp(-dt / tau)
h = tau * (1.0 - decay)
ad = np.block([[np.eye(3), np.diag(h)],
               [np.zeros((3, 3)), np.diag(decay)]])
bd = np.vstack((np.diag(dt - h), np.diag(1.0 - decay)))
```

The native decision is stacked map commands. Build block-diagonal `T_j=diag(R(theta_publish_nominal_j).T,1)` so `U_body=T*U_map`; use `T` for body amplitude, slew, `R`, and `R_delta`. Reconstruct queued map intentions from stored native history; the physical execution history remains body-only. Build a separate delayed first-order body actuator prediction driven by the transformed body command sequence and use it solely for the baseline velocity-rate constraint, while map position prediction remains decoupled.

- [ ] **Step 5: Add failure fallback tests**

```python
def test_infeasible_history_repeats_previous_legal_command_and_reports_reason():
    controller = make_ltv_controller(actual_velocity_rate=[0.01, 0.01, 0.01])
    previous = np.array([0.1, -0.1, 0.2])
    history = np.tile([0.45, -0.45, 0.8], (7, 1))
    result = controller.solve(np.zeros(6), history, zero_reference(20), previous)
    assert result.fallback
    assert result.diagnostics["history_unavoidable_violation"]
    assert_allclose(result.body_command, previous)
```

- [ ] **Step 6: Verify Task 6 and commit**

Run: `python3 -m pytest homo_multirobot_formation_control/ltv_mpc_sim/tests/test_controllers.py -v`

Commit:

```bash
git add homo_multirobot_formation_control/ltv_mpc_sim
git commit -m "实现LTV-MPC与map线性基准控制器"
```

### Task 7: 公平闭环仿真、指标和图表

**Files:**
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/simulation.py`
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/reporting.py`
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/tests/test_simulation.py`
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/tests/test_reporting.py`

**Interfaces:**
- Produces `Scenario(name, leader, duration, initial_follower_state)`.
- Produces `run_case(controller_factory, scenario, config, plant_override=None) -> SimulationLog`.
- Produces `compute_metrics(log, tail_window)`, `write_case_results(path, log, metrics)`, and required plots.

- [ ] **Step 1: Write failing common-plant and fixed-target tests**

```python
def test_controller_cases_construct_same_physical_plant_class_and_independent_queues():
    first = build_case("map_baseline", short_scenario(), default_config())
    second = build_case("body_ltv_mpc", short_scenario(), default_config())
    assert type(first.plant) is type(second.plant) is DelayedNonlinearPlant
    assert first.plant.delay_line is not second.plant.delay_line
    assert_allclose(first.plant.state, second.plant.state)

def test_selected_formation_target_never_changes_during_trial():
    log = run_case(make_ltv_controller, short_tangent_scenario(), default_config())
    assert np.unique(log.target_indices).size == 1
    expected = log.follower_state[:, :2] - log.leader_state[:, :2] - log.offset_map
    assert_allclose(log.position_error, expected)
```

- [ ] **Step 2: Implement one authoritative simulation timeline**

For every sample `k`:

1. Generate exact Leader/reference horizon at `t_k`.
2. Pass copies of measured state and actual published history to the controller.
3. Accept the returned body command or explicit fallback.
4. Append the command to the independent plant delay line and advance the nonlinear plant once.
5. Record command, applied segment(s), state, fixed target, prediction, solver diagnostics, constraint margins and timings.

Do not update the physical state through controller prediction. Preserve unwrapped Follower and Leader yaw in raw data; add wrapped error as a separate field.

- [ ] **Step 3: Write failing metric and artifact tests**

```python
def test_metrics_use_fixed_offset_and_defined_aggregations():
    log = synthetic_log_with_known_errors()
    metrics = compute_metrics(log, tail_window=0.2)
    assert metrics["full_position_mae_m"] == pytest.approx(0.5)
    assert metrics["full_yaw_rms_rad"] == pytest.approx(0.2)
    assert metrics["full_velocity_mae_mps"] == pytest.approx(0.3)

def test_case_writer_creates_required_csv_metadata_and_plots(tmp_path):
    log = run_case(make_ltv_controller, very_short_scenario(), default_config())
    write_case_results(tmp_path, log, compute_metrics(log, 0.1))
    required = {
        "timeseries.csv", "metrics.csv", "solver_statistics.csv",
        "trajectory.png", "position_error.png", "yaw_error.png",
        "velocity_error.png", "body_command_response.png",
        "command_rate.png", "actual_velocity_rate.png", "solver_timing.png",
    }
    assert required <= {path.name for path in tmp_path.iterdir()}
```

- [ ] **Step 4: Implement metrics and violation audit**

Compute full and tail windows for fixed-offset position MAE, wrapped yaw RMS, map velocity-vector difference MAE, command total variation, solver success, fallback count, iterations, construction/solve/total mean and max, and count over 50 ms. For command amplitude, command rate, actual body velocity rate and observed map acceleration, record violation count and maximum positive excess using tolerance `1e-8`.

- [ ] **Step 5: Implement CSV and nine required plots**

Use the `Agg` backend. All labels and legends are English with SI units. `timeseries.csv` must include state/reference/command/applied command/constraint margins/status/timings; `solver_statistics.csv` includes one row per control cycle. Plot constraint bounds on the command/rate panels.

- [ ] **Step 6: Verify Task 7 and commit**

Run: `python3 -m pytest homo_multirobot_formation_control/ltv_mpc_sim/tests/test_simulation.py homo_multirobot_formation_control/ltv_mpc_sim/tests/test_reporting.py -v`

Commit:

```bash
git add homo_multirobot_formation_control/ltv_mpc_sim
git commit -m "实现公平闭环仿真与实验报告"
```

### Task 8: 七类自动实验与可复现清单

**Files:**
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/run_experiments.py`
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/verify_results.py`
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/tests/test_experiments.py`

**Interfaces:**
- Produces `run_suite(config_path, output_dir, suite="main", duration_scale=1.0) -> Path`.
- CLI supports `--config`, `--output-dir`, `--suite {smoke,main}`, and `--duration-scale`.
- `verify_results.py PATH` validates an explicit result directory; `--latest` selects the lexicographically latest timestamp directory under the configured result root.
- Writes exact directory structure documented in the specification.

- [ ] **Step 1: Write failing smoke-suite registration test**

```python
def test_smoke_suite_writes_all_experiment_groups_and_manifest(tmp_path, default_config_path):
    output = run_suite(default_config_path, tmp_path / "run", "smoke", duration_scale=0.01)
    expected = {
        "model_validation", "delay_validation", "circle_fixed_heading",
        "circle_tangent_heading", "horizon_comparison",
        "constraint_validation", "parameter_mismatch",
    }
    assert expected <= {path.name for path in output.iterdir() if path.is_dir()}
    assert (output / "manifest.yaml").is_file()
    assert (output / "config_used.yaml").is_file()
    assert (output / "experiment_summary.csv").is_file()
    assert (output / "experiment_summary.md").is_file()
```

- [ ] **Step 2: Register exact experiment matrix**

Use these deterministic cases:

```python
EXPERIMENTS = {
    "model_validation": ("straight", "spin", "vx_omega", "vx_vy_omega"),
    "delay_validation": ("step_7",),
    "circle_fixed_heading": ("map_baseline", "body_ltv_mpc"),
    "circle_tangent_heading": ("map_baseline", "body_ltv_mpc"),
    "horizon_comparison": tuple((controller, horizon)
                                for controller in ("map_baseline", "body_ltv_mpc")
                                for horizon in (20, 30, 40)),
    "constraint_validation": ("inactive", "command_saturation", "rate_active", "history_infeasible"),
    "parameter_mismatch": ("nominal", "delay_0.30", "delay_0.375", "delay_0.40",
                           "tau_0.34", "tau_0.52", "tau_asymmetric"),
}
```

Open-loop validation writes prediction error tables for nonlinear discrete, one-shot LTV and map linear models. Closed-loop comparisons always create separate `map_baseline/` and `body_ltv_mpc/` children.

Use these exact case parameters so the suite has no hidden scenario defaults:

```python
MODEL_VALIDATION_COMMANDS = {
    "straight": np.array([0.30, 0.00, 0.00]),
    "spin": np.array([0.00, 0.00, 0.50]),
    "vx_omega": np.array([0.30, 0.00, 0.50]),
    "vx_vy_omega": np.array([0.30, -0.20, 0.50]),
}
DELAY_STEP_COMMAND = np.array([0.30, -0.15, 0.40])
CONSTRAINT_CASES = {
    "inactive": {"leader_speed": 0.15},
    "command_saturation": {"leader_speed": 0.55},
    "rate_active": {"command_rate": [0.40, 0.40, 0.60], "initial_position_error": [1.5, -1.0]},
    "history_infeasible": {"actual_velocity_rate": [0.05, 0.05, 0.08],
                           "initial_history": [0.45, -0.45, 0.80]},
}
PLANT_MISMATCH_CASES = {
    "nominal": {"delay": 0.35, "tau": [0.43, 0.43, 0.43]},
    "delay_0.30": {"delay": 0.30, "tau": [0.43, 0.43, 0.43]},
    "delay_0.375": {"delay": 0.375, "tau": [0.43, 0.43, 0.43]},
    "delay_0.40": {"delay": 0.40, "tau": [0.43, 0.43, 0.43]},
    "tau_0.34": {"delay": 0.35, "tau": [0.34, 0.34, 0.34]},
    "tau_0.52": {"delay": 0.35, "tau": [0.52, 0.52, 0.52]},
    "tau_asymmetric": {"delay": 0.35, "tau": [0.34, 0.52, 0.43]},
}
```

- [ ] **Step 3: Implement manifest and summary**

Manifest fields are `started_at`, `seed`, `git_commit`, `git_dirty`, `python`, `numpy`, `scipy`, `osqp`, `matplotlib`, `config_sha256`, and selected suite. Obtain Git information read-only; failure to find Git records `unknown` without aborting numerical runs. Copy the exact source YAML to `config_used.yaml`.

- [ ] **Step 4: Add CLI and deterministic timestamp output**

If `--output-dir` is omitted, use `ltv_mpc_sim/results/YYYYMMDD_HHMMSS`. Refuse to overwrite a non-empty explicit output directory. Set `np.random.default_rng(config.seed)` once and pass it explicitly; deterministic base cases do not sample it.

- [ ] **Step 5: Run smoke suite and tests**

Run:

```bash
python3 -m pytest homo_multirobot_formation_control/ltv_mpc_sim/tests/test_experiments.py -v
python3 homo_multirobot_formation_control/ltv_mpc_sim/run_experiments.py \
  --config homo_multirobot_formation_control/ltv_mpc_sim/config/default.yaml \
  --suite smoke --duration-scale 0.01 --output-dir /tmp/ltv_mpc_smoke
```

Expected: all seven experiment groups, both controller comparison directories, all CSV/PNG artifacts, no uncaught solver failure.

- [ ] **Step 6: Commit**

```bash
git add homo_multirobot_formation_control/ltv_mpc_sim
git commit -m "增加LTV-MPC完整数值实验入口"
```

### Task 9: 数学文档、全量验证与代表性结果

**Files:**
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/MODEL.md`
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/README.md`
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/tests/test_documentation.py`
- Create: `homo_multirobot_formation_control/ltv_mpc_sim/results/<timestamp>/...` (generated, ignored)

**Interfaces:**
- Documents continuous/discrete model, Jacobians, 27D augmentation, QP, constraints, experiment commands, metric definitions and limitations.
- Produces one complete `main` result directory and identifies it in the handoff.

- [ ] **Step 1: Write failing documentation contract test**

```python
def test_documentation_contains_required_model_and_reproduction_sections():
    model = MODEL_PATH.read_text(encoding="utf-8")
    readme = README_PATH.read_text(encoding="utf-8")
    for term in ("R(theta) J v_body", "x[k+8]", "27", "Gauss", "OSQP", "stability"):
        assert term in model
    for term in ("pytest", "--suite main", "results/<timestamp>", "config_used.yaml"):
        assert term in readme
```

- [ ] **Step 2: Write `MODEL.md` with exact equations and claims**

Include:

1. state/input definitions and continuous Jacobians;
2. analytic velocity/yaw update plus numerical position integral;
3. complex-step discrete Jacobian and independent finite-difference validation;
4. queue indexing showing `u[k] -> interval [k+7,k+8) -> x[k+8]`;
5. deviation LTV augmentation and nominal rollout;
6. condensed cost and all linear constraints;
7. map baseline conversion and its approximation boundary;
8. metric windows and deterministic statistics;
9. explicit statement that passing tests and good experiments do not prove closed-loop stability.

- [ ] **Step 3: Write `README.md` with exact commands and output tree**

Document dependency check, full tests, smoke suite, main suite, horizon override, and the output tree rooted at `homo_multirobot_formation_control/ltv_mpc_sim/results/<timestamp>/`. State that generated results are ignored and never written to `robot_traj/`.

- [ ] **Step 4: Run complete automated tests**

Run:

```bash
python3 -m pytest homo_multirobot_formation_control/ltv_mpc_sim/tests -v
```

Expected: every test passes with no warnings or skipped correctness tests.

- [ ] **Step 5: Run the main experiment suite**

Run:

```bash
python3 homo_multirobot_formation_control/ltv_mpc_sim/run_experiments.py \
  --config homo_multirobot_formation_control/ltv_mpc_sim/config/default.yaml \
  --suite main
```

Expected: a timestamped result directory containing all seven experiment groups, complete artifacts, zero silent failures, and an aggregate comparison table for map baseline versus body LTV-MPC.

- [ ] **Step 6: Audit results programmatically**

Implement `verify_results.py` as a read-only validator:

```python
def verify_results(root: Path) -> dict[str, int]:
    metric_files = sorted(root.rglob("metrics.csv"))
    if not metric_files:
        raise ValueError("no metrics.csv files found")
    checked_rows = 0
    for metrics_path in metric_files:
        metrics = _read_single_row(metrics_path)
        _require_finite_numeric_metrics(metrics_path, metrics)
        series_path = metrics_path.with_name("timeseries.csv")
        solver_path = metrics_path.with_name("solver_statistics.csv")
        series = _read_rows(series_path)
        solver = _read_rows(solver_path)
        _require_strict_time(series_path, series, "time_s")
        _require_columns(solver_path, solver, {
            "build_ms", "osqp_update_ms", "solve_ms", "total_ms",
            "iterations", "status", "fallback",
        })
        fallback_rows = sum(int(row["fallback"]) for row in solver)
        if fallback_rows != int(float(metrics["fallback_count"])):
            raise ValueError(f"{metrics_path}: fallback count mismatch")
        checked_rows += len(series)
    _verify_aggregate_matches_cases(root / "experiment_summary.csv", metric_files)
    return {"cases": len(metric_files), "timeseries_rows": checked_rows}
```

Run:

```bash
python3 homo_multirobot_formation_control/ltv_mpc_sim/verify_results.py --latest
```

Expected: prints `verified cases=<count> timeseries_rows=<count>` and exits zero. It asserts finite metrics, required columns, strictly increasing time, no unreported fallback, aggregate/per-case consistency, all timing fields, and the summary field `periods_over_50ms`.

- [ ] **Step 7: Run repository-local regression checks**

Run:

```bash
python3 -m pytest homo_multirobot_formation_control/mpc_sim/tests -q
python3 -m pytest homo_multirobot_formation_control/test/test_6d_delay_mpc_interface.py -q
git diff --check
```

Expected: existing Python MPC and interface tests still pass; no whitespace errors.

- [ ] **Step 8: Commit documentation and implementation**

```bash
git add homo_multirobot_formation_control/ltv_mpc_sim/MODEL.md \
        homo_multirobot_formation_control/ltv_mpc_sim/README.md \
        homo_multirobot_formation_control/ltv_mpc_sim/tests/test_documentation.py
git commit -m "完善LTV-MPC模型文档与复现实验说明"
```

- [ ] **Step 9: Final evidence handoff**

Report the exact result directory, test counts, controller comparison metrics, constraint violations, QP success/fallback counts, mean/max construction and solve times, periods over 50 ms, and any result that does not support an LTV advantage. Do not claim strict stability or readiness for ROS/Gazebo integration.
