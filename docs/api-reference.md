# API Reference

API 参考

This page is a compact map of the public Python API. Use IDE tooltips and the
Python wrapper docstrings for exact signatures.

本页是公开 Python API 的紧凑概览。精确签名请使用 IDE 提示与 Python 包装层的文档字符串。

## Types

类型

`Joints`
: Tuple of six floats: J1 through J6.
  / 六个浮点数组成的元组：J1 到 J6。

`TcpBox`
: Three `(min, max)` pairs for visualization TCP controls: x, y, z.
  / 可视化 TCP 控件使用的三组 `(min, max)` 值：x、y、z。

`KinematicModel`
: OPW geometry parameters, offsets, and axis flips.
  / OPW 几何参数、偏移与轴翻转。

`Robot`
: Kinematics-only robot.
  / 仅包含运动学的机器人。

`UrdfChain`
: Imported OPW model, base/tool transforms, and six position limits.
  / 导入的 OPW 模型、底座/工具变换以及六个位置限制。

`UrdfJointLimit`
: Imported limit with `kind` (`"bounded"`, `"continuous"`, or `"unspecified"`)
  and optional `lower`/`upper` endpoints.
  / 导入的限制，包含 `kind`（`"bounded"`、`"continuous"` 或 `"unspecified"`）以及
  可选的 `lower`/`upper` 端点。

`Frame`
: Working-frame retargeting transform. Build with `Frame.from_tie(...)` when
  the measured target tie points may include uniform scale.
  / 工作坐标系重定向变换。当实测目标对应点可能包含均匀缩放时，用 `Frame.from_tie(...)`
  构建。

`KinematicsWithShape`
: Robot with six joint meshes and optional collision geometry.
  / 带六个关节网格和可选碰撞几何的机器人。

`Mesh`
: Triangle mesh with loading, transforms, and pairwise collision checks.
  / 三角网格，支持加载、变换与两两碰撞检查。

`Constraints`
: Joint limits and IK sorting preference.
  Starting with version 0.0.4, ranges wider than 360° define absolute limits on joint
  travel. This supports joints that can rotate through multiple yet limited number of turns.
  Use a range of exactly 360° (for example, `-180°` to `180°`) for an
  unrestricted joint, or exactly `2 * pi` radians with `radians=True`.
  See [Joint Constraints](quickstart.md#joint-constraints) for an example.
  / 关节限制与逆运动学排序偏好。从 0.0.4 版开始，宽于 360° 的范围定义关节行程的绝对限制，
  以支持可以旋转多圈但圈数有限的关节。对于不受限的关节，请使用恰好 360° 的范围（例如
  `-180°` 到 `180°`），或在 `radians=True` 时使用恰好 `2 * pi` 弧度。示例参见
  [关节约束](quickstart.md#joint-constraints)。

`SafetyDistances`
: Collision/proximity policy for robot, tool, base, and environment pairs.
  / 针对机器人、工具、底座与环境物体对的碰撞/接近策略。

`RRTPlanner`
: Joint-space collision-free planner.
  / 关节空间无碰撞规划器。

`CartesianPlanner`
: Cartesian TCP stroke planner.
  / 笛卡尔 TCP 描绘规划器。

`AnnotatedJoints`
: Cartesian planner output item with `joints`, `flags`, and `move_into`.
  / 笛卡尔规划器的输出项，包含 `joints`、`flags` 与 `move_into`。

`VisualizationHandle`
: Non-blocking visualization window control handle.
  / 非阻塞可视化窗口的控制句柄。

`Jacobian`
: Numerical 6x6 TCP Jacobian for one robot joint configuration.
  / 针对某一机器人关节构型的数值 6x6 TCP 雅可比。

`BatchPoseError`
: `ValueError` subclass raised when bulk inverse validation rejects a pose
  matrix. Its integer `pose_index` is the zero-based index in the supplied
  batch; `__cause__` is the original validation `ValueError`. Import it from
  `spherical_wrist`. If several poses are invalid, parallel validation may
  report any one of their indices. Whole-batch shape and type errors remain
  ordinary `ValueError` or `TypeError` exceptions without `pose_index`.
  / 批量逆运动学校验拒绝某个位姿矩阵时抛出的 `ValueError` 子类。其整数属性
  `pose_index` 是在所提供批次中的零基索引；`__cause__` 是原始的校验 `ValueError`。
  从 `spherical_wrist` 导入。如果多个位姿无效，并行校验可能报告其中任意一个的索引。
  整批的形状与类型错误仍是普通的 `ValueError` 或 `TypeError` 异常，不带 `pose_index`。

## Constants

常量

Joint and collision object angle indices in a pose array:

位姿数组中关节与碰撞物体的角度索引：

- `J1`, `J2`, `J3`, `J4`, `J5`, `J6`
- `J_TOOL`
- `J_BASE`

Constraint sorting:

约束排序：

- `BY_PREV`
- `BY_CONSTRAINTS`
- `CONSTRAINT_CENTERED`

Safety:

安全：

- `NEVER_COLLIDES`
- `TOUCH_ONLY`
- `CHECK_MODE_ALL`
- `CHECK_MODE_FIRST_COLLISION_ONLY`
- `CHECK_MODE_NO_CHECK`

Cartesian path flags:

笛卡尔路径标志：

- `PATH_FLAG_ONBOARDING`
- `PATH_FLAG_TRACE`
- `PATH_FLAG_LIN_INTERP`
- `PATH_FLAG_LAND`
- `PATH_FLAG_LANDING`
- `PATH_FLAG_PARK`
- `PATH_FLAG_PARKING`
- `PATH_FLAG_FORWARDS`
- `PATH_FLAG_BACKWARDS`
- `PATH_FLAG_RECONFIGURING`
- `PATH_FLAG_ORIGINAL`
- `PATH_FLAG_DEBUG`

Move kinds:

移动类型：

- `MOVE_KIND_JOINT`
- `MOVE_KIND_CARTESIAN`

## `Robot`

```python
Robot(
    kinematic_model,
    degrees=True,
    tool=None,
    base=None,
    frame=None,
    parallelogram=None,
    constraints=None,
)
```

Main methods:

主要方法：

- `from_urdf(xml, base_link, tip_link, *, degrees=True, sorting_weight=BY_PREV)`
- `from_urdf_file(path, base_link, tip_link, *, degrees=True, sorting_weight=BY_PREV)`
- `forward(joints, tool=None, ee_transform=None)`
- `inverse(pose, current_joints=None, tool=None, ee_transform=None)`
- `inverse_multiple(poses, ee_transform=None, *, tool=None)`
- `inverse_continuing(pose, previous_joints, tool=None, ee_transform=None)`
- `inverse_5dof(pose, j6=0.0, tool=None, ee_transform=None)`
- `inverse_continuing_5dof(pose, previous_joints, tool=None, ee_transform=None)`
- `forward_with_joint_poses(joints)`

`frame` accepts either a SciPy `RigidTransform` or `Frame.from_tie(...)`.
Base and tool transforms are rigid. A `Frame` may include uniform scale and is
applied to the final TCP pose.

`frame` 接受 SciPy `RigidTransform` 或 `Frame.from_tie(...)`。底座与工具变换是刚性的。
`Frame` 可以包含均匀缩放，并作用于最终的 TCP 位姿。

`inverse_multiple` accepts a SciPy `RigidTransform` stack or a sequence of
transforms and returns `list[list[Joints]]`, with one list of constraint-filtered
solutions per input pose. A single transform produces one output list; an empty
sequence returns `[]`. Empty per-pose lists represent targets with no valid
solutions. Every pose is solved independently using the behavior of
`inverse(pose)` with its default `current_joints=None`. Solving runs in parallel
in Rust with the GIL released. See
[Bulk Inverse Kinematics](bulk-inverse.md) for input examples, memory usage,
and handling `BatchPoseError` by pose index.

`inverse_multiple` 接受 SciPy `RigidTransform` 栈或变换序列，返回
`list[list[Joints]]`，每个输入位姿对应一个经约束过滤的解列表。单个变换产生一个输出列表；
空序列返回 `[]`。每个位姿的空列表表示该目标没有有效解。每个位姿都按照使用默认
`current_joints=None` 的 `inverse(pose)` 行为独立求解。求解在 Rust 中并行执行并释放
GIL。输入示例、内存使用以及按位姿索引处理 `BatchPoseError` 参见
[批量逆运动学](bulk-inverse.md)。

## URDF Import

URDF 导入

```python
from_urdf_chain(xml, base_link, tip_link, *, degrees=True) -> UrdfChain
```

Read-only chain properties: `degrees`, `kinematic_model`, `base`, `tool`,
`limits`. Model offsets and limit endpoints use the selected angle unit;
base/tool transforms are SciPy `RigidTransform` values with translations in
meters. Limit endpoints are `None` for unrestricted joints.

链的只读属性：`degrees`、`kinematic_model`、`base`、`tool`、`limits`。模型偏移与限制
端点使用所选的角度单位；底座/工具变换是 SciPy `RigidTransform` 值，其平移以米为单位。
不受限关节的限制端点为 `None`。

- `chain.constraints(sorting_weight=BY_PREV) -> Constraints`
- `chain.to_robot(sorting_weight=BY_PREV) -> Robot`

See [Importing URDF](urdf.md) for path selection, supported geometry,
base/tool composition, and conversion of raw bounds into solver constraints.

路径选择、受支持的几何、底座/工具合成以及原始边界到求解器约束的转换参见
[导入 URDF](urdf.md)。

## `Frame`

```python
Frame.from_tie(
    original_tie_points,
    target_tie_points,
)
```

`original_tie_points` and `target_tie_points` must each have shape `(3, 3)`.
Each row is one `[x, y, z]` tie point. The target points may be translated,
rotated, and uniformly scaled relative to the original points. Non-uniform
scale and shear are rejected.

`original_tie_points` 与 `target_tie_points` 的形状必须都是 `(3, 3)`。每一行是一个
`[x, y, z]` 对应点。相对于原始点，目标点可以平移、旋转并均匀缩放。非均匀缩放与剪切会被
拒绝。

Main properties and methods:

主要属性与方法：

- `scale` — 缩放
- `translation` — 平移
- `as_matrix()` — 转为矩阵
- `transform_pose(pose)` — 变换位姿
- `inverse_transform_pose(pose)` — 逆变换位姿

## `KinematicsWithShape`

```python
KinematicsWithShape(
    kinematic_model,
    joint_meshes,
    degrees=True,
    constraints=None,
    base=None,
    tool=None,
    parallelogram=None,
    base_mesh=None,
    tool_mesh=None,
    environment=(),
    safety=None,
    first_collision_only=False,
)
```

Main methods:

主要方法：

- `forward`
- `inverse`
- `inverse_multiple(poses)`
- `inverse_continuing`
- `inverse_5dof`
- `inverse_continuing_5dof`
- `forward_with_joint_poses`
- `collides`
- `collision_details`
- `near`
- `non_colliding_offsets`
- `positioned_robot`
- `visualize`

`inverse_multiple` uses the same input and output format as the `Robot` method
and additionally filters solutions using the shaped robot's configured
collision and safety policy. Setting safety mode to `"no_check"` disables
collision checks, as it does for scalar `inverse`.

`inverse_multiple` 使用与 `Robot` 方法相同的输入输出格式，并额外使用带形状机器人配置的
碰撞与安全策略过滤解。把安全模式设为 `"no_check"` 会禁用碰撞检查，与标量 `inverse` 相同。

## Planners

规划器

```python
RRTPlanner(
    step_size_joint_space=3.0,
    max_try=2000,
    debug=False,
    radians=False,
    smooth=0,
)
```

```python
CartesianPlanner(
    check_step_m=0.02,
    check_step_rad=3.0,
    max_transition_cost=3.0,
    transition_coefficients=None,
    linear_recursion_depth=8,
    rrt=None,
    allow_reconfigure=True,
    max_solutions_await=3,
    include_linear_interpolation=True,
    debug=False,
    radians=False,
)
```

See [Path Planning](path-planning.md) for how to use them.

使用方法参见[路径规划](path-planning.md)。

## `Jacobian`

```python
Jacobian(robot, joints, epsilon=1e-6, tool=None, ee_transform=None)
```

Main methods:

主要方法：

- `matrix(radians=False)`
- `velocities(linear_velocity, angular_velocity=(0.0, 0.0, 0.0), radians=False)`
- `velocities_fixed(vx, vy, vz, radians=False)`
- `velocities_from_vector(twist, radians=False)`
- `torques(force, torque=(0.0, 0.0, 0.0), radians=False)`
- `torques_from_vector(wrench, radians=False)`

See [Jacobian](jacobian.md) for row order, units, and examples.

行顺序、单位与示例参见[雅可比](jacobian.md)。
