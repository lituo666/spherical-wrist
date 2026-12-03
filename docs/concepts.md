# Core Concepts

核心概念

`spherical-wrist` has a small set of core types. Understanding which one to use
is more important than memorizing every method.

`spherical-wrist` 只有少量核心类型。弄清该用哪一个，比记住每个方法更重要。

## `KinematicModel`

`KinematicModel` stores the OPW geometry:

`KinematicModel` 保存 OPW 几何：

- `a1`, `a2`, `b`, `c1`, `c2`, `c3`, `c4`
- six joint offsets — 六个关节偏移
- six axis flip flags — 六个轴翻转标志

The OPW convention assumes a six-axis arm with an ortho-parallel base and a
spherical wrist. Offsets and axis flips adapt a manufacturer zero position to
that convention.

OPW 约定假定机械臂具有正交平行底座和球腕，共六个轴。偏移和轴翻转用于把厂商的零位
适配到该约定。

See [Robot Models](robots.md).

参见[机器人模型](robots.md)。

## `Robot`

Use `Robot` for kinematics only:

仅需运动学时使用 `Robot`：

- `forward`
- `inverse`
- `inverse_multiple`
- `inverse_continuing`
- `inverse_5dof`
- `forward_with_joint_poses`

`Robot` does not know about meshes, self-collision, or environment objects.

`Robot` 不涉及网格、自碰撞或环境物体。

Use `inverse_multiple` for many independent TCP poses. It returns one list of
constraint-filtered joint solutions per pose, solving in parallel in Rust while
releasing the GIL. See [Bulk Inverse Kinematics](bulk-inverse.md).

大量相互独立的 TCP 位姿请使用 `inverse_multiple`。它针对每个位姿返回一个经约束过滤
的关节解列表，在 Rust 中并行求解并释放 GIL。参见[批量逆运动学](bulk-inverse.md)。

Wrist singularities are handled by the inverse solver. Use
`inverse_continuing(pose, previous_joints)` to preserve joint continuity near
singularities; the separate `kinematic_singularity` classifier was removed in
the migration to rs-opw-kinematics 3.0.

腕部奇异位形由逆解器处理。使用 `inverse_continuing(pose, previous_joints)` 可在奇异
位形附近保持关节连续性；在迁移到 rs-opw-kinematics 3.0 时，独立的
`kinematic_singularity` 分类器已被移除。

## `KinematicsWithShape`

Use `KinematicsWithShape` when geometry matters. It combines:

当几何形状重要时使用 `KinematicsWithShape`。它组合了：

- one `KinematicModel` — 一个 `KinematicModel`
- six joint meshes — 六个关节网格
- optional base mesh — 可选的底座网格
- optional tool mesh — 可选的工具网格
- optional environment meshes — 可选的环境网格
- optional constraints — 可选的约束
- optional safety distances — 可选的安全距离

Its IK methods, including `inverse_multiple`, filter out colliding solutions
according to the configured safety policy. Path planning and visualization use
this type.

它的逆运动学方法（包括 `inverse_multiple`）会按所配置的安全策略过滤掉碰撞解。路径规划
和可视化都使用该类型。

## `Mesh`

`Mesh` represents a triangle mesh loaded from a file or small arrays. It can be
used directly for pairwise collision/proximity checks, or as part of a shaped
robot.

`Mesh` 表示从文件或小规模数组加载的三角网格。它既可直接用于两两之间的碰撞/接近检查，
也可作为带形状机器人的一部分。

## `SafetyDistances`

`SafetyDistances` controls how close robot parts, tools, and environment
objects may come to each other. A positive distance means "treat this as a
violation even before surfaces touch."

`SafetyDistances` 控制机器人各部件、工具与环境物体之间允许接近到什么程度。正的距离值表示
“即使表面尚未接触，也把这种情况视为违规”。

`NEVER_COLLIDES` disables checks for a specific pair. This is useful for
neighboring links or designed contacts that are always close.

`NEVER_COLLIDES` 对特定的一对物体禁用检查。这适用于相邻连杆或设计上始终靠近的接触。

## `RRTPlanner`

`RRTPlanner` plans a collision-free joint-space path from start joints to goal
joints. Use it when the desired output is simply "move safely from this joint
configuration to that one."

`RRTPlanner` 规划一条从起始关节到目标关节的无碰撞关节空间路径。当期望的输出只是“从这
个关节构型安全地运动到那个关节构型”时，就用它。

## `CartesianPlanner`

`CartesianPlanner` plans a tool path through Cartesian TCP poses. It returns
`AnnotatedJoints` so you can tell which output steps belong to onboarding,
landing, the stroke, parking, or fallback reconfiguration.

`CartesianPlanner` 规划一条穿过笛卡尔 TCP 位姿的工具路径。它返回 `AnnotatedJoints`，
使你能判断哪些输出步骤属于引导（onboarding）、降落（landing）、描绘（stroke）、停放
（parking）或回退重构。

## `VisualizationHandle`

Visualization opens a non-blocking Bevy window and returns a handle. The handle
can set joints, solve and display a target pose, play paths, and close the
window.

可视化会打开一个非阻塞的 Bevy 窗口并返回一个句柄。该句柄可以设置关节、求解并显示目标
位姿、播放路径以及关闭窗口。
