# spherical-wrist

`spherical-wrist` 六轴工业机器人运动学库

`spherical-wrist` is a Python package for six-axis industrial robot
kinematics, collision checking, path planning, and visualization.

`spherical-wrist` 是一个 Python 软件包，用于六轴工业机器人的运动学、碰撞检查、路径规划与可视化。

`spherical-wrist` is backed by the [rs-opw-kinematics](https://github.com/bourumir-wyngs/rs-opw-kinematics) crate. It wraps the
same Rust library as [py-opw-kinematics](https://github.com/CEAD-group/py-opw-kinematics), but exposes a broader API surface:
`py-opw-kinematics` intentionally publishes only a selected subset of
`rs-opw-kinematics`.

`spherical-wrist` 由 [rs-opw-kinematics](https://github.com/bourumir-wyngs/rs-opw-kinematics) crate 提供底层支持。它与
[py-opw-kinematics](https://github.com/CEAD-group/py-opw-kinematics) 封装的是同一个 Rust 库，但对外暴露了更广的 API：
`py-opw-kinematics` 有意只发布 `rs-opw-kinematics` 中选定的一个子集。

The goal of `spherical-wrist` is to make the full potential of
`rs-opw-kinematics` available from Python, including collision-free path and
trajectory planning. Collision checking is separate from inverse kinematics,
but collision-aware stroke planning needs both capabilities close together:
available from multiple threads and without repeated Python-Rust boundary
crossing overhead.

`spherical-wrist` 的目标是把 `rs-opw-kinematics` 的全部能力提供给 Python，包括无碰撞的路径
与轨迹规划。碰撞检查与逆运动学是彼此独立的，但考虑碰撞的描绘规划需要这两项能力紧密配合：
支持多线程调用，且不必反复跨越 Python-Rust 边界而产生额外开销。

The public API is Python first: joint positions are tuples or arrays, poses are SciPy
`RigidTransform` objects, and examples are plain Python scripts.

公开 API 以 Python 为先：关节位置是元组或数组，位姿是 SciPy 的 `RigidTransform` 对象，
示例则是普通的 Python 脚本。

## Install

安装

```bash
python -m pip install spherical-wrist
```

The package requires Python 3.11 or newer.

该软件包要求 Python 3.11 或更高版本。

For local development, source builds, and maturin, see
[Development With Maturin](https://github.com/lituo666/spherical-wrist/blob/master/docs/development-maturin.md). The Rust dependencies
are resolved from crates.io during the build.

本地开发、源码构建以及 maturin 相关说明参见
[使用 Maturin 进行开发](https://github.com/lituo666/spherical-wrist/blob/master/docs/development-maturin.md)。
Rust 依赖在构建期间从 crates.io 解析下载。

## Hello World

Hello World 示例

Create a kinematic model, compute a TCP pose from joint angles, then ask inverse
kinematics for joint solutions that reach the same pose.

创建运动学模型，由关节角计算 TCP 位姿，再让逆运动学求出可达同一位置的所有关节解。

```python
from scipy.spatial.transform import RigidTransform, Rotation
from spherical_wrist import KinematicModel, Robot

model = KinematicModel(
    a1=400,
    a2=-250,
    b=0,
    c1=830,
    c2=1175,
    c3=1444,
    c4=230,
    offsets=(0, 0, 0, 0, 0, 0),
    flip_axes=(True, False, True, True, False, True),
)

robot = Robot(model, degrees=True)

tool = RigidTransform.from_components(
    rotation=Rotation.from_euler("xyz", [0, -90, 0], degrees=True),
    translation=[0, 0, 0],
)

joints = (10, 0, -90, 0, 0, 0)
pose = robot.forward(joints, tool=tool)
solutions = robot.inverse(pose, tool=tool)

print("TCP position:", pose.translation)
print("IK solutions:", solutions)
```

The same script is in [python/examples/readme_intro.py](https://github.com/lituo666/spherical-wrist/blob/master/python/examples/readme_intro.py).

同一脚本位于 [python/examples/readme_intro.py](https://github.com/lituo666/spherical-wrist/blob/master/python/examples/readme_intro.py)。

## What It Does

功能概览

- analytical forward and inverse kinematics for spherical-wrist industrial arms
  球腕工业机械臂的解析正运动学与逆运动学
- URDF import by base and tip link, including fixed adapters, joint limits,
  and base/tool transforms
  按底座与末端连杆导入 URDF，包括固定转接件、关节限制以及底座/工具变换
- continuing inverse kinematics that handles wrist singularities with a
  previous joint position
  带连续性的逆运动学：利用上一关节位置处理腕部奇异位形
- optional joint constraints and solution ranking
  可选的关节约束与解排序
- bulk inverse kinematics, optionally filtering solutions against constraints and collision geometry.
  This method is parallelized, all solutions are returned for each pose
  批量逆运动学，可选择按约束与碰撞几何过滤解。该方法并行执行，且每个位姿都会返回全部解
- 5-DOF inverse kinematics for tools that do not care about J6 rotation
  面向不关心 J6 旋转的工具的 5 自由度逆运动学
- base, tool, frame, and parallelogram transforms
  底座、工具、坐标系与平行四边形变换
- mesh loading and collision/proximity checks
  网格加载与碰撞/接近检查
- shaped robot models with tool, base, and environment geometry
  带工具、底座与环境几何的带形状机器人模型
- RRT joint-space planning
  RRT 关节空间规划
- Cartesian stroke planning with annotated path segments
  带路径段标注的笛卡尔描绘规划
- Bevy-based visualization and path playback
  基于 Bevy 的可视化与路径回放

Starting with version 0.0.4, joint constraint ranges larger than 360° are
absolute limits. For an unrestricted joint, set the range to exactly 360°
(for example, `-180°` to `180°`). See
[Joint Constraints](https://github.com/lituo666/spherical-wrist/blob/master/docs/quickstart.md#joint-constraints).

从 0.0.4 版开始，大于 360° 的关节约束范围表示绝对限制。对于不受限制的关节，请把范围设为
恰好 360°（例如 `-180°` 到 `180°`）。参见
[关节约束](https://github.com/lituo666/spherical-wrist/blob/master/docs/quickstart.md#joint-constraints)。

## Supported singularities

支持的奇异位形

The strong side of this library is support of singularities - critical poses where
two or more joint motions produce the same TCP motion. As OPW robot is clearly defined,
these can be detected (and resolved) from joint positions complemented by robot geometry.
Generic solution does not work at singularity poses.

本库的强项在于对奇异位形的支持——即两个或多个关节运动产生相同 TCP 运动的临界位姿。由于
OPW 机器人有清晰的定义，这类位姿可以结合关节位置与机器人几何被检测出来（并加以求解）。
通用解法在奇异位姿处并不适用。

1. Free base rotation (J1). With `b = 0` and the wrist center on the base rotation axis,
   the position equations cannot determine J1. The solver searches J1 while keeping J2
   and J3 fixed for each arm branch, then recovers compatible wrist angles. The built-in
   Stäubli TX2-140 is tested at such a pose; ABB IRB2400 geometry also permits this case.

   自由底座旋转（J1）。当 `b = 0` 且腕心位于底座旋转轴上时，位置方程无法确定 J1。求解器
   在每个臂分支中固定 J2 与 J3 来搜索 J1，然后恢复相容的腕部角度。内置的 Stäubli TX2-140
   在该位姿下经过测试；ABB IRB2400 的几何也允许这种情况。

2. Free shoulder rotation (J2). When `c2² = a2² + c3²`, the arm can fold completely at
   model `J3 = π - atan2(a2, c3)`. The wrist center returns to the shoulder rotation axis,
   so J2 can vary while J1 and J3 stay fixed. The solver searches this family for
   candidates compatible with wrist orientation and joint limits. Both Stäubli TX2-140
   and TX40 presets have the required equal effective arm lengths.

   自由肩部旋转（J2）。当 `c2² = a2² + c3²` 时，机械臂可以在模型 `J3 = π - atan2(a2, c3)`
   处完全折叠。腕心回到肩部旋转轴上，因此 J2 可以变化而 J1、J3 保持不变。求解器在这一族
   解中搜索与腕部姿态及关节限制相容的候选。Stäubli TX2-140 与 TX40 两组预设都具备所需的
   相等有效臂长。

3. J1 and J2 free together. A fully folded arm with `c2² = a2² + c3²`,
   `a1 = 0`, and `b = 0` places the wrist center at the shoulder on the base axis. Both J1 and J2
   can vary while J3 remains folded. The solver selects J1 slices and searches J2
   within each slice, using wrist-limit boundaries to locate feasible regions.
   Tests use a TX2-140-based geometry with `a1` changed to zero; no unchanged built-in
   preset currently has this combination.

   J1 与 J2 同时自由。在 `c2² = a2² + c3²`、`a1 = 0`、`b = 0` 的完全折叠状态下，腕心位于
   底座轴上的肩点处。J3 保持折叠时，J1 与 J2 都可以变化。求解器选取 J1 的若干切片，并在
   每个切片内搜索 J2，利用腕部限制边界定位可行区域。测试使用把 `a1` 改为零的 TX2-140
   几何；目前没有任何未修改的内置预设具备这种组合。

4. Fully extended or folded elbow. At model `J3 = -atan2(a2, c3)` or
   `J3 = π - atan2(a2, c3)`, the effective arm links are parallel or antiparallel
   and elbow branches merge at the outer or inner reach boundary. The inverse equations
   retain reachable boundary solutions despite arithmetic roundoff. With unequal
   effective lengths, J2 remains determined at the folded boundary. Tests cover both
   boundaries with the ABB IRB2400 preset.

   肘部完全伸展或折叠。在模型 `J3 = -atan2(a2, c3)` 或 `J3 = π - atan2(a2, c3)` 处，
   有效臂连杆平行或反平行，肘部分支在外侧或内侧可达边界处合并。尽管存在算术舍入误差，逆解
   方程仍保留可达的边界解。当有效臂长不相等时，J2 在折叠边界处仍可确定。测试用 ABB
   IRB2400 预设覆盖了这两个边界。

5. Shoulder-cylinder boundary. With a nonzero lateral offset `b`, the wrist center
   can lie exactly `abs(b)` from the base axis. The two shoulder branches meet at this
   boundary, but J1 remains determined. The solver handles the square-root boundary
   with a roundoff allowance. Tests cover the Stäubli TX40 and cases where shoulder
   and elbow boundaries occur together.

   肩部圆柱边界。当横向偏移 `b` 非零时，腕心可能恰好位于距底座轴 `abs(b)` 处。两个肩部分支
   在该边界处相交，但 J1 仍然可确定。求解器以舍入容差处理这个平方根边界。测试覆盖了
   Stäubli TX40 以及肩部与肘部边界同时出现的情形。

6. Wrist joint J5 = 0°. The J4 and J6 axes align, and the target orientation fixes
   only their sum, `J4 + J6`. The solver recovers this phase and chooses a coupled pair
   near the reference. Without joint limits, the required phase correction is split
   equally between J4 and J6. With limits, it selects a possible pair according to the
   configured preference for previous angles and constraint centers.

   腕关节 J5 = 0°。此时 J4 与 J6 的轴线对齐，目标姿态只能确定两者之和 `J4 + J6`。求解器
   恢复这一相位，并在参考位置附近选择一对耦合角。没有关节限制时，所需的相位修正会在 J4
   与 J6 之间平均分配。有限制时，则按所配置的偏好（上一角度或约束中心）选择一对可行的值。

7. Wrist joint at J5 = 180°. The wrist is reversed, so the target fixes the difference,
   `J4 - J6`. Recovery follows the same approach as the zero pole, but the phase correction
   moves J4 and J6 in opposite directions.

   腕关节处于 J5 = 180°。腕部反转，目标姿态确定的是差值 `J4 - J6`。恢复方式与零极点相同，
   但相位修正会让 J4 与 J6 朝相反方向移动。

Arm and wrist singularities can occur together.

臂部与腕部奇异位形可能同时出现。

## Main Examples

主要示例

The most useful examples are:

最常用的示例是：

- [bulk_inverse.py](https://github.com/lituo666/spherical-wrist/blob/master/python/examples/bulk_inverse.py): converts pose stacks
  with both robot types using the bundled RX160 meshes, applies constraints and
  collision filtering, and processes large inputs in chunks without opening a
  window.
- [cartesian_stroke.py](https://github.com/lituo666/spherical-wrist/blob/master/python/examples/cartesian_stroke.py): builds a shaped
  Staubli RX160 robot, plans a Cartesian TCP stroke, annotates the path, and
  plays it in the visualization window.
- [path_planning_rrt.py](https://github.com/lituo666/spherical-wrist/blob/master/python/examples/path_planning_rrt.py): plans a
  collision-free joint-space path between start and goal configurations.

上述三个示例分别是：

- [bulk_inverse.py](https://github.com/lituo666/spherical-wrist/blob/master/python/examples/bulk_inverse.py)：用随包附带的
  RX160 网格，对两种机器人类型批量转换位姿栈，施加约束与碰撞过滤，并分块处理大输入而不打开
  窗口。
- [cartesian_stroke.py](https://github.com/lituo666/spherical-wrist/blob/master/python/examples/cartesian_stroke.py)：构建带形状的
  Staubli RX160 机器人，规划笛卡尔 TCP 描绘路径，为路径加标注，并在可视化窗口中播放。
- [path_planning_rrt.py](https://github.com/lituo666/spherical-wrist/blob/master/python/examples/path_planning_rrt.py)：在起始与
  目标构型之间规划一条无碰撞的关节空间路径。

Run them with:

运行它们：

```bash
python python/examples/bulk_inverse.py
python python/examples/cartesian_stroke.py
python python/examples/path_planning_rrt.py
```

If your shell has ROS or another global Python stack on `PYTHONPATH`, unset it
for these commands:

如果你的终端中 `PYTHONPATH` 带有 ROS 或另一套全局 Python 栈，请为这些命令取消该变量：

```bash
env -u PYTHONPATH python python/examples/cartesian_stroke.py
```

See [Examples](https://github.com/lituo666/spherical-wrist/blob/master/python/examples/README.md) for the full example catalog.

完整示例目录参见[示例](https://github.com/lituo666/spherical-wrist/blob/master/python/examples/README.md)。

## Visualization Requirements

可视化环境要求

The default release includes visualization tools that are important for trying
out the package easily and checking if the robot is properly configured.
Headless release for advanced users who have RViz or comparable visualization
as an alternative is planned.

默认发行版包含可视化工具，它们对轻松试用本软件包、检查机器人配置是否正确非常重要。面向
已改用 RViz 或类似可视化工具的高级用户的无界面（headless）发行版已在计划中。

Non-visual kinematics, collision, and planning APIs need only the Python
dependencies installed by pip. Visualization opens a Bevy/wgpu desktop window,
so it also needs a graphical session and a working GPU driver.

非可视化的运动学、碰撞与规划 API 只需要 pip 安装的 Python 依赖。可视化会打开 Bevy/wgpu
桌面窗口，因此还需要图形会话以及可正常工作的 GPU 驱动。

Linux:

Linux：

- run inside an X11 or Wayland desktop session; headless servers and minimal
  containers need a display server or virtual display setup
  在 X11 或 Wayland 桌面会话中运行；无头服务器与最小化容器需要显示服务器或虚拟显示环境
- install GPU runtime drivers, including a Vulkan driver such as
  `mesa-vulkan-drivers`, `vulkan-radeon`, `vulkan-intel`, or the appropriate
  NVIDIA driver package for your system
  安装 GPU 运行时驱动，包括 Vulkan 驱动，例如 `mesa-vulkan-drivers`、`vulkan-radeon`、
  `vulkan-intel`，或适合你系统的 NVIDIA 驱动包
- if building from source, install Bevy's native build dependencies:
  `g++`, `pkg-config`, `libx11-dev`, `libasound2-dev`, `libudev-dev`,
  `libxkbcommon-x11-0`, `libwayland-dev`, and `libxkbcommon-dev`
  若从源码构建，请安装 Bevy 的原生构建依赖：`g++`、`pkg-config`、`libx11-dev`、
  `libasound2-dev`、`libudev-dev`、`libxkbcommon-x11-0`、`libwayland-dev` 与
  `libxkbcommon-dev`

macOS:

macOS：

- run in a normal graphical login session on a Metal-capable Mac
  在支持 Metal 的 Mac 上以正常的图形登录会话运行
- prebuilt wheels should not require Xcode or command line tools at runtime
  预编译 wheel 在运行时不需要 Xcode 或命令行工具
- source builds require Apple's command line tools or Xcode
  源码构建需要 Apple 命令行工具或 Xcode

Windows:

Windows：

- run in a normal graphical desktop session with current GPU drivers
  在正常的图形桌面会话中运行，并保持 GPU 驱动为较新版本
- prebuilt wheels should not require Visual Studio Build Tools at runtime
  预编译 wheel 在运行时不需要 Visual Studio 生成工具
- source builds require the Visual Studio C++ build tools and a Windows SDK
  源码构建需要 Visual Studio C++ 生成工具与 Windows SDK

## Documentation

文档

- [Installation](https://github.com/lituo666/spherical-wrist/blob/master/docs/installation.md)
- [Quickstart](https://github.com/lituo666/spherical-wrist/blob/master/docs/quickstart.md)
- [Core Concepts](https://github.com/lituo666/spherical-wrist/blob/master/docs/concepts.md)
- [Robot Models](https://github.com/lituo666/spherical-wrist/blob/master/docs/robots.md)
- [Importing URDF](https://github.com/lituo666/spherical-wrist/blob/master/docs/urdf.md)
- [Transforms And Units](https://github.com/lituo666/spherical-wrist/blob/master/docs/transforms-and-units.md)
- [Bulk Inverse Kinematics](https://github.com/lituo666/spherical-wrist/blob/master/docs/bulk-inverse.md)
- [Jacobian](https://github.com/lituo666/spherical-wrist/blob/master/docs/jacobian.md)
- [Meshes And Collisions](https://github.com/lituo666/spherical-wrist/blob/master/docs/meshes-and-collisions.md)
- [Path Planning](https://github.com/lituo666/spherical-wrist/blob/master/docs/path-planning.md)
- [Visualization](https://github.com/lituo666/spherical-wrist/blob/master/docs/visualization.md)
- [API Reference](https://github.com/lituo666/spherical-wrist/blob/master/docs/api-reference.md)
- [Troubleshooting](https://github.com/lituo666/spherical-wrist/blob/master/docs/troubleshooting.md)
- [Development With Maturin](https://github.com/lituo666/spherical-wrist/blob/master/docs/development-maturin.md)

## Project Links

项目链接

Please use the [GitHub repository](https://github.com/lituo666/spherical-wrist)
to raise issues and provide merge requests. The core Rust implementation is
[rs-opw-kinematics](https://github.com/bourumir-wyngs/rs-opw-kinematics). A useful
background article is
[An Analytical Solution of the Inverse Kinematics Problem of Industrial Serial Manipulators with an Ortho-parallel Basis and a Spherical Wrist](https://www.researchgate.net/publication/264212870_An_Analytical_Solution_of_the_Inverse_Kinematics_Problem_of_Industrial_Serial_Manipulators_with_an_Ortho-parallel_Basis_and_a_Spherical_Wrist).

请通过 [GitHub 仓库](https://github.com/lituo666/spherical-wrist) 提交问题与合并请求。
核心 Rust 实现是 [rs-opw-kinematics](https://github.com/bourumir-wyngs/rs-opw-kinematics)。
一篇有用的背景文章是
[An Analytical Solution of the Inverse Kinematics Problem of Industrial Serial Manipulators with an Ortho-parallel Basis and a Spherical Wrist](https://www.researchgate.net/publication/264212870_An_Analytical_Solution_of_the_Inverse_Kinematics_Problem_of_Industrial_Serial_Manipulators_with_an_Ortho-parallel_Basis_and_a_Spherical_Wrist)
（带正交平行底座与球腕的工业串联机械臂逆运动学问题的解析解）。

## Use cases

使用场景

Use `Robot` when you only need kinematics. It provides forward
kinematics for all roboto joints, not only the tool-tip pose.

仅需运动学时使用 `Robot`。它为所有机器人关节提供正运动学，而不仅仅是工具末端位姿。

Use `KinematicsWithShape` when robot geometry matters: collision checks,
distance queries, path planning, or visualization.

当机器人几何重要时使用 `KinematicsWithShape`：碰撞检查、距离查询、路径规划或可视化。

Use `inverse_multiple` on either robot type to convert large stacks of SciPy
`RigidTransform` poses to a list of solution lists. Each pose is solved
independently in parallel; constraints and the shaped robot's collision policy
filter its solutions. See the
[bulk conversion guide](https://github.com/lituo666/spherical-wrist/blob/master/docs/bulk-inverse.md).

在任一机器人类型上使用 `inverse_multiple`，可把大规模 SciPy `RigidTransform` 位姿栈转换为
“解列表的列表”。每个位姿都并行独立求解；约束与带形状机器人的碰撞策略会过滤其解。参见
[批量转换指南](https://github.com/lituo666/spherical-wrist/blob/master/docs/bulk-inverse.md)。

Use `RRTPlanner` when you want to move the robot between the two known poses.
It plans a collision-free joint-space path between them and can
enforce a configurable safety distance around geometry. That margin matters in
real cells: calibration error can otherwise turn a mathematically valid
near-contact path into brief surface contact, resulting in scratches, or robot damage.

当你需要在两个已知位姿之间移动机器人时，使用 `RRTPlanner`。它在两者之间规划一条无碰撞的
关节空间路径，并可对几何施加可配置的安全距离。这一余量在真实工位中很重要：否则标定误差
可能让数学上合法、接近接触的路径变成短暂的表面接触，造成划伤甚至机器人损坏。

Use `CartesianPlanner` when the tool center point must follow a Cartesian
stroke defined by poses. It can start from an arbitrary robot pose, plan the landing into
best suitable joint configuration for the stroke when alternatives exist, and plan a
collision-free path that follows the Cartesian line. Simple joint interpolation
does not provide that guarantee.

当工具中心点必须沿由位姿定义的笛卡尔描绘路径运动时，使用 `CartesianPlanner`。它可以从任意
机器人位姿起步，在存在多种选择时为描绘段规划进入最合适关节构型的降落过程，并规划一条沿
笛卡尔直线运动的无碰撞路径。简单的关节插值无法提供这种保证。
