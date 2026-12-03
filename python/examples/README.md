# Examples

示例

Run examples from the repository root:

从仓库根目录运行示例：

```bash
python python/examples/readme_intro.py
```

If your environment has ROS or another global Python stack on `PYTHONPATH`, use:

如果你的环境中 `PYTHONPATH` 带有 ROS 或另一套全局 Python 栈，请使用：

```bash
env -u PYTHONPATH python python/examples/readme_intro.py
```

## Start Here

从这里开始

`readme_intro.py`
: Minimal `KinematicModel` plus `Robot.forward` and `Robot.inverse`.
  / 最小化的 `KinematicModel`，加上 `Robot.forward` 与 `Robot.inverse`。

`basic_readme.py`
: Compact version of the Rust README singularity example, translated to the
  Python API.
  / Rust README 中奇异位形示例的精简版，已转换为 Python API。

`basic.py`
: More complete singularity and 5-DOF IK demonstration.
  / 更完整的奇异位形与 5 自由度逆运动学演示。

`bulk_inverse.py`
: Parallel Rust `inverse_multiple` for both `Robot` and `KinematicsWithShape`,
  including joint constraints, environment collision filtering, and chunked pose
  stacks. Uses `create_rx160_robot` from `_common.py` with the bundled RX160 link,
  base, tool, and environment meshes, plus a matching `Robot` for comparison.
  Runs without a window. For example:
  / 为 `Robot` 与 `KinematicsWithShape` 同时演示 Rust 并行 `inverse_multiple`，包括
  关节约束、环境碰撞过滤与分块的位姿栈。使用 `_common.py` 中的 `create_rx160_robot`
  加载随包附带的 RX160 连杆、底座、工具与环境网格，另有与之匹配的 `Robot` 用于对比。
  无需窗口即可运行。例如：

```bash
python python/examples/bulk_inverse.py --count 10000 --chunk-size 2000
```

See [Bulk Inverse Kinematics](../../docs/bulk-inverse.md) for the result format,
GIL behavior, and Rayon thread configuration.

结果格式、GIL 行为与 Rayon 线程配置参见[批量逆运动学](../../docs/bulk-inverse.md)。

## Important Planning Examples

重要的规划示例

`cartesian_stroke.py`
: The main Cartesian planning example. It builds a shaped RX160 robot, plans a
  TCP stroke through Cartesian poses, prints annotated path steps, and plays the
  result in the visualization window.
  / 主要的笛卡尔规划示例。它构建带形状的 RX160 机器人，规划一条穿过笛卡尔位姿的 TCP
  描绘路径，打印带标注的路径步骤，并在可视化窗口中播放结果。

`path_planning_rrt.py`
: Collision-aware joint-space RRT planning from start joints to goal joints.
  Use this when the TCP does not need to follow a specific Cartesian line.
  / 从起始关节到目标关节的、考虑碰撞的关节空间 RRT 规划。当 TCP 不需要沿特定笛卡尔直线
  运动时使用它。

## Geometry And Robot Setup

几何与机器人配置

`complete_visible_robot.py`
: Builds the shaped RX160 robot, checks collisions, solves IK, and opens the
  visualization window.
  / 构建带形状的 RX160 机器人、检查碰撞、求解逆运动学并打开可视化窗口。

`tool_and_base.py`
: Shows persistent base and tool transforms.
  / 展示持久的底座与工具变换。

`frame.py`
: Computes a transport frame, including uniform scale, from three tie point
  pairs and retargets a canonical trajectory.
  / 由三对对应点计算包含均匀缩放的传输坐标系（transport frame），并对一条规范轨迹做
  重定向。

`parallelogram.py`
: Shows parallelogram coupling configuration.
  / 展示平行四边形耦合配置。

`constraints.py`
: Shows joint constraints, constraint-centered solving, and sorting behavior.
  / 展示关节约束、以约束为中心的求解以及排序行为。

`jacobian.py`
: Shows the TCP Jacobian matrix, joint-rate solving, and wrench-to-effort
  mapping.
  / 展示 TCP 雅可比矩阵、关节速率求解以及力旋量到关节力的映射。

`_common.py`
: Shared helper functions and the reference `create_rx160_robot` setup used by
  the shaped robot and planning examples.
  / 共享的辅助函数，以及带形状机器人与规划示例使用的参考配置
  `create_rx160_robot`。

## Windowed Examples

窗口化示例

These examples open the Bevy visualization window:

以下示例会打开 Bevy 可视化窗口：

- `complete_visible_robot.py`
- `path_planning_rrt.py`
- `cartesian_stroke.py`

They require a graphical desktop session.

它们需要图形桌面会话。
