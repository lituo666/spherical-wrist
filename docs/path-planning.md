# Path Planning

路径规划

Path planning requires `KinematicsWithShape`, because the planner must reject
colliding robot states.

路径规划需要 `KinematicsWithShape`，因为规划器必须排除发生碰撞的机器人状态。

Use [path_planning_rrt.py](../python/examples/path_planning_rrt.py) for
joint-space planning and [cartesian_stroke.py](../python/examples/cartesian_stroke.py)
for Cartesian TCP stroke planning.

关节空间规划请使用 [path_planning_rrt.py](../python/examples/path_planning_rrt.py)，
笛卡尔 TCP 描绘（stroke）规划请使用 [cartesian_stroke.py](../python/examples/cartesian_stroke.py)。

## RRT Joint-Space Planning

RRT 关节空间规划

Use `RRTPlanner` when you have start and goal joint configurations.

当你已有起始与目标关节构型时，使用 `RRTPlanner`。

```python
from spherical_wrist import RRTPlanner

planner = RRTPlanner(
    step_size_joint_space=3.0,
    max_try=2000,
    smooth=500,
)

path = planner.plan_rrt(
    robot,
    start=(-120.0, -90.0, -92.51, 18.42, 82.23, 189.35),
    goal=(40.0, -90.0, -92.51, 18.42, 82.23, 189.35),
)
```

The result is a list of joint tuples. Each tuple is in the robot's joint unit.

结果是关节元组组成的列表。每个元组的单位与机器人的关节单位一致。

Important settings:

重要设置：

- `step_size_joint_space`: extension step, degrees by default
  `step_size_joint_space`：扩展步长，默认以度为单位
- `max_try`: maximum expansion attempts
  `max_try`：最大扩展尝试次数
- `smooth`: shortcut smoothing budget
  `smooth`：捷径平滑的预算
- `debug`: print upstream planner diagnostics
  `debug`：打印上游规划器的诊断信息

## Cartesian Stroke Planning

笛卡尔描绘规划

Use `CartesianPlanner` when the TCP must follow Cartesian poses.

当 TCP 必须沿笛卡尔位姿运动时，使用 `CartesianPlanner`。

```python
from spherical_wrist import CartesianPlanner, RRTPlanner

planner = CartesianPlanner(
    check_step_m=0.05,
    check_step_rad=3.0,
    max_transition_cost=15,
    linear_recursion_depth=8,
    rrt=RRTPlanner(step_size_joint_space=2.0, max_try=100),
    allow_reconfigure=False,
    include_linear_interpolation=True,
)

path = planner.plan(
    robot,
    start=start_joints,
    land=landing_pose,
    steps=stroke_poses,
    park=parking_pose,
)
```

The result is a list of `AnnotatedJoints`.

结果是 `AnnotatedJoints` 组成的列表。

Each item has:

每一项包含：

- `joints`: the six joint values — `joints`：六个关节值
- `flags`: bit flags describing the path segment — `flags`：描述该路径段的位标志
- `move_into`: `"joint"` or `"cartesian"` — `move_into`：`"joint"` 或 `"cartesian"`

## Path Flags

路径标志

Common flags:

常用标志：

- `PATH_FLAG_ONBOARDING`: movement from the start configuration toward landing
  `PATH_FLAG_ONBOARDING`：从起始构型朝降落点运动
- `PATH_FLAG_LAND`: the landing pose itself
  `PATH_FLAG_LAND`：降落位姿本身
- `PATH_FLAG_LANDING`: movement between landing and the stroke
  `PATH_FLAG_LANDING`：降落点与描绘段之间的运动
- `PATH_FLAG_TRACE`: the user-requested stroke
  `PATH_FLAG_TRACE`：用户请求的描绘段
- `PATH_FLAG_LIN_INTERP`: generated linear interpolation point
  `PATH_FLAG_LIN_INTERP`：生成的线性插值点
- `PATH_FLAG_PARKING`: movement from stroke toward park
  `PATH_FLAG_PARKING`：从描绘段朝停放点运动
- `PATH_FLAG_PARK`: the final park pose
  `PATH_FLAG_PARK`：最终的停放位姿
- `PATH_FLAG_RECONFIGURING`: fallback joint-space reconfiguration
  `PATH_FLAG_RECONFIGURING`：回退的关节空间重构

`cartesian_stroke.py` contains a small `describe_flags` helper for printing
flag names.

`cartesian_stroke.py` 中包含一个小型辅助函数 `describe_flags`，用于打印标志名称。

## Choosing The Planner

选择规划器

Use RRT if:

在以下情况下使用 RRT：

- the start and goal are joint configurations
  起始与目标都是关节构型
- the path does not need to follow a specific TCP line or shape
  路径不需要沿特定的 TCP 直线或形状
- you only need collision-free relocation
  只需要无碰撞的移动

Use Cartesian planning if:

在以下情况下使用笛卡尔规划：

- the TCP must follow a defined path
  TCP 必须沿一条确定的路径
- you need landing, stroke, and parking phases
  需要降落、描绘和停放阶段
- you need to know which output points belong to each phase
  需要知道哪些输出点属于哪个阶段

## Failure Handling

失败处理

Planning methods raise `ValueError` when no path can be found with the current
settings. Common fixes are:

在当前设置下找不到路径时，规划方法会抛出 `ValueError`。常见的解决办法有：

- use robot visualization tool to check if the path is physically possible
  使用机器人可视化工具检查该路径在物理上是否可行
- increase `max_try` — 增大 `max_try`
- reduce `step_size_joint_space` — 减小 `step_size_joint_space`
- relax `max_transition_cost` — 放宽 `max_transition_cost`
- allow reconfiguration in `CartesianPlanner` (may be acceptable for tasks like surface washing)
  在 `CartesianPlanner` 中允许重构（对于表面清洗之类的任务可能是可接受的）
- inspect collision details for the start, goal, land, and stroke poses
  检查起始、目标、降落与描绘位姿的碰撞详情
