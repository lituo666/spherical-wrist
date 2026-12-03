# Bulk Inverse Kinematics

批量逆运动学

Use `inverse_multiple` to convert many TCP poses in one call. Both `Robot` and
`KinematicsWithShape` solve poses in parallel in Rust with Rayon. Joint
constraints apply to every solution; `KinematicsWithShape` also filters
solutions using its configured collision geometry and safety distances.

使用 `inverse_multiple` 可在一次调用中转换大量 TCP 位姿。`Robot` 与
`KinematicsWithShape` 都借助 Rayon 在 Rust 中并行求解位姿。关节约束作用于每个解；
`KinematicsWithShape` 还会使用其配置的碰撞几何与安全距离过滤解。

## Inputs And Results

输入与结果

The preferred input for large batches is a SciPy `RigidTransform` stack, with
an underlying matrix array of shape `(n, 4, 4)`. A sequence of individual
`RigidTransform` objects is also accepted, but requires Python work to assemble
the matrices. An individual transform is treated as a batch of one, and an
empty sequence returns `[]`.

大规模批量首选 SciPy `RigidTransform` 栈作为输入，其底层矩阵数组形状为 `(n, 4, 4)`。
也接受由单个 `RigidTransform` 对象组成的序列，但需要在 Python 侧组装矩阵。单个变换会被
视为大小为 1 的批次，空序列返回 `[]`。

```python
import numpy as np
from scipy.spatial.transform import RigidTransform
from spherical_wrist import KinematicModel, Robot

model = KinematicModel(
    a1=0.100, a2=-0.135, b=0.0,
    c1=0.615, c2=0.705, c3=0.755, c4=0.085,
    offsets=(0.0, 0.0, -90.0, 0.0, 0.0, 0.0),
)
robot = Robot(model, degrees=True)
joints = (10.0, 20.0, -70.0, 30.0, 20.0, 10.0)

# Build 10,000 targets with a fixed orientation and varying TCP x position.
# 构建 10,000 个朝向固定、TCP x 位置变化的目标位姿。
# Some offsets can leave the reachable workspace and yield empty solution lists.
# 某些偏移可能超出可达工作空间，从而得到空解列表。
matrices = np.repeat(robot.forward(joints).as_matrix()[None, :, :], 10_000, axis=0)
matrices[:, 0, 3] += np.linspace(-0.02, 0.02, len(matrices))
poses = RigidTransform.from_matrix(matrices)
solutions_by_pose = robot.inverse_multiple(poses)

print(len(solutions_by_pose))             # 10,000
print(len(solutions_by_pose[0]))          # number of valid IK solutions for pose 0
                                          # 位姿 0 的有效逆解数量
if solutions_by_pose[0]:
    print(solutions_by_pose[0][0])        # one six-float joint tuple
                                          # 一个含六个浮点数的关节元组
```

The return type is `list[list[Joints]]`. Output item `i` contains all returned
solutions for input pose `i`, preserving input order even when worker threads
finish out of order. Solution counts can differ between poses. An unreachable
pose, or one whose solutions are all rejected by constraints or collision
checks, has an empty list at its original index. Malformed input raises an
exception instead of being treated as an unreachable pose.

返回类型是 `list[list[Joints]]`。输出项 `i` 包含输入位姿 `i` 的所有返回解，即使工作
线程完成顺序不同，也会保持输入顺序。不同位姿的解数量可以不同。不可达的位姿，或其解全部
被约束或碰撞检查拒绝的位姿，会在其原始索引处得到一个空列表。格式错误的输入会抛出异常，
而不会被当作不可达位姿来处理。

Joint input and output use degrees when the robot has `degrees=True`, and
radians when it has `degrees=False`. Pose translations use the model's distance
unit. Base, tool, frame, and parallelogram settings apply as they do for scalar
`inverse` calls. `Robot.inverse_multiple` also accepts a per-call `tool`
transform, or its compatibility alias `ee_transform`. As with scalar calls,
passing a per-call tool when the robot already has a configured tool raises an
error.

当机器人 `degrees=True` 时，关节输入与输出使用度；`degrees=False` 时使用弧度。位姿平移
使用模型的距离单位。底座、工具、坐标系与平行四边形设置的作用方式与标量 `inverse` 调用
相同。`Robot.inverse_multiple` 还接受每次调用传入的 `tool` 变换或其兼容别名
`ee_transform`。与标量调用一样，如果机器人已配置工具变换，再传入每次调用的工具会引发
错误。

Each pose uses the same solving and solution ordering behavior as
`inverse(pose)` with its default `current_joints=None`. The bulk method does not
accept current joints; every pose is solved independently. For sequential
continuity, use `inverse_continuing` with the selected previous solution; for a
collision-free motion through poses, use
[CartesianPlanner](path-planning.md).

每个位姿的求解与解的排序行为与使用默认 `current_joints=None` 的 `inverse(pose)` 相同。
批量方法不接受当前关节，每个位姿都独立求解。若需要顺序连续性，请用选定的上一解调用
`inverse_continuing`；若需要在多个位姿之间做无碰撞运动，请使用
[CartesianPlanner](path-planning.md)。

## Validation Errors

校验错误

When Rust rejects an individual pose matrix, `inverse_multiple` raises
`BatchPoseError`, a subclass of `ValueError`. Its integer `pose_index` attribute
gives the zero-based index within the supplied batch, without parsing the error
message. The message also includes the index and validation reason, and
`__cause__` preserves the original `ValueError`.

当 Rust 拒绝某个位姿矩阵时，`inverse_multiple` 会抛出 `BatchPoseError`，它是
`ValueError` 的子类。其整数属性 `pose_index` 给出在所提供批次中的零基索引，无需解析错误
消息。错误消息同样包含索引与校验原因，`__cause__` 保留原始的 `ValueError`。

```python
from spherical_wrist import BatchPoseError

try:
    solutions_by_pose = robot.inverse_multiple(poses)
except BatchPoseError as exc:
    print(exc.pose_index)
    print(exc.__cause__)  # original matrix validation error
                          # 原始矩阵校验错误
```

For a chunk beginning at `start`, the index in the complete input is
`start + exc.pose_index`. If several matrices are invalid, parallel validation
may report any one of their indices. Whole-batch shape or type errors remain
ordinary `ValueError` or `TypeError` exceptions, without `pose_index`. SciPy may
also reject malformed matrices when constructing `RigidTransform` objects,
before `inverse_multiple` is called.

对于从 `start` 开始的块，在完整输入中的索引为 `start + exc.pose_index`。如果多个矩阵
无效，并行校验可能报告其中任意一个的索引。整批的形状或类型错误仍是普通的 `ValueError`
或 `TypeError` 异常，不带 `pose_index`。SciPy 也可能在构造 `RigidTransform` 对象时、
即在调用 `inverse_multiple` 之前就拒绝格式错误的矩阵。

## Collision Filtering

碰撞过滤

A shaped robot uses the same call and return format:

带形状的机器人使用相同的调用与返回格式：

```python
solutions_by_pose = shaped_robot.inverse_multiple(poses)
```

Every returned configuration satisfies the shaped robot's joint constraints
and passes its configured collision policy. This includes self-collision,
base, tool, and environment checks for the geometry and pairs that are enabled.
`NEVER_COLLIDES` excludes configured pairs; `SafetyDistances(mode="no_check")`
disables collision filtering, matching scalar `inverse` behavior.

每个返回的构型都满足带形状机器人的关节约束，并通过其配置的碰撞策略。这包括针对已启用
的几何与物体对的自身碰撞、底座、工具和环境检查。`NEVER_COLLIDES` 排除已配置的物体对；
`SafetyDistances(mode="no_check")` 禁用碰撞过滤，与标量 `inverse` 的行为一致。

Collision checks apply to the returned joint configurations. They do not check
the motions between poses or choose a continuous branch. See
[Meshes And Collisions](meshes-and-collisions.md) for configuring geometry.

碰撞检查作用于返回的关节构型，不检查位姿之间的运动，也不会选择连续分支。几何配置参见
[网格与碰撞](meshes-and-collisions.md)。

## Large Batches

大规模批量

The binding copies the matrix data into an owned contiguous buffer before
releasing Python's GIL. Validation, IK solving, constraint and collision
filtering, and joint-unit conversion run in Rust while the GIL is released.
Python result objects are created after reacquiring the GIL. A transform stack
avoids a Python loop over input poses, and returned tuples are assembled by the
native binding.

绑定层会先把矩阵数据复制到一个自有的连续缓冲区，然后释放 Python 的 GIL。校验、逆运动学
求解、约束与碰撞过滤以及关节单位转换都在 GIL 释放期间于 Rust 中执行。Python 结果对象
在重新获得 GIL 之后创建。使用变换栈可以避免在 Python 中逐位姿循环，返回的元组由原生绑定
层组装。

All results are materialized for a call. For very large inputs, process chunks
and consume or write each chunk before requesting the next one:

一次调用会实体化全部结果。对于非常大的输入，请分块处理，并在请求下一块之前消费或写出
当前块：

```python
chunk_size = 10_000
for start in range(0, len(poses), chunk_size):
    chunk = poses[start:start + chunk_size]
    solutions = robot.inverse_multiple(chunk)
    # Replace this with writing or processing these results; do not retain
    # every chunk if the goal is to limit result memory.
    # 请把这里替换为写出或处理这些结果；如果目标是限制结果内存，不要保留每个块。
    print(start, sum(len(per_pose) for per_pose in solutions))
```

If the poses themselves are too large to hold in memory, read matrix chunks
from the data source and construct one `RigidTransform` stack per chunk.

如果位姿本身大到无法全部放在内存中，请从数据源读取矩阵块，并为每块构造一个
`RigidTransform` 栈。

Rayon uses its global worker pool. To limit worker threads, set
`RAYON_NUM_THREADS` before the first parallel operation, for example:

Rayon 使用其全局工作线程池。要限制工作线程数，请在第一次并行操作之前设置
`RAYON_NUM_THREADS`，例如：

```bash
RAYON_NUM_THREADS=4 python python/examples/bulk_inverse.py --count 100000 --chunk-size 10000
```

Throughput depends on batch size, geometry complexity, solution counts, and
available CPU cores. For tiny inputs, input conversion, scheduling, and Python
result allocation can dominate. The runnable
[bulk_inverse.py](../python/examples/bulk_inverse.py) example times both robot
types without opening a visualization window. It uses `create_rx160_robot`
from [`_common.py`](../python/examples/_common.py) to load the bundled RX160
meshes for all six links, the base, the tool, and four environment objects.
The comparison `Robot` uses the same RX160 model, base, tool, and joint
constraints, so the shaped robot's collision filtering is the difference
between their results.

吞吐量取决于批量大小、几何复杂度、解的数量以及可用的 CPU 核心数。对于很小的输入，输入
转换、调度与 Python 结果分配可能成为主要开销。可运行的
[bulk_inverse.py](../python/examples/bulk_inverse.py) 示例在不打开可视化窗口的情况下对
两种机器人类型计时。它使用 [`_common.py`](../python/examples/_common.py) 中的
`create_rx160_robot` 加载随包附带的 RX160 网格，涵盖全部六个连杆、底座、工具以及四个
环境物体。用于对比的 `Robot` 使用相同的 RX160 模型、底座、工具和关节约束，因此带形状
机器人的碰撞过滤正是两者结果的差异所在。
