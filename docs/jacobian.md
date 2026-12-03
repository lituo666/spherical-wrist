# Jacobian

雅可比

`Jacobian` computes a numerical 6x6 Jacobian for a robot at one joint
configuration. Use it when you need local differential kinematics:

`Jacobian` 为机器人在某一关节构型处计算数值 6x6 雅可比。当你需要局部微分运动学时使用它：

- map joint rates to TCP twist — 把关节速率映射为 TCP 旋量（twist）
- solve joint rates for a desired TCP velocity — 为期望的 TCP 速度求解关节速率
- map a TCP wrench to generalized joint efforts — 把 TCP 力旋量（wrench）映射为广义关节力

For a runnable script, see
[python/examples/jacobian.py](../python/examples/jacobian.py).

可运行的脚本参见 [python/examples/jacobian.py](../python/examples/jacobian.py)。

## Create A Jacobian

创建雅可比

Use `Robot` when you only need kinematics:

仅需运动学时使用 `Robot`：

```python
from spherical_wrist import Jacobian, Robot

robot = Robot(model, degrees=True)
joints = (0.0, 10.0, -45.0, 25.0, 30.0, 40.0)

jacobian = Jacobian(robot, joints)
```

Configured robot transforms are included. If the `Robot` has `base`, `tool`,
or `frame`, the Jacobian is computed for the same TCP pose as `Robot.forward`.
Base and tool transforms are rigid. The frame may be a rigid SciPy
`RigidTransform` or a scale-aware `Frame` built from tie points.

已配置的机器人变换会被纳入计算。如果 `Robot` 带有 `base`、`tool` 或 `frame`，雅可比
会针对与 `Robot.forward` 相同的 TCP 位姿计算。底座与工具变换是刚性的。坐标系可以是刚性
的 SciPy `RigidTransform`，也可以是由对应点（tie points）构建的、带缩放信息的 `Frame`。

```python
robot = Robot(
    model,
    degrees=True,
    base=base_transform,
    tool=tool_transform,
    frame=frame_transform,
)

jacobian = Jacobian(robot, joints)
```

This follows the same composition documented in
[Transforms And Units](transforms-and-units.md):

这遵循[变换与单位](transforms-and-units.md)中记录的相同合成顺序：

```text
frame.transform_pose(base * robot.forward(joints) * tool)
```

The base transform rotates the reported linear and angular velocity axes. Tool
and frame transforms move the differentiated TCP, so they affect the linear
velocity rows as well as the orientation rows. If the frame has scale, that
scale is included in the translational part of the finite differences. TCP
orientation is rotated by the frame but not scaled.

底座变换会旋转所报告的线速度与角速度的坐标轴。工具与坐标系变换会移动被微分的 TCP，因此
既影响线速度行，也影响姿态行。如果坐标系带缩放，该缩放会包含在有限差分的平移部分中。
TCP 的姿态会被坐标系旋转，但不会被缩放。

If the robot uses a per-call tool transform, pass it when constructing the
Jacobian. The Jacobian is then computed for that TCP, matching
`robot.forward(joints, tool=tool)`.

如果机器人使用每次调用传入的工具变换，请在构造雅可比时也传入它。此时雅可比针对该 TCP
计算，与 `robot.forward(joints, tool=tool)` 一致。

```python
jacobian = Jacobian(robot, joints, tool=tool_transform)
```

`ee_transform` is accepted as a compatibility alias for `tool`.

`ee_transform` 可作为 `tool` 的兼容性别名使用。

Use `KinematicsWithShape` when the robot is already built with collision
geometry:

当机器人已带有碰撞几何构建时，使用 `KinematicsWithShape`：

```python
jacobian = Jacobian(shaped_robot, joints)
```

The matrix itself is kinematic only. Collision geometry does not change the
Jacobian, but using `KinematicsWithShape` keeps the same tool, base, and
parallelogram setup as the shaped robot.

矩阵本身只与运动学有关。碰撞几何不会改变雅可比，但使用 `KinematicsWithShape` 可以保持
与带形状机器人相同的工具、底座和平行四边形设置。

## Matrix Layout

矩阵布局

`matrix()` returns a NumPy array with shape `(6, 6)`.

`matrix()` 返回形状为 `(6, 6)` 的 NumPy 数组。

Rows are ordered as TCP twist components:

各行按 TCP 旋量分量排序：

```text
[vx, vy, vz, wx, wy, wz]
```

Columns are ordered by joint:

各列按关节排序：

```text
[J1, J2, J3, J4, J5, J6]
```

Example:

示例：

```python
import numpy as np

matrix = jacobian.matrix()
joint_rates = np.array([1.0, 0.0, 0.0, 0.0, 0.0, 0.0])
tcp_twist = matrix @ joint_rates
```

`tcp_twist[:3]` is linear velocity in the same distance unit as the robot model
per second. `tcp_twist[3:]` is angular velocity in radians per second.

`tcp_twist[:3]` 是线速度，单位为机器人模型所用的距离单位每秒。`tcp_twist[3:]` 是角速度，
单位为弧度每秒。

## Joint Units

关节单位

By default, `Jacobian` follows the robot's configured joint unit.

默认情况下，`Jacobian` 跟随机器人配置的关节单位。

For a degree-based robot:

对于以度为单位的机器人：

```python
robot = Robot(model, degrees=True)
jacobian = Jacobian(robot, joints_in_degrees)
matrix = jacobian.matrix()
```

`matrix` maps degree/second joint rates to TCP twist.

`matrix` 把度/秒的关节速率映射为 TCP 旋量。

For a radian-based robot:

对于以弧度为单位的机器人：

```python
robot = Robot(model, degrees=False)
jacobian = Jacobian(robot, joints_in_radians)
matrix = jacobian.matrix()
```

`matrix` maps radian/second joint rates to TCP twist.

`matrix` 把弧度/秒的关节速率映射为 TCP 旋量。

Pass `radians=True` to force raw radian joint coordinates even when the robot
uses degrees:

即使机器人使用度，也可以传入 `radians=True` 强制使用原始的弧度关节坐标：

```python
raw = jacobian.matrix(radians=True)
rates_rad_s = jacobian.velocities_from_vector(twist, radians=True)
efforts_per_rad = jacobian.torques_from_vector(wrench, radians=True)
```

This is useful when comparing with textbooks, controllers, or code that assumes
Jacobian columns are derivatives per radian.

当需要与教材、控制器或假定“雅可比各列为对弧度的导数”的代码进行比较时，这很有用。

## Solve Joint Rates

求解关节速率

Use `velocities_from_vector` with a full TCP twist:

使用 `velocities_from_vector` 并传入完整的 TCP 旋量：

```python
twist = (0.02, 0.0, 0.01, 0.0, 0.0, 0.05)
joint_rates = jacobian.velocities_from_vector(twist)
```

The twist order is:

旋量顺序为：

```text
[vx, vy, vz, wx, wy, wz]
```

For split linear and angular vectors:

对于分开的线速度与角速度向量：

```python
joint_rates = jacobian.velocities(
    linear_velocity=(0.02, 0.0, 0.01),
    angular_velocity=(0.0, 0.0, 0.05),
)
```

For pure translation:

对于纯平移：

```python
joint_rates = jacobian.velocities_fixed(0.02, 0.0, 0.01)
```

Returned joint rates use the robot's joint unit by default. For a degree-based
robot they are degrees/second. Pass `radians=True` for radians/second.

返回的关节速率默认使用机器人的关节单位。对于以度为单位的机器人，单位是度/秒。要得到
弧度/秒，请传入 `radians=True`。

## Wrenches And Joint Efforts

力旋量与关节力

Use `torques_from_vector` with a TCP wrench:

使用 `torques_from_vector` 并传入 TCP 力旋量：

```python
wrench = (0.0, 0.0, 25.0, 0.0, 0.0, 2.0)
efforts = jacobian.torques_from_vector(wrench)
```

The wrench order is:

力旋量顺序为：

```text
[fx, fy, fz, tx, ty, tz]
```

For split force and torque vectors:

对于分开的力与力矩向量：

```python
efforts = jacobian.torques(
    force=(0.0, 0.0, 25.0),
    torque=(0.0, 0.0, 2.0),
)
```

Mathematically this computes:

数学上，它计算：

```text
efforts = J.T @ wrench
```

When the robot uses degrees, default efforts are scaled to be consistent with
degree-based generalized coordinates. Pass `radians=True` if you need the raw
per-radian convention.

当机器人使用度时，默认的关节力会被缩放，以与基于度的广义坐标保持一致。如果需要原始的按
弧度约定，请传入 `radians=True`。

## Numerical Differentiation

数值微分

The Jacobian is computed numerically by perturbing each joint by `epsilon`
radians. The default is usually appropriate:

雅可比通过把每个关节扰动 `epsilon` 弧度来数值计算。通常使用默认值即可：

```python
jacobian = Jacobian(robot, joints, epsilon=1e-6)
```

Use a smaller or larger value only if you have a concrete numerical reason.
Too small can amplify floating-point noise. Too large can smear local curvature.

只有在你确实有数值上的理由时才使用更小或更大的值。太小会放大浮点噪声，太大会模糊局部曲率。

## Singularities

奇异位形

Near singular configurations, a direct inverse Jacobian solve may be unstable.
The implementation falls back to damped least squares for velocity solves.

在奇异构型附近，直接求解雅可比逆可能不稳定。该实现会在速度求解时退化为阻尼最小二乘。

This means `velocities_from_vector` can still return a finite least-squares
joint-rate vector at wrist singularities, but the result may not reproduce the
requested twist exactly if the twist is not achievable at that configuration.

这意味着在腕部奇异位形处，`velocities_from_vector` 仍能返回一个有限的最小二乘关节速率
向量，但如果该旋量在该构型下不可实现，结果可能无法精确复现所请求的旋量。

Check reconstruction when this matters:

在这种情况下，请检查重构结果：

```python
matrix = jacobian.matrix()
rates = np.asarray(jacobian.velocities_from_vector(twist))
reconstructed = matrix @ rates
error = np.linalg.norm(reconstructed - np.asarray(twist))
```
