# Quickstart

快速上手

This guide shows the minimal kinematics workflow.

本指南演示最小化的运动学流程。

## Create A Robot

创建机器人

`KinematicModel` stores the OPW geometry parameters. `Robot` exposes plain
kinematics without mesh collision checks.

`KinematicModel` 保存 OPW 几何参数。`Robot` 提供纯运动学计算，不包含网格碰撞检查。

```python
from spherical_wrist import KinematicModel, Robot

model = KinematicModel(
    a1=0.100,
    a2=-0.135,
    b=0.000,
    c1=0.615,
    c2=0.705,
    c3=0.755,
    c4=0.085,
    offsets=(0.0, 0.0, -90.0, 0.0, 0.0, 0.0),
)

robot = Robot(model, degrees=True)
```

With `degrees=True`, all joint values you pass in and receive back are degrees.
Use `degrees=False` if your application works in radians.

当 `degrees=True` 时，你传入和返回的所有关节值都以度为单位。如果你的应用使用弧度，
请改用 `degrees=False`。

## Forward Kinematics

正运动学

```python
joints = (0.0, 5.7296, 11.4592, 17.1887, 0.0, 28.6479)
pose = robot.forward(joints)

print(pose.translation)
print(pose.rotation.as_quat())
```

The returned pose is a SciPy `RigidTransform`.

返回的位姿是一个 SciPy `RigidTransform`。

## Inverse Kinematics

逆运动学

```python
solutions = robot.inverse(pose)

for solution in solutions:
    print(solution)
```

Inverse kinematics returns all valid joint solutions after constraints are
applied.

逆运动学在应用约束之后返回所有有效的关节解。

## Continuing Through Singularities

穿越奇异位形时的连续性

At wrist singularities, several joint combinations may represent the same tool
pose. If you know the previous joint position, pass it to
`inverse_continuing` so the solver can choose a consistent J4/J6 result.

在腕部奇异位形处，多种关节组合可能表示同一个工具位姿。如果你知道上一个关节位置，
请把它传给 `inverse_continuing`，这样求解器就能选出一致的 J4/J6 结果。

```python
previous = (0.0, 6.3025, 12.6051, 17.1887, 5.7296, 28.6479)
solutions = robot.inverse_continuing(pose, previous)
```

Use `CONSTRAINT_CENTERED` when you do not have a real previous position and
want the solution closest to the configured constraint center.

当你没有真实的上一位置、希望得到最接近所配置约束中心的解时，请使用
`CONSTRAINT_CENTERED`。

```python
from spherical_wrist import CONSTRAINT_CENTERED

solutions = robot.inverse_continuing(pose, CONSTRAINT_CENTERED)
```

## Joint Constraints

关节约束

Constraints filter IK results and can also affect sorting.

约束会过滤逆运动学结果，并且也会影响排序。

Starting with version 0.0.4, joint constraint ranges larger than 360° are
absolute limits: the joint angle must stay within the specified bounds,
including its number of turns. For an unrestricted joint, set the range to
exactly 360°, for example from `-180°` to `180°`. With `radians=True`, the
equivalent unrestricted range is exactly `2 * pi` radians.

从 0.0.4 版开始，大于 360° 的关节约束范围表示绝对限制：关节角必须保持在指定边界
之内，包括其圈数。对于不受限制的关节，请把范围设为恰好 360°，例如从 `-180°` 到
`180°`。在 `radians=True` 时，等价的不受限范围是恰好 `2 * pi` 弧度。

```python
from spherical_wrist import BY_PREV, Constraints, Robot

constraints = Constraints(
    from_limits=(-180, -90, -120, -180, -120, -360),
    to_limits=(180, 90, 120, 180, 120, 360),
    sorting_weight=BY_PREV,
)

robot = Robot(model, degrees=True, constraints=constraints)
```

In this example, J1 and J4 are unrestricted because their ranges are exactly
360°. J6 has an absolute limit from `-360°` to `360°` (a 720° range).

在此示例中，J1 和 J4 不受限制，因为它们的范围恰好是 360°。J6 具有从 `-360°` 到
`360°` 的绝对限制（720° 的范围）。

See [Transforms And Units](transforms-and-units.md) for pose conventions and
[Path Planning](path-planning.md) for collision-aware movement.

位姿约定参见[变换与单位](transforms-and-units.md)，考虑碰撞的运动参见[路径规划](path-planning.md)。
