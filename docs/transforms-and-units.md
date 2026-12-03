# Transforms And Units

变换与单位

Robotics bugs often come from unit or frame confusion. This page documents the
Python conventions used by `spherical-wrist`.

机器人程序中的缺陷常常源于单位或坐标系的混淆。本页记录 `spherical-wrist` 使用的 Python
约定。

## Joint Units

关节单位

`Robot(..., degrees=True)` and `KinematicsWithShape(..., degrees=True)` use
degrees for all joint input and output.

`Robot(..., degrees=True)` 与 `KinematicsWithShape(..., degrees=True)` 的所有关节输入和
输出都以度为单位。

```python
robot = Robot(model, degrees=True)
pose = robot.forward((10, 0, -90, 0, 0, 0))
```

Use radians explicitly when needed:

需要时显式使用弧度：

```python
robot = Robot(model, degrees=False)
pose = robot.forward((0.1745, 0, -1.5708, 0, 0, 0))
```

Planner angle-like settings are also degrees by default. Pass `radians=True` to
planner constructors when you provide radians.

规划器中类角度的设置默认也以度为单位。当你提供弧度时，请向规划器构造函数传入
`radians=True`。

## Distance Units

距离单位

The solver does not force meters or millimeters. Choose one distance unit for a
model and keep it consistent:

求解器不强制使用米或毫米。请为一个模型选定一种距离单位并保持一致，涉及：

- model parameters — 模型参数
- mesh scale — 网格缩放
- base/tool translations — 底座/工具平移
- frame translations and frame scale — 坐标系平移与坐标系缩放
- target pose translations — 目标位姿平移
- safety distances — 安全距离

The shaped RX160 examples use meters.

带形状的 RX160 示例使用米。

## Pose Type

位姿类型

Python poses are SciPy `RigidTransform` values.

Python 中的位姿是 SciPy `RigidTransform` 值。

```python
from scipy.spatial.transform import RigidTransform, Rotation

pose = RigidTransform.from_components(
    rotation=Rotation.from_euler("zyx", [90, 0, 0], degrees=True),
    translation=[1.0, 0.0, 1.7],
)
```

For `inverse_multiple`, use a `RigidTransform` stack constructed from matrices
of shape `(n, 4, 4)`, or a sequence of individual transforms. The method returns
one list of joint solutions per pose. See
[Bulk Inverse Kinematics](bulk-inverse.md) for examples and chunking large inputs.

对于 `inverse_multiple`，请使用由形状为 `(n, 4, 4)` 的矩阵构造的 `RigidTransform`
栈，或使用单个变换组成的序列。该方法针对每个位姿返回一个关节解列表。示例与大输入的分块
处理参见[批量逆运动学](bulk-inverse.md)。

## Tool Transform

工具变换

The tool transform is the flange-to-TCP transform. If the same tool is always
attached, put it on the robot:

工具变换是法兰到 TCP 的变换。如果始终安装同一个工具，请把它设置在机器人上：

```python
robot = Robot(model, degrees=True, tool=tool_transform)
pose = robot.forward(joints)
```

If the transform is only needed for one call, pass it as `tool`.

如果该变换仅在单次调用中需要，请以 `tool` 传入。

```python
pose = robot.forward(joints, tool=tool_transform)
solutions = robot.inverse(pose, tool=tool_transform)
```

`ee_transform` is accepted as a compatibility alias for `tool`.

`ee_transform` 可作为 `tool` 的兼容性别名使用。

## Base And Frame

底座与坐标系

`base` places the robot in the world. `frame` retargets the final TCP pose into
a measured working frame. Base and tool transforms must be rigid. A frame
created with `Frame.from_tie(...)` may include uniform scale.

`base` 把机器人放置到世界中。`frame` 把最终的 TCP 位姿重定向到实测的工作坐标系中。底座
与工具变换必须是刚性的。用 `Frame.from_tie(...)` 创建的坐标系可以包含均匀缩放。

```python
from spherical_wrist import Frame, Robot

work_frame = Frame.from_tie(
    original_tie_points=[
        [0.10, 0.00, 0.20],
        [0.20, 0.00, 0.20],
        [0.10, 0.10, 0.20],
    ],
    target_tie_points=[
        [0.12, 0.02, 0.21],
        [0.222, 0.02, 0.21],
        [0.12, 0.122, 0.21],
    ],
)

robot = Robot(
    model,
    degrees=True,
    base=base_transform,
    tool=tool_transform,
    frame=work_frame,
)
```

For `Robot.forward`, transforms are applied as:

对于 `Robot.forward`，变换按如下方式应用：

```text
frame.transform_pose(base * robot.forward(joints) * tool)
```

If `frame` is supplied as a SciPy `RigidTransform`, it is treated as a frame
with scale 1. If it is supplied as `Frame.from_tie(...)`, the scale changes TCP
translations before IK/Jacobian calculations. TCP orientation is rotated by the
frame but is not scaled.

如果 `frame` 以 SciPy `RigidTransform` 提供，则被视为缩放为 1 的坐标系。如果以
`Frame.from_tie(...)` 提供，则在逆运动学/雅可比计算之前，缩放会作用于 TCP 平移。TCP
的姿态会被坐标系旋转，但不会被缩放。

## Joint Poses

关节位姿

`forward_with_joint_poses` returns the six joint poses. For a configured tool,
the sixth pose is still the J6 pose, not the TCP pose. Use `forward` when you
need the TCP.

`forward_with_joint_poses` 返回六个关节位姿。对于已配置工具的情况，第六个位姿仍是 J6
位姿，而不是 TCP 位姿。需要 TCP 时请使用 `forward`。
