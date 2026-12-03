# Robot Models

机器人模型

`KinematicModel` describes a six-axis OPW robot. The same model can be used
with plain `Robot` kinematics or with `KinematicsWithShape`.

`KinematicModel` 描述一台六轴 OPW 机器人。同一个模型既可以用于纯 `Robot` 运动学，
也可以用于 `KinematicsWithShape`。

## Import From URDF

从 URDF 导入

Use `Robot.from_urdf_file("robot.urdf", "base_link", "tool0")` to load an
expanded URDF, or `from_urdf_chain(xml, "base_link", "tool0")` to inspect its
model, limits, and base/tool transforms first. See [Importing URDF](urdf.md)
for supported six-axis geometry, units, and joint-limit behavior.

使用 `Robot.from_urdf_file("robot.urdf", "base_link", "tool0")` 加载展开后的 URDF，
或使用 `from_urdf_chain(xml, "base_link", "tool0")` 先检查其模型、限制以及底座/工具
变换。受支持的六轴几何、单位与关节限制行为参见[导入 URDF](urdf.md)。

## Parameters

参数

The seven OPW geometry parameters are:

七个 OPW 几何参数为：

- `a1`
- `a2`
- `b`
- `c1`
- `c2`
- `c3`
- `c4`

They describe the link lengths and offsets in the OPW convention. Use one
consistent unit for all distances. The examples use meters for real robot
models and millimeters in the small hello-world model.

它们在 OPW 约定下描述连杆长度与偏移。所有距离请使用同一个一致的单位。示例中真实机器人
模型使用米，而小型 hello-world 模型使用毫米。

## Offsets

偏移

`offsets` are six joint offsets. They are used to align the robot manufacturer's
zero position with the OPW zero position.

`offsets` 是六个关节偏移，用于把机器人厂商的零位与 OPW 零位对齐。

When `Robot(..., degrees=True)`, offsets are degrees. With
`Robot(..., degrees=False)`, offsets are radians.

当 `Robot(..., degrees=True)` 时，偏移以度为单位；当 `Robot(..., degrees=False)` 时，
偏移以弧度为单位。

```python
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
```

## Axis Flips

轴翻转

`flip_axes` is a tuple of six booleans. Use it when a robot axis rotates in the
opposite direction from the OPW convention.

`flip_axes` 是六个布尔值组成的元组。当某个机器人轴的旋转方向与 OPW 约定相反时使用它。

```python
model = KinematicModel(
    a1=400,
    a2=-250,
    b=0,
    c1=830,
    c2=1175,
    c3=1444,
    c4=230,
    flip_axes=(True, False, True, True, False, True),
)
```

## Built-In Example Models

内置示例模型

The Python examples define reusable model helpers in
[python/examples/_common.py](../python/examples/_common.py):

Python 示例在 [python/examples/_common.py](../python/examples/_common.py) 中定义了可复用
的模型辅助函数：

- `irb2400_10()`
- `staubli_tx2_160l()`
- `staubli_rx160()`

Those helpers are examples, not a complete robot database.

这些辅助函数只是示例，并不是完整的机器人数据库。

## Shaped Robot Models

带形状的机器人模型

A shaped robot is a `KinematicsWithShape` with one mesh per joint plus optional
base, tool, and environment meshes.

带形状的机器人是一个 `KinematicsWithShape`，每个关节对应一个网格，另可附带底座、工具和
环境网格。

Use [create_rx160_robot](../python/examples/_common.py) as the reference shape
setup. It shows the expected mesh order, safety distances, tool transform, base
transform, and environment object placement.

请以 [create_rx160_robot](../python/examples/_common.py) 作为形状配置的参考。它展示了
期望的网格顺序、安全距离、工具变换、底座变换以及环境物体位置。
