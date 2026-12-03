# Meshes And Collisions

网格与碰撞

Use meshes when you need collision checks, safety distances, path planning, or
realistic visualization.

当你需要碰撞检查、安全距离、路径规划或逼真可视化时，请使用网格。

## Loading Meshes

加载网格

`Mesh.from_path` loads triangle meshes from common formats supported by the
Rust mesh reader.

`Mesh.from_path` 从 Rust 网格读取器支持的常见格式加载三角网格。

```python
from spherical_wrist import Mesh

fixture = Mesh.from_path("fixture.stl")
scaled = Mesh.from_path("part.obj", scale=0.001)
```

For small procedural meshes, use arrays. This example creates a pyramid (tetrahedron):

对于小型程序化网格，可以使用数组。本示例创建一个四棱锥（四面体）：

```python
mesh = Mesh.from_arrays(
    vertices=[
        (0, 0, 0),
        (1, 0, 0),
        (0, 1, 0),
        (0, 0, 1),
    ],
    triangles=[
        (0, 2, 1),
        (0, 1, 3),
        (1, 2, 3),
        (2, 0, 3),
    ],
)
```

## Moving Meshes

移动网格

Use SciPy `RigidTransform` values to place a mesh.

使用 SciPy `RigidTransform` 值来放置网格。

```python
from scipy.spatial.transform import RigidTransform, Rotation

placed = fixture.transformed(
    RigidTransform.from_components(
        rotation=Rotation.identity(),
        translation=[0.5, 0.0, 0.0],
    )
)
```

For environment meshes in `KinematicsWithShape`, the mesh pose is global.

对于 `KinematicsWithShape` 中的环境网格，网格位姿是全局的。

## Pairwise Collision Checks

两两碰撞检查

```python
if fixture.collides(placed, safety_distance=0.01):
    print("collision or safety-distance violation")  # 碰撞或安全距离违规
```

With a positive `safety_distance`, `collides` is true if the meshes intersect or
are closer than that distance.

当 `safety_distance` 为正时，只要网格相交或间距小于该距离，`collides` 就为真。

## Shaped Robots

带形状的机器人

`KinematicsWithShape` needs exactly six joint meshes:

`KinematicsWithShape` 需要恰好六个关节网格：

```python
from spherical_wrist import KinematicsWithShape

robot = KinematicsWithShape(
    model,
    joint_meshes=[link_1, link_2, link_3, link_4, link_5, link_6],
    degrees=True,
    base=base_transform,
    tool=tool_transform,
    base_mesh=base_mesh,
    tool_mesh=tool_mesh,
    environment=[fixture, workpiece],
    safety=safety,
)
```

Joint and tool meshes are local to the robot frames. Environment meshes are
already in world coordinates.

关节网格与工具网格位于机器人坐标系下的局部坐标中。环境网格则已处于世界坐标中。

## Safety Distances

安全距离

```python
from spherical_wrist import J2, J3, J4, J_BASE, NEVER_COLLIDES, SafetyDistances

safety = SafetyDistances(
    to_environment=0.05,
    to_robot_default=0.05,
    special_distances=[
        (J2, J_BASE, NEVER_COLLIDES),
        (J3, J_BASE, NEVER_COLLIDES),
        (J2, J4, NEVER_COLLIDES),
    ],
)
```

Use `special_distances` for pairs that need a different rule than the default.

对于需要与默认规则不同的物体对，请使用 `special_distances`。

## Collision Results

碰撞结果

```python
if robot.collides(joints):
    print(robot.collision_details(joints))
```

Collision pair indices use constants such as `J1`, `J2`, `J_TOOL` and `J_BASE`.

碰撞对的索引使用诸如 `J1`、`J2`、`J_TOOL` 和 `J_BASE` 的常量。

The helper `collision_name` in [python/examples/_common.py](../python/examples/_common.py)
shows how to turn those indices into readable names.

[python/examples/_common.py](../python/examples/_common.py) 中的辅助函数
`collision_name` 演示了如何把这些索引转换为可读名称。
