# Importing URDF

导入 URDF

Load a six-axis OPW arm from an expanded URDF 1.0 document. Choose the base
and tip by their exact link names; the base must be an ancestor of the tip.
The importer follows that path and derives the geometry, axis directions,
joint zero offsets, limits, and base/tool transforms.

从展开后的 URDF 1.0 文档加载六轴 OPW 机械臂。请用精确的连杆名称指定底座和末端；底座
必须是末端的上游祖先。导入器沿该路径推导几何、轴方向、关节零偏移、限制以及底座/工具
变换。

```python
from spherical_wrist import Robot

robot = Robot.from_urdf_file(
    "robot.urdf", "base_link", "tool0", degrees=True,
)
pose = robot.forward((0, 0, 0, 0, 0, 0))
solutions = robot.inverse(pose)
```

Use `Robot.from_urdf(xml, base_link, tip_link, *, degrees=True,
sorting_weight=BY_PREV)` when the XML is already a string. Both constructors
use the chain importer introduced in `rs-opw-kinematics` 3.1.0.
Expand Xacro before calling them; they do not evaluate macros or expressions.

当 XML 已是字符串时，使用 `Robot.from_urdf(xml, base_link, tip_link, *,
degrees=True, sorting_weight=BY_PREV)`。两个构造函数都使用 `rs-opw-kinematics` 3.1.0
引入的链式导入器。调用之前请先展开 Xacro；它们不会求值宏或表达式。

## Inspect The Imported Chain

检查导入的链

`from_urdf_chain` returns an inspectable `UrdfChain` before creating a robot:

`from_urdf_chain` 在创建机器人之前返回一个可检查的 `UrdfChain`：

```python
from pathlib import Path
from spherical_wrist import from_urdf_chain

xml = Path("robot.urdf").read_text(encoding="utf-8")
chain = from_urdf_chain(xml, "base_link", "tool0", degrees=True)

print(chain.kinematic_model)
for joint, limit in enumerate(chain.limits, start=1):
    print(joint, limit.kind, limit.lower, limit.upper)

robot = chain.to_robot()
constraints = chain.constraints()
```

The chain has read-only properties `degrees`, `kinematic_model`, `base`,
`tool`, and `limits`. `base` and `tool` are SciPy `RigidTransform` values.
`limits` is a tuple of six `UrdfJointLimit` values in base-to-tip rotary joint
order. Each limit has read-only `kind`, `lower`, and `upper` properties.
`chain.constraints(sorting_weight=BY_PREV)` builds solver constraints;
`chain.to_robot(sorting_weight=BY_PREV)` builds the configured `Robot`.

该链具有只读属性 `degrees`、`kinematic_model`、`base`、`tool` 和 `limits`。`base` 和
`tool` 是 SciPy 的 `RigidTransform` 值。`limits` 是按从底座到末端旋转关节顺序排列的
六个 `UrdfJointLimit` 值的元组。每个限制都有只读属性 `kind`、`lower` 和 `upper`。
`chain.constraints(sorting_weight=BY_PREV)` 构建求解器约束；
`chain.to_robot(sorting_weight=BY_PREV)` 构建配置好的 `Robot`。

URDF distances are meters, so imported model dimensions and pose translations
are meters. URDF angles are read as radians. With the default `degrees=True`,
the exposed model offsets, limit endpoints, and robot joint inputs and outputs
are degrees. Use `degrees=False` for radians in those values. The returned
`Constraints` keeps its usual per-method `radians` argument, independent of
the chain's angle setting.

URDF 的距离单位是米，因此导入的模型尺寸与位姿平移都以米为单位。URDF 的角度按弧度读取。
在默认的 `degrees=True` 下，对外暴露的模型偏移、限制端点以及机器人关节输入输出都以度为
单位。若希望这些值是弧度，请使用 `degrees=False`。返回的 `Constraints` 仍保留其惯常
的按方法传入的 `radians` 参数，与链的角度设置无关。

## Base And Tip Frames

底座与末端坐标系

Fixed joints can appear before J1, between moving joints, and after J6.
Their translations and rotations are composed into the imported chain,
including mounting transforms, adapters, and the chosen tool tip.

固定关节可以出现在 J1 之前、运动关节之间以及 J6 之后。它们的平移与旋转变换会合成到导入
的链中，包括安装变换、转接件以及所选的工具末端。

`chain.base` is the OPW base pose in the requested base link, and `chain.tool`
is the requested tip pose in the OPW flange frame. The resulting forward pose
is the requested tip in the requested base:

`chain.base` 是 OPW 底座在所请求底座连杆坐标系中的位姿，`chain.tool` 是所请求末端在 OPW
法兰坐标系中的位姿。最终的正解位姿是所请求末端在所请求底座坐标系中的位姿：

```text
chain.base * OPW.forward(joints) * chain.tool
```

The same transforms are used for inverse kinematics. `to_robot()` stores the
imported tip as the constructor tool, so the existing restriction against
combining a constructor tool with a per-call `tool` or `ee_transform` applies.
To configure a different tip or world placement, construct a `Robot` from
`chain.kinematic_model`, `chain.constraints()`, and explicitly composed
base/tool transforms; keep `degrees=chain.degrees`.

逆运动学也使用同样的变换。`to_robot()` 会把导入的末端作为构造函数的工具变换保存，因此
原先“构造函数工具变换不能与每次调用时的 `tool` 或 `ee_transform` 同时使用”的限制依然
适用。若要配置不同的末端或世界位置，请用 `chain.kinematic_model`、
`chain.constraints()` 以及显式合成的底座/工具变换来构造 `Robot`，并保持
`degrees=chain.degrees`。

## Joint Limits

关节限制

`chain.limits` exposes the imported limit classification before conversion
to the solver's constraint representation:

`chain.limits` 在转换为求解器约束表示之前，暴露导入的限制分类：

| `kind` | Meaning 含义 | `lower`, `upper` |
| --- | --- | --- |
| `"bounded"` | Explicit position bounds / 显式位置边界 | Floats in the selected angle unit / 以所选角度单位表示的浮点数 |
| `"continuous"` | Continuous joint with unrestricted rotation / 可无限旋转的连续关节 | `None`, `None` |
| `"unspecified"` | Revolute joint with no position bounds / 没有位置边界的转动关节 | `None`, `None` |

A revolute joint with neither bound is unspecified, including one with only
effort/velocity limits. If it supplies just one position bound, the other
defaults to zero. A continuous joint is unrestricted when a bound is missing,
the endpoints are equal, or the span is exactly one turn. Other explicit
continuous ranges are classified as bounded.

两端都没有边界的转动关节属于 unspecified（未指定），包括只有力矩/速度限制的关节。如果只
给出一个位置边界，另一个默认取零。当缺少某一边界、两端点相等或跨度恰好为一圈时，连续
关节被视为不受限。其他显式的连续范围会被归类为 bounded（有界）。

When building constraints or a robot, continuous and unspecified limits allow
any turn. Positive bounded spans below 360° repeat each turn: for example,
360° to 370° admits both 5° and 365°. Spans above 360° impose absolute travel
limits.

在构建约束或机器人时，连续与未指定的限制允许任意圈数。小于 360° 的正有界跨度会逐圈重复：
例如 360° 到 370° 既接受 5° 也接受 365°。大于 360° 的跨度则施加绝对行程限制。

An explicit revolute span of exactly 360° also imposes absolute stops. The
importer moves one solver endpoint outward by a minimal floating-point amount
to preserve this behavior: ordinary `Constraints` treats exactly 360° as
unrestricted. `chain.limits` retains the declared endpoints, so it is the
appropriate source for displaying imported bounds.

显式的转动关节跨度恰好为 360° 时同样施加绝对限位。为了保留这一行为，导入器会把求解器的
一个端点向外移动一个最小的浮点量：普通 `Constraints` 会把恰好 360° 视为不受限。
`chain.limits` 保留声明的端点，因此它是展示导入边界的合适来源。

A revolute joint with equal lower and upper bounds remains inspectable in
`chain.limits`, but `constraints()`, `to_robot()`, and the `Robot` import
constructors reject it. The solver cannot represent a locked joint with those
endpoints because it interprets them as unrestricted rotation.

上下界相等的转动关节在 `chain.limits` 中仍可检查，但 `constraints()`、`to_robot()` 以及
`Robot` 的导入构造函数会拒绝它。求解器无法用这些端点表示被锁定的关节，因为它会把它们
解释为不受限的旋转。

## Supported Geometry And Scope

受支持的几何与范围

The selected path must contain exactly six independent `revolute` or
`continuous` joints with OPW geometry:

所选路径必须恰好包含六个相互独立的 `revolute` 或 `continuous` 关节，且符合 OPW 几何：

- J2 and J3 are parallel; J1 is perpendicular to J2, and J4 to J3.
  J2 与 J3 平行；J1 垂直于 J2，J4 垂直于 J3。
- The three wrist axes meet at one point; J5 is perpendicular to J4 and J6.
  三个腕轴交于一点；J5 垂直于 J4 和 J6。
- The arm and wrist can be bent at joint zero. Mount and tool orientations
  can be arbitrary.
  机械臂和腕部在关节零位时可以处于弯曲状态。安装与工具的姿态可以是任意的。

Joint names and XML declaration order do not determine axis order; the link
path does. Side branches, such as gripper fingers, are ignored. A rotary
mimic joint on the selected path is rejected, as are prismatic joints,
unsupported geometry, and ambiguous or incomplete paths. Inputs must contain
finite numeric values; joint axes must be unit vectors.
Invalid URDF raises `ValueError`; file access failures from
`Robot.from_urdf_file` propagate as `OSError` subclasses.

关节名称与 XML 声明顺序不决定轴顺序，决定轴顺序的是连杆路径。侧分支（例如夹爪手指）会被
忽略。所选路径上的旋转 mimic 关节会被拒绝，移动关节、不受支持的几何以及有歧义或不完整
的路径同样会被拒绝。输入必须包含有限数值；关节轴必须是单位向量。无效的 URDF 会抛出
`ValueError`；`Robot.from_urdf_file` 的文件访问失败会以 `OSError` 子类向外传播。

This imports kinematics and position limits. It does not import visual or
collision meshes, resolve mesh package paths, or construct a
`KinematicsWithShape`. Intermediate poses from `forward_with_joint_poses`
use OPW joint frames, which may differ from URDF link and mesh frames.
Transform meshes into the expected local frames before using the
[mesh and collision API](meshes-and-collisions.md).

这里只导入运动学与位置限制。它不会导入可视或碰撞网格，不解析网格包路径，也不会构造
`KinematicsWithShape`。`forward_with_joint_poses` 返回的中间位姿使用 OPW 关节坐标系，
可能与 URDF 的连杆坐标系和网格坐标系不一致。在使用[网格与碰撞 API](meshes-and-collisions.md)
之前，请先把网格变换到预期的局部坐标系。
