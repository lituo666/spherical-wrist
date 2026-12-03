from __future__ import annotations

import sys
import time
from pathlib import Path
from typing import Iterable

import numpy as np
from scipy.spatial.transform import RigidTransform, Rotation

from spherical_wrist import (
    BY_PREV,
    CHECK_MODE_ALL,
    CHECK_MODE_FIRST_COLLISION_ONLY,
    Constraints,
    ENV_START_IDX,
    J2,
    J3,
    J4,
    J6,
    J_BASE,
    J_TOOL,
    KinematicModel,
    KinematicsWithShape,
    Mesh,
    NEVER_COLLIDES,
    SafetyDistances,
    TcpBox,
)
from spherical_wrist import Joints


DEFAULT_TCP_BOX: TcpBox = ((-2.0, 2.0), (-2.0, 2.0), (1.0, 2.0))
EXAMPLES = Path(__file__).resolve().parent
ASSETS = EXAMPLES / "assets"
RX160_MESHES = ASSETS / "staubli" / "rx160"


def irb2400_10() -> KinematicModel:
    """ABB IRB 2400/10 parameters matching Parameters::irb2400_10().

    ABB IRB 2400/10 参数，与 Parameters::irb2400_10() 对应。
    """
    return KinematicModel(
        a1=0.100,
        a2=-0.135,
        b=0.000,
        c1=0.615,
        c2=0.705,
        c3=0.755,
        c4=0.085,
        offsets=(0.0, 0.0, -90.0, 0.0, 0.0, 0.0),
    )


def staubli_tx2_160l() -> KinematicModel:
    """Staubli TX2-160L parameters matching Parameters::staubli_tx2_160l().

    Staubli TX2-160L 参数，与 Parameters::staubli_tx2_160l() 对应。
    """
    return KinematicModel(
        a1=0.150,
        a2=0.000,
        b=0.000,
        c1=0.550,
        c2=0.825,
        c3=0.925,
        c4=0.110,
    )


def staubli_rx160() -> KinematicModel:
    """Staubli RX160 parameters used by the collision/visualization examples.

    碰撞与可视化示例所使用的 Staubli RX160 参数。
    """
    return KinematicModel(
        a1=0.150,
        a2=0.000,
        b=0.000,
        c1=0.550,
        c2=0.825,
        c3=0.625,
        c4=0.110,
    )


def translation(x: float, y: float, z: float) -> RigidTransform:
    """Create a translation-only SciPy RigidTransform.

    创建一个仅含平移的 SciPy RigidTransform。
    """
    return RigidTransform.from_components(
        rotation=Rotation.identity(),
        translation=[x, y, z],
    )


def compose(left: RigidTransform, right: RigidTransform) -> RigidTransform:
    """Compose transforms in matrix order, left * right.

    按矩阵顺序合成变换，即 left * right。
    """
    return RigidTransform.from_matrix(left.as_matrix() @ right.as_matrix())


def dump_joints(joints: Joints, *, label: str | None = None) -> None:
    """Print joints in degrees, similar to rs-opw-kinematics dump_joints.

    以度为单位打印关节，类似 rs-opw-kinematics 的 dump_joints。
    """
    prefix = "" if label is None else f"{label}: "
    print(f"{prefix}{np.round(np.asarray(joints), 4).tolist()}")


def dump_solutions(solutions: Iterable[Joints], *, limit: int | None = None) -> None:
    """Print IK/path solutions compactly.

    紧凑地打印逆运动学/路径解。
    """
    solutions = list(solutions)
    print(f"{len(solutions)} solution step(s)")
    for index, joints in enumerate(solutions):
        if limit is not None and index >= limit:
            print(f"  ... {len(solutions) - limit} more")
            break
        print(f"  {index:02d}: {np.round(np.asarray(joints), 4).tolist()}")


def wait_for_visualization(handle) -> None:
    """Keep an example alive while the visualization window is open.

    在可视化窗口打开期间保持示例进程存活。
    """
    if sys.stdin.isatty():
        input("Window is running. Press Enter here to close it... ")
        return

    print("Window is running. Close the window to exit.")
    while handle.is_running:
        time.sleep(0.1)


def create_rx160_robot(
    *,
    first_collision_only: bool = False,
    flag_mesh: str = "flag.ply",
) -> KinematicsWithShape:
    """
    Build the shaped RX160 robot used by visualization and path planning examples.

    This mirrors the Rust examples: six link meshes, base mesh, tool mesh, and
    four static environment objects are all loaded from the assets directory
    next to these examples. The meshes are Apache/BSD-compatible test assets
    from the upstream repository.

    构建可视化与路径规划示例所使用的带形状 RX160 机器人。

    这与 Rust 示例保持一致：六个连杆网格、底座网格、工具网格以及四个静态环境物体，都从
    示例旁边的 assets 目录加载。这些网格是来自上游仓库、与 Apache/BSD 兼容的测试资源。
    """
    monolith = Mesh.from_path(ASSETS / "object.stl")

    # Static environment meshes use their Mesh pose as a global transform.
    # 静态环境网格把自身的 Mesh 位姿当作全局变换使用。
    environment = [
        monolith.transformed(translation(1.0, 0.0, 0.0)),
        monolith.transformed(translation(-1.0, 0.0, 0.0)),
        monolith.transformed(translation(0.0, 1.0, 0.0)),
        monolith.transformed(translation(0.0, -1.0, 0.0)),
    ]

    mode = CHECK_MODE_FIRST_COLLISION_ONLY if first_collision_only else CHECK_MODE_ALL
    # Exactly 360 degrees of range makes all joints unrestricted.
    # Narrower range sets the validity range that repeats at full turn around.
    # Wider range sets the validity range that does not repeat.
    # 范围恰好为 360 度时，所有关节都不受限制。
    # 更窄的范围设定的是每整圈重复一次的有效范围。
    # 更宽的范围设定的是不会重复的有效范围。
    constraints = Constraints(
        (-180.0, -180.0, -180.0, -180.0, -180.0, -180.0),
        (180.0, 180.0, 180.0, 180.0, 180.0, 180.0),
        sorting_weight=BY_PREV,
    )
    safety = SafetyDistances(
        to_environment=0.05,
        to_robot_default=0.05,
        special_distances=[
            # These pairs are close by construction and are allowed to touch
            # less, or ignored entirely, matching the Rust examples.
            # 这些物体对按结构本来就靠得很近，因此允许更小的接触距离，
            # 或完全忽略，与 Rust 示例一致。
            (J2, J_BASE, NEVER_COLLIDES),
            (J3, J_BASE, NEVER_COLLIDES),
            (J2, J4, NEVER_COLLIDES),
            (J3, J4, NEVER_COLLIDES),
            (J4, J_TOOL, 0.02),
            (J4, J6, 0.02),
        ],
        mode=mode,
    )

    return KinematicsWithShape(
        staubli_rx160(),
        joint_meshes=[
            Mesh.from_path(RX160_MESHES / "link_1.stl"),
            Mesh.from_path(RX160_MESHES / "link_2.stl"),
            Mesh.from_path(RX160_MESHES / "link_3.stl"),
            Mesh.from_path(RX160_MESHES / "link_4.stl"),
            Mesh.from_path(RX160_MESHES / "link_5.stl"),
            Mesh.from_path(RX160_MESHES / "link_6.stl"),
        ],
        degrees=True,
        constraints=constraints,
        base=translation(0.4, 0.7, 0.0),
        base_mesh=Mesh.from_path(RX160_MESHES / "base_link.stl"),
        tool=translation(0.0, 0.0, 0.5),
        tool_mesh=Mesh.from_path(ASSETS / flag_mesh),
        environment=environment,
        safety=safety,
    )


def collision_name(index: int) -> str:
    """Human-readable collision object name for example output.

    用于示例输出的、便于人阅读的碰撞物体名称。
    """
    if 0 <= index <= 5:
        return f"J{index + 1}"
    if index == J_TOOL:
        return "tool"
    if index == J_BASE:
        return "base"
    if index >= ENV_START_IDX:
        return f"environment[{index - ENV_START_IDX}]"
    return str(index)
