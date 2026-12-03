from __future__ import annotations

from time import perf_counter

import numpy as np
from scipy.spatial.transform import RigidTransform, Rotation

from spherical_wrist import (
    CartesianPlanner,
    PATH_FLAG_BACKWARDS,
    PATH_FLAG_DEBUG,
    PATH_FLAG_FORWARDS,
    PATH_FLAG_LAND,
    PATH_FLAG_LANDING,
    PATH_FLAG_LIN_INTERP,
    PATH_FLAG_ONBOARDING,
    PATH_FLAG_ORIGINAL,
    PATH_FLAG_PARK,
    PATH_FLAG_PARKING,
    PATH_FLAG_RECONFIGURING,
    PATH_FLAG_TRACE,
    RRTPlanner,
    visualize_robot,
)

from _common import DEFAULT_TCP_BOX, create_rx160_robot, wait_for_visualization


FLAG_NAMES = [
    (PATH_FLAG_ONBOARDING, "ONBOARDING"),
    (PATH_FLAG_TRACE, "TRACE"),
    (PATH_FLAG_LIN_INTERP, "LIN_INTERP"),
    (PATH_FLAG_LAND, "LAND"),
    (PATH_FLAG_LANDING, "LANDING"),
    (PATH_FLAG_PARK, "PARK"),
    (PATH_FLAG_PARKING, "PARKING"),
    (PATH_FLAG_FORWARDS, "FORWARDS"),
    (PATH_FLAG_BACKWARDS, "BACKWARDS"),
    (PATH_FLAG_RECONFIGURING, "RECONFIGURING"),
    (PATH_FLAG_ORIGINAL, "ORIGINAL"),
    (PATH_FLAG_DEBUG, "DEBUG"),
]


def describe_flags(flags: int) -> str:
    names = [name for value, name in FLAG_NAMES if flags & value == value]
    return "|".join(names) if names else "NONE"


def main() -> None:
    # FirstCollisionOnly is enough for path planning and saves work while the
    # planner samples and validates many intermediate states.
    # 对路径规划而言 FirstCollisionOnly 就足够了，还能在规划器采样并校验
    # 大量中间状态时节省计算。
    robot = create_rx160_robot(
        first_collision_only=True,
        flag_mesh="flag.stl",
    )

    def pose(joints):
        # The Rust example defines land/step/park poses through known joint
        # configurations to keep the example reproducible.
        # Rust 示例通过已知的关节构型来定义 land/step/park 位姿，
        # 以保证示例可复现。
        return robot.forward(joints)

    def tcp_pose(
        x: float,
        y: float,
        z: float,
        zz: float,
        yy: float = 0.0,
        xx: float = 0.0,
    ) -> RigidTransform:
        return RigidTransform.from_components(
            rotation=Rotation.from_euler("zyx", [zz, yy, xx], degrees=True),
            translation=[x, y, z],
        )

    # Initial position of the robot
    # 机器人的初始位置
    start = (20, 50.0, 90, 180, -40, 122)
    # The planner will safely move from "start" to "land"
    # "land" is normally where the tool is activated, so there is a special flag
    # "landing" is present in movement between landing pose and stroke (tool warming up)
    # 规划器会从 "start" 安全地移动到 "land"
    # "land" 通常就是工具被激活的位置，因此有专门的标志
    # 降落位姿与描绘段之间的运动带有 "landing" 标志（工具预热）
    land = tcp_pose(1.50, 0.0, 1.6, 0)
    yy = 0.0
    xx = 0.0
    zz = 90
    steps = [
        # The actual stroke. This path is rectangle box.
        # 实际的描绘段。该路径是一个矩形框。
        tcp_pose(1.50, 0.0, 1.7, -zz, yy, xx),
        tcp_pose(1.00, 0.0, 1.7, -zz, yy, xx),
        tcp_pose(1.00, 1.15, 1.7, -zz, yy, xx),
        tcp_pose(1.50, 1.15, 1.7, -zz, yy, xx),
        tcp_pose(1.50, 0.0, 1.7, -zz, yy, xx),

        tcp_pose(1.50, 0.0, 2.0, zz, -yy, -xx),
        tcp_pose(1.00, 0.0, 2.0, zz, -yy, -xx),
        tcp_pose(1.00, 1.15, 2.0, zz, -yy, -xx),
        tcp_pose(1.50, 1.15, 2.0, zz, -yy, -xx),
        tcp_pose(1.50, 0.0, 2.0, zz, -yy, -xx),

        # Top rectangle: 0.05 m inset on each side, 0.10 m above the middle one.
        # 最上方的矩形：每边内缩 0.05 m，比中间那个高 0.10 m。
        tcp_pose(1.45, 0.05, 2.1, -zz, yy, xx),
        tcp_pose(1.05, 0.05, 2.1, -zz, yy, xx),
        tcp_pose(1.05, 1.10, 2.1, -zz, yy, xx),
        tcp_pose(1.45, 1.10, 2.1, -zz, yy, xx),
        tcp_pose(1.45, 0.05, 2.1, -zz, yy, xx),
    ]
    # "Post last" position with special flag to deactivate the tool
    # 带有专用标志的 "Post last" 位置，用于停用工具
    park = land

    planner = CartesianPlanner(
        check_step_m=0.05,
        check_step_rad=3.0,
        max_transition_cost=15,
        linear_recursion_depth=8,
        rrt=RRTPlanner(
            step_size_joint_space=2.0,
            max_try=100,
            debug=False,
        ),
        allow_reconfigure=False,
        include_linear_interpolation=True,
        debug=False,
    )

    started = perf_counter()
    try:
        path = planner.plan(robot, start, land, steps, park)
    except ValueError as exc:
        print("Failed:", exc)
        return

    for index, step in enumerate(path):
        joints = np.round(np.asarray(step.joints), 4).tolist()
        print(f"{index:03d}: {joints}  {step.move_into}  {describe_flags(step.flags)}")

    print(f"Took {perf_counter() - started:.3f} s")

    handle = visualize_robot(robot, path[0].joints, DEFAULT_TCP_BOX)
    try:
        print("Playing planned path...")
        handle.play_path(path)
        wait_for_visualization(handle)
    finally:
        handle.close()


if __name__ == "__main__":
    main()
