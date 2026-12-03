from __future__ import annotations

from spherical_wrist import Robot

from _common import dump_joints, dump_solutions, staubli_tx2_160l, translation


def main() -> None:
    # Degree equivalent of the Rust joint set [0.0, 0.1, ..., 0.5] radians.
    # Rust 关节集 [0.0, 0.1, ..., 0.5] 弧度的等值度数。
    joints = (0.0, 5.7296, 11.4592, 17.1887, 22.9183, 28.6479)
    dump_joints(joints)

    # Put the robot on a 0.5 m pedestal and attach a 1 m tool in the local
    # Z direction, similar to a long pointer or welding torch.
    # 把机器人放在 0.5 m 的基座上，并在局部 Z 方向装一个 1 m 长的工具，
    # 类似长指针或焊枪。
    robot = Robot(
        staubli_tx2_160l(),
        degrees=True,
        base=translation(0.0, 0.0, 0.5),
        tool=translation(0.0, 0.0, 1.0),
    )

    tcp_pose = robot.forward(joints)
    print("The tool tip translation is:", tcp_pose.translation.round(4).tolist())

    # The configured base and tool are part of the robot, so the usual inverse
    # methods operate on the transformed TCP pose directly.
    # 配置的底座与工具是机器人的一部分，因此常用的逆解方法
    # 直接作用于变换后的 TCP 位姿。
    dump_solutions(robot.inverse_continuing(tcp_pose, joints))


if __name__ == "__main__":
    main()
