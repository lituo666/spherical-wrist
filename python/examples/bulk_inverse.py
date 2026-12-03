"""Bulk RX160 IK with constraints and mesh collision filtering, without a GUI.

批量 RX160 逆运动学：带约束与网格碰撞过滤，且不打开图形界面。

Run from the package root:
    python python/examples/bulk_inverse.py --count 10000 --chunk-size 2000

从包根目录运行：
    python python/examples/bulk_inverse.py --count 10000 --chunk-size 2000

Uses the bundled RX160 link, base, tool, and environment meshes through
create_rx160_robot, as in the path planning and visualization examples.

通过 create_rx160_robot 使用随包附带的 RX160 连杆、底座、工具与环境网格，
与路径规划和可视化示例的做法一致。
"""

from __future__ import annotations

import argparse
from time import perf_counter

import numpy as np
from scipy.spatial.transform import RigidTransform

from spherical_wrist import Joints, KinematicsWithShape, Robot

from _common import create_rx160_robot, staubli_rx160, translation


def run_bulk(
    name: str,
    solver: Robot | KinematicsWithShape,
    targets: np.ndarray,
    count: int,
    chunk_size: int,
) -> list[list[Joints]]:
    """Process the workload in chunks and return solutions for each distinct target.

    分块处理工作负载，并针对每个不同的目标返回解。
    """
    total_solutions = 0
    empty_poses = 0
    elapsed = 0.0
    for start in range(0, count, chunk_size):
        stop = min(start + chunk_size, count)
        # Repeat the distinct targets to create a large, predictable workload.
        # Generate only this chunk; a real application can instead read
        # distinct pose matrices from a file or generate them with NumPy.
        # 重复这些不同的目标，以构造规模大且可预测的工作负载。
        # 这里只生成当前块；真实应用可以从文件读取不同的位姿矩阵，
        # 或用 NumPy 来生成它们。
        indices = np.arange(start, stop) % len(targets)

        # A single RigidTransform stack is the fast input form. The wrapper
        # transfers its numeric matrix buffer without a Python loop over
        # individual poses. The last chunk may be smaller than chunk-size.
        # 单个 RigidTransform 栈是较快的输入形式。封装层直接传递其数值矩阵
        # 缓冲区，无需在 Python 中逐个位姿循环。最后一块可能小于 chunk-size。
        poses = RigidTransform.from_matrix(targets[indices])

        # One call dispatches the chunk to Rayon in Rust. The GIL is released
        # during solving and collision filtering. Poses are independent:
        # this does not choose a continuous branch or check motion between
        # targets; use a path planner when those guarantees are needed.
        # Time the bulk call, including result conversion to Python, while
        # excluding mesh loading, target generation, and checks below.
        # 一次调用就把该块分派给 Rust 中的 Rayon。求解与碰撞过滤期间 GIL 被释放。
        # 各个位姿相互独立：这里不会选择连续分支，也不检查目标之间的运动；
        # 需要这些保证时请使用路径规划器。
        # 下面给批量调用计时，计入结果转换回 Python 的开销，
        # 但不包含网格加载、目标生成以及后续校验。
        began = perf_counter()
        results = solver.inverse_multiple(poses)
        elapsed += perf_counter() - began
        # results[i] is a list of J1-J6 tuples for poses[i], in degrees.
        # Solution counts vary: constraints, reachability, and collisions
        # can leave several solutions or none. Input order is preserved
        # even when Rayon workers finish poses in a different order.
        # results[i] 是 poses[i] 对应的 J1-J6 元组列表，单位为度。
        # 解的数量各不相同：约束、可达性与碰撞可能留下多个解，也可能一个都不留。
        # 即使 Rayon 工作线程完成位姿的顺序不同，输入顺序也会保留。
        assert len(results) == stop - start
        total_solutions += sum(len(solutions) for solutions in results)
        empty_poses += sum(not solutions for solutions in results)
        # Consume or save each chunk before proceeding. Accumulating every
        # result would defeat the memory benefit of chunking a huge input.
        # 继续之前先消费或保存当前块。若累积全部结果，
        # 就失去了对大输入分块的内存优势。
        del results

    # Validate just the distinct targets, outside the timed section.
    # The bulk method should match inverse(pose), including solution order;
    # checking every repeated target would only repeat the same work.
    # 只在计时区间之外校验那些不同的目标。
    # 批量方法应当与 inverse(pose) 一致，包括解的排序；
    # 校验每个重复目标只会重复同样的工作。
    samples = solver.inverse_multiple(RigidTransform.from_matrix(targets))
    for matrix, solutions in zip(targets, samples):
        expected = solver.inverse(RigidTransform.from_matrix(matrix))
        np.testing.assert_allclose(solutions, expected, atol=1e-8)
    assert samples[-1] == []  # Unreachable input keeps its position. / 不可达输入保持其位置。
    counts = [len(solutions) for solutions in samples]

    print(f"{name}: {count:,} poses in {elapsed:.3f} s across chunks")
    print(f"  {total_solutions:,} solutions; {empty_poses:,} poses have no valid solution")
    print(f"  Solution counts for the {len(targets)} distinct targets: {counts}")
    return samples


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    # --count controls the total workload; --chunk-size controls how many
    # poses and their solutions are held in memory for each bulk call.
    # --count 控制总工作负载；--chunk-size 控制每次批量调用在内存中
    # 保留多少个位姿及其解。
    parser.add_argument("--count", type=int, default=10_000)
    parser.add_argument("--chunk-size", type=int, default=2_000)
    args = parser.parse_args()
    if args.chunk_size < 1:
        parser.error("--chunk-size must be positive")

    # The shared factory loads all six links, the base, the flag-shaped tool,
    # and four environment objects. It also configures joint limits and safety
    # distances, so collision filtering uses the same setup as other examples.
    # Stop each collision check at the first offending pair, while still
    # returning every collision-free IK solution for each target pose.
    # 共享工厂加载全部六个连杆、底座、旗形工具以及四个环境物体。
    # 它还配置关节限制与安全距离，因此碰撞过滤与其它示例使用相同的设置。
    # 每次碰撞检查在遇到第一对违规物体时停止，
    # 同时仍为每个目标位姿返回所有无碰撞的逆运动学解。
    shaped = create_rx160_robot(first_collision_only=True)

    # Match the factory's model, constraints, and base/tool transforms to
    # compare kinematics alone with the same poses filtered by the configured
    # mesh collision rules, including the factory's exemptions for some pairs.
    # The RX160 model uses metres: the base is translated in the world frame,
    # and the TCP is 0.5 m along the flange's local Z axis. Both robots use
    # degrees for joint angles, as configured by create_rx160_robot.
    # 沿用工厂的模型、约束以及底座/工具变换，以便把纯运动学结果与同一批位姿
    # 按配置的网格碰撞规则过滤后的结果进行对比，其中也包括工厂对某些物体对的豁免。
    # RX160 模型使用米：底座在世界坐标系中平移，
    # TCP 沿法兰局部 Z 轴 0.5 m。按 create_rx160_robot 的配置，
    # 两台机器人的关节角都使用度。
    robot = Robot(
        staubli_rx160(),
        degrees=shaped.degrees,
        constraints=shaped.constraints,
        base=translation(0.4, 0.7, 0.0),
        tool=translation(0.0, 0.0, 0.5),
    )
    # These joint configurations generate reproducible, reachable TCP poses.
    # Forward kinematics itself does not check joint limits or collisions.
    # They are only used to create input data; inverse_multiple receives poses
    # and independently finds their solutions without a joint-position seed.
    # 这些关节构型能生成可复现且可达的 TCP 位姿。
    # 正运动学本身不检查关节限制或碰撞。
    # 它们只用于生成输入数据；inverse_multiple 接收位姿，
    # 并在没有关节位置种子的情况下独立求解。
    configurations = [
        (10.0, 20.0, -70.0, 30.0, 20.0, 10.0),
        (50.0, 25.0, -65.0, 30.0, 25.0, 10.0),
        (-40.0, 15.0, -75.0, 30.0, 15.0, 10.0),
    ]
    # Each forward result is a SciPy RigidTransform. Stacking its homogeneous
    # 4x4 matrix gives the (number_of_poses, 4, 4) layout used for bulk input.
    # Translation is in the last column; the upper-left 3x3 block is rotation.
    # 每个正解结果都是 SciPy RigidTransform。把它的齐次 4x4 矩阵堆叠起来，
    # 就得到批量输入使用的 (number_of_poses, 4, 4) 布局。
    # 平移在最后一列；左上角 3x3 块是旋转。
    matrices = np.stack([shaped.forward(joints).as_matrix() for joints in configurations])

    # Check that both robot setups describe the same TCP before comparing IK.
    # 在比较逆运动学之前，确认两套机器人配置描述的是同一个 TCP。
    for joints, matrix in zip(configurations, matrices):
        np.testing.assert_allclose(robot.forward(joints).as_matrix(), matrix, atol=1e-8)

    # Add a valid transform far outside the workspace. An unreachable pose
    # produces an empty solution list at its input index, not an exception.
    # 添加一个远在工作空间之外的合法变换。不可达位姿会在其输入索引处
    # 得到空解列表，而不是抛出异常。
    unreachable = np.eye(4)
    unreachable[:3, 3] = (100.0, 100.0, 100.0)
    targets = np.concatenate([matrices, unreachable[None, :, :]])
    # Include every distinct target at least once in the timed workload.
    # 让每个不同的目标在计时工作负载中至少出现一次。
    if args.count < len(targets):
        parser.error(f"--count must be at least {len(targets)} to include every distinct target")

    # Run each solver explicitly, then compare their results for the same
    # distinct targets to see which IK branches collision filtering rejects.
    # 分别显式运行两个求解器，然后针对相同的不同目标比较结果，
    # 以观察碰撞过滤拒绝了哪些逆解分支。
    plain_samples = run_bulk("Robot", robot, targets, args.count, args.chunk_size)
    shaped_samples = run_bulk("KinematicsWithShape", shaped, targets, args.count, args.chunk_size)
    plain_counts = [len(solutions) for solutions in plain_samples]
    shaped_counts = [len(solutions) for solutions in shaped_samples]

    # Collision filtering can only remove solutions from the matching plain
    # solver. These targets exercise rejection of some branches while retaining
    # others. Also check every retained sample directly against the meshes.
    # 碰撞过滤只可能从与之对应的纯求解器结果中移除解。这些目标会触发
    # “拒绝部分分支、保留其它分支”的情形。还要直接针对网格检查每个保留的样本。
    assert all(count <= plain for count, plain in zip(shaped_counts, plain_counts))
    assert any(count < plain for count, plain in zip(shaped_counts, plain_counts))
    assert all(not shaped.collides(joints) for solutions in shaped_samples for joints in solutions)


if __name__ == "__main__":
    main()
