# Visualization

可视化

Visualization opens a Bevy window in a background thread and returns a
`VisualizationHandle`.

可视化会在后台线程中打开一个 Bevy 窗口，并返回一个 `VisualizationHandle`。

Visualization requires a shaped robot, so use `KinematicsWithShape`.

可视化需要带形状的机器人，因此请使用 `KinematicsWithShape`。

```python
from spherical_wrist import visualize_robot

handle = visualize_robot(
    robot,
    initial_joints=(0, 0, 0, 0, 0, 0),
    tcp_box=((-2.0, 2.0), (-2.0, 2.0), (1.0, 2.0)),
)
```

## Controlling The Window

控制窗口

```python
handle.set_joints((10, 0, -90, 0, 0, 0))
selected = handle.set_pose(target_pose, previous_position=(10, 0, -90, 0, 0, 0))
handle.close()
```

`set_pose` solves IK, selects a collision-free solution, updates the display,
and returns the selected joints.

`set_pose` 求解逆运动学、选择一个无碰撞的解、更新显示，并返回所选中的关节。

## Playing A Path

播放路径

```python
handle.play_path(path, interval=0.05)
```

The path may contain raw joint tuples or `AnnotatedJoints` from
`CartesianPlanner.plan`.

路径可以包含原始的关节元组，也可以包含来自 `CartesianPlanner.plan` 的
`AnnotatedJoints`。

## Keeping Examples Open

让示例窗口保持打开

Examples use `wait_for_visualization` from
[python/examples/_common.py](../python/examples/_common.py). In an interactive
terminal it waits for Enter. In non-interactive runs it waits until the window
is closed.

示例使用 [python/examples/_common.py](../python/examples/_common.py) 中的
`wait_for_visualization`。在交互式终端中它等待回车；在非交互式运行中它等待窗口被关闭。

## Display Requirements

显示要求

The visualization window needs a graphical desktop session. On Linux, make sure
`DISPLAY` or the appropriate Wayland environment is available.

可视化窗口需要图形桌面会话。在 Linux 上，请确保 `DISPLAY` 或相应的 Wayland 环境可用。

If visualization fails but non-visual examples work, see
[Troubleshooting](troubleshooting.md).

如果可视化失败但非可视化示例可以正常运行，请参见[故障排查](troubleshooting.md)。
