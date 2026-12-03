# Troubleshooting

故障排查

## Import Works In One Shell But Not Another

在一个终端里可以导入，在另一个终端里却不行

Check that the shell uses the same Python where the package was installed:

检查该终端使用的 Python 是否与安装该软件包的解释器相同：

```bash
python -m pip show spherical-wrist
python - <<'PY'
import sys
import spherical_wrist
print(sys.executable)
print(spherical_wrist.__file__)
PY
```

## ROS Or Global Python Packages Interfere

ROS 或全局 Python 包产生干扰

ROS often sets `PYTHONPATH` to a different Python version. If tests or examples
load unrelated packages, unset it:

ROS 经常把 `PYTHONPATH` 设置为指向另一个 Python 版本。如果测试或示例加载了无关的软件包，
请取消该变量：

```bash
env -u PYTHONPATH python python/examples/readme_intro.py
```

For pytest:

对于 pytest：

```bash
env -u PYTHONPATH PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q
```

## Visualization Window Does Not Open

可视化窗口无法打开

Check that a desktop display is available:

检查桌面显示环境是否可用：

```bash
echo "$DISPLAY"
echo "$WAYLAND_DISPLAY"
```

If you are on a remote server, run non-visual examples first. Visualization
requires a graphical session.

如果你在远程服务器上，请先运行非可视化示例。可视化需要图形会话。

## No IK Solutions

没有逆运动学解

Common causes:

常见原因：

- target pose is outside the robot workspace
  目标位姿超出机器人工作空间
- constraints filter all solutions
  约束把所有解都过滤掉了
- the tool or base transform is not what you expect
  工具或底座变换与预期不符
- units are mixed, for example meters in the model but millimeters in the pose
  单位混用，例如模型用米而位姿用毫米
- shaped robot IK filters all solutions because they collide
  带形状机器人的逆运动学因为解发生碰撞而把它们全部过滤掉

Try plain `Robot` first. Then add constraints. Then add shape and collision
checks.

请先试用纯 `Robot`，然后加入约束，最后再叠加形状与碰撞检查。

Starting with version 0.0.4, constraint ranges larger than 360° impose absolute
limits. If a joint should be unrestricted, set its range to exactly 360°
(for example, `-180°` to `180°`). See
[Joint Constraints](quickstart.md#joint-constraints).

从 0.0.4 版开始，大于 360° 的约束范围表示绝对限制。如果某个关节应当不受限，请把其范围
设为恰好 360°（例如 `-180°` 到 `180°`）。参见[关节约束](quickstart.md#joint-constraints)。

## Planner Fails

规划器失败

- Use the visualization tool first to check if the robot shape is properly interpreted.
  先使用可视化工具检查机器人形状是否被正确解释。
- Use robot joint control sliders to see if all robot joints are moving in the expected way.
  使用机器人的关节控制滑块，检查所有关节是否按预期方式运动。
- Collision detector is built-in into visualizer and highlights colliding joints in red.
  Check if there are no permanent collisions (joints touching one another by mechanical design
  must be excluded from collision checks)
  可视化工具内置碰撞检测器，并以红色高亮碰撞的关节。检查是否存在永久性碰撞（机械设计上
  相邻接触的关节必须被排除在碰撞检查之外）。
- If this does not help, try moving robot slowly by hand with sliders and check if
  all poses of the planned path are physically possible within defined constraints.
  如果上述方法无效，请用滑块手动缓慢移动机器人，检查规划路径上的所有位姿在既定约束下是否
  物理可行。

You can also check critical poses from Python:

你也可以在 Python 中检查关键位姿：

```python
print(robot.collides(start))
print(robot.collides(goal))
```

For Cartesian planning, also check the landing, stroke, and parking poses by
calling `robot.inverse(...)`.

对于笛卡尔规划，还请调用 `robot.inverse(...)` 检查降落、描绘与停放位姿。

If the pose looks possible but the planner does not find it, tune planner settings:

如果位姿看起来可行但规划器找不到路径，请调整规划器设置：

- increase `max_try` — 增大 `max_try`
- reduce joint step size — 减小关节步长
- relax `max_transition_cost` — 放宽 `max_transition_cost`
- allow reconfiguration — 允许重构
- review safety distances — 复查安全距离

## Meshes Are In The Wrong Place

网格位置不对

Confirm which frame a mesh pose uses:

确认网格位姿使用的是哪个坐标系：

- joint meshes are local to their joint frames
  关节网格位于各自关节坐标系的局部坐标中
- tool mesh is local to J6/tool setup
  工具网格位于 J6/工具设置的局部坐标中
- base mesh is composed with the robot base transform
  底座网格与机器人的底座变换合成
- environment meshes are global
  环境网格是全局的

Use `positioned_robot(joints)` or visualization to inspect the result.

使用 `positioned_robot(joints)` 或可视化来检查结果。
