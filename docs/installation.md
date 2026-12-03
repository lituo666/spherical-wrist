# Installation

安装

Install the package with pip:

使用 pip 安装该软件包：

```bash
python -m pip install spherical-wrist
```

The package requires Python 3.11 or newer.

该软件包要求 Python 3.11 或更高版本。

## Check The Install

检查安装

```bash
python - <<'PY'
from spherical_wrist import KinematicModel, Robot

robot = Robot(KinematicModel(), degrees=True)
print(robot)
PY
```

## Virtual Environment

虚拟环境

A virtual environment is recommended for applications:

建议为应用创建虚拟环境：

```bash
python -m venv .venv
. .venv/bin/activate
python -m pip install spherical-wrist
```

On Windows:

在 Windows 上：

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install spherical-wrist
```

## Native Extension Note

原生扩展说明

`spherical-wrist` contains a native Rust extension. Normal users should install
a prebuilt wheel with pip. If pip has to build from source, see
[Development With Maturin](development-maturin.md).

`spherical-wrist` 包含一个 Rust 原生扩展。普通用户应通过 pip 安装预编译的 wheel。如果
pip 必须从源码构建，请参见[使用 Maturin 进行开发](development-maturin.md)。

## Running Examples From A Source Checkout

从源码检出目录运行示例

When running examples from this repository, use the interpreter where the
package is installed:

从本仓库运行示例时，请使用已安装该软件包的解释器：

```bash
python python/examples/readme_intro.py
```

If your environment has ROS or another global Python stack on `PYTHONPATH`, run:

如果你的环境中 `PYTHONPATH` 带有 ROS 或另一套全局 Python 栈，请运行：

```bash
env -u PYTHONPATH python python/examples/readme_intro.py
```
