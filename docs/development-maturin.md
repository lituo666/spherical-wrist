# Development With Maturin

使用 Maturin 进行开发

This page is for contributors and source builds. Normal users should install
with pip:

本页面向贡献者与源码构建。普通用户应通过 pip 安装：

```bash
python -m pip install spherical-wrist
```

## Source Layout

源码结构

The source checkout is self-contained. `Cargo.toml` uses published crates.io
dependencies for the Rust crates, and Cargo resolves them during source builds:

源码检出目录是自包含的。`Cargo.toml` 为 Rust crate 使用已发布的 crates.io 依赖，Cargo
在源码构建期间解析它们：

```text
spherical-wrist/
  Cargo.toml
  pyproject.toml
  python/
  src/
```

## Build A Development Environment

搭建开发环境

```bash
uv venv --python 3.12 .venv
uv pip install maturin pytest patchelf
uv run maturin develop --release --extras test
```

Without `uv`, activate any Python 3.11 or newer virtual environment and run:

如果不使用 `uv`，请激活任意 Python 3.11 或更高版本的虚拟环境并运行：

```bash
python -m pip install maturin pytest patchelf
maturin develop --release --extras test
```

## Test

测试

Run the Rust unit tests for matrix validation, numeric conversions, and joint
validation:

运行 Rust 单元测试，覆盖矩阵校验、数值转换与关节校验：

```bash
env -u PYTHONPATH PYO3_PYTHON="$PWD/.venv/bin/python" cargo test --locked --lib
```

The tests inspect Python exceptions, so they need a Python installation with
development libraries and the same native build dependencies as the extension.
Run Cargo directly without enabling `pyo3/extension-module`; Maturin enables that
feature when building the Python extension. Rust tests run on pull requests and
pushes to `master`, and must pass before release artifact builds start.

这些测试会检查 Python 异常，因此需要一个带有开发库、且原生构建依赖与扩展相同的 Python
安装。直接运行 Cargo 时不要启用 `pyo3/extension-module`；Maturin 在构建 Python 扩展时
会启用该特性。Rust 测试在拉取请求和推送至 `master` 时运行，并且必须在发布产物构建开始
之前通过。

Run the Python tests against the installed extension:

针对已安装的扩展运行 Python 测试：

```bash
env -u PYTHONPATH PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/pytest -q
```

## Rebuild After Rust Changes

Rust 代码改动后重新构建

```bash
env -u PYTHONPATH .venv/bin/maturin develop --release --extras test
```

## Check Release Artifacts

检查发布产物

The release-artifact check builds an sdist, builds a wheel from that generated
sdist, validates metadata and README rendering with twine, installs the wheel in
a clean virtual environment, and runs the Python tests from outside the source
checkout:

发布产物检查会构建 sdist，再从生成的 sdist 构建 wheel，用 twine 校验元数据与 README
渲染，在干净的虚拟环境中安装该 wheel，并从源码检出目录之外运行 Python 测试：

```bash
uv pip install --python .venv/bin/python packaging pytest twine
PATH=.venv/bin:$PATH .venv/bin/python scripts/check_release_artifacts.py build --compatibility linux
```

Use `--compatibility pypi` when checking upload-compatible tags in a suitable
manylinux or release build environment.

在合适的 manylinux 或发布构建环境中检查可上传的标签时，请使用
`--compatibility pypi`。

## Common Source Build Issues

常见源码构建问题

If maturin reports a missing `patchelf`, install it in the virtual environment:

如果 maturin 报告缺少 `patchelf`，请在虚拟环境中安装它：

```bash
python -m pip install patchelf
```
