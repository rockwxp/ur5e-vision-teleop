# P1 环境配置与逐步验收

更新：2026-10-05。本文与开发手册一起维护，输出只登记实际执行结果。

## 已有证据

| 项目 | 当前结果 | 来源 |
|---|---|---|
| 仓库目录 | `/home/xiaopeng/workspace/ur5e-vision-teleop` | 用户终端及只读检查 |
| remote | `git@github.com:rockwxp/ur5e-vision-teleop.git` | Git 只读检查 |
| OS | Ubuntu 24.04.5 LTS，x86_64 | 本机只读检查 |
| Conda 环境 | `ur5e-vision-teleop` | 用户激活记录 |
| Python | 3.11.16 | 用户记录及解释器检查 |
| Python 路径 | `/home/xiaopeng/miniforge3/envs/ur5e-vision-teleop/bin/python` | 用户记录及检查 |
| uv | 0.11.21，独立工具 | 用户记录及检查 |
| 环境声明 | `environment.yml`、`pyproject.toml` 已建立 | 本次文件变更 |
| core + dev 精确锁 | 已解析 8 个包，lock 已生成 | 用户终端输出及锁文件只读检查 |
| 依赖安装与检查 | 安装成功；uv pip check 通过；numpy/PyYAML 可导入；ruff/pytest 可运行 | 用户终端输出，2026-10-05 |
| Python package 与测试 | 空 package 已创建；误装到 base，项目环境安装验收待完成 | 用户终端输出，2026-10-05；尚无行为测试 |

## 本轮已完成的验收（2026-10-05）

锁文件 profile：core + dev。以下精确版本来自实际生成的 lock；四个直接依赖的版本输出与锁一致。

| 类型 | 包与版本 |
|---|---|
| 直接依赖 | numpy 2.4.6、PyYAML 6.0.3、pytest 9.1.1、ruff 0.16.10 |
| 传递依赖 | iniconfig 2.3.0、packaging 26.3、pluggy 1.6.0、pygments 2.21.0 |

用户报告：compile 解析 8 个包；install 成功并新增 7 个包；check 检查 11 个已安装包，输出 `All installed packages are compatible`。解析数、此次新增数和整个环境已安装数含义不同，不需要相等；当前采用 install 而非 sync，因此不宣称环境只有锁中 8 个包。

导入验证输出：numpy 2.4.6、PyYAML 6.0.3。工具输出：ruff 0.16.10、pytest 9.1.1。此证据只证明当前基础依赖安装、声明关系与导入/工具启动通过；没有运行行为测试，不证明感知、相机或控制功能通过。

当前进度：P1 基础环境与空 package 安装/导入验收通过；业务测试留待功能实现阶段。环境配置已提交为 `6d76b41`（`env setup`），下一步建立最小 package；暂不增加 perception/simulation 依赖，也不重复解析以免无意升级版本。

## 第一步：确认当前环境

```bash
cd /home/xiaopeng/workspace/ur5e-vision-teleop
conda activate ur5e-vision-teleop
which python
python --version
uv --version
```

解释器应匹配上表路径。当前已经创建了 Conda 环境，不需要再执行 `conda env create`。`environment.yml` 用于另一台电脑或新环境重建；它约束 3.11 系列，不承诺恢复相同 patch/build。

## 第二步：解析当前所需依赖

```bash
uv pip compile pyproject.toml --extra dev --python "$(which python)" -o requirements/teleop-linux-py311.lock.txt
```

当前只解析 numpy、PyYAML、pytest、ruff 及其传递依赖；不添加 perception 或 simulation。成功后检查生成文件，不手改解析版本。发生报错先保留完整错误，不接着执行安装。

## 第三步：安装并检查

```bash
uv pip install --python "$(which python)" -r requirements/teleop-linux-py311.lock.txt
uv pip check --python "$(which python)"
python -c 'import numpy, yaml; print("numpy:", numpy.__version__); print("PyYAML:", yaml.__version__)'
ruff --version
pytest --version
```

验收：安装命令成功，依赖检查通过，两个库能导入，开发工具能运行。这里只查看 pytest 版本；尚无测试文件，不执行空测试套件。本轮输出已回填上表，以下命令保留供复现。初次安装依赖时尚无源码；现已完成第五步的空 package 与 editable 安装，不需重复安装。

## 第四步：review 并提交配置

安装验证通过、验收表记录实际结果后执行：

```bash
git status --short
git diff --check
git diff
git add environment.yml pyproject.toml .gitignore README.md requirements/README.md requirements/teleop-linux-py311.lock.txt docs/development_handbook.md docs/verification/P1_environment.md
git diff --cached
git commit -m "build: establish conda and uv dependency baseline"
git push
```

`git diff` 不显示未跟踪文件内容，要打开新增配置审阅；`git diff --cached` 能显示 add 后的全部变更。当前没有自动执行安装、commit 或 push。之后才进入最小 package 骨架、数据契约与 Mock 阶段。

## 第五步：最小 Python package（已完成并修复环境误装）

前置：基础环境提交 `6d76b41` 已确认，开始本轮前 Git 工作区干净；push 成功来自用户报告。只建立一个空 package，不生成感知或控制实现。

```bash
cd /home/xiaopeng/workspace/ur5e-vision-teleop
conda activate ur5e-vision-teleop
mkdir -p src/vision_teleop
touch src/vision_teleop/__init__.py
uv pip install --python "$(which python)" --no-deps -e .
uv pip check --python "$(which python)"
```

`src` 是源码容器，`vision_teleop` 是导入名，空 `__init__.py` 建立常规 Python package；不在初始化文件导入相机、模型或机器人。发行名 `ur5e-vision-teleop` 是安装元数据名称，可与导入名不同。

`-e .` 将当前项目 editable 安装到所选 Conda 环境，源码仍留在仓库。`--no-deps` 不重新解析运行依赖，沿用已安装的锁；构建 backend 仍可能在隔离环境下载，运行 lock 不冻结它。

从仓库外验证导入，排除只因当前工作目录而能导入的假象：

```bash
(
  cd /tmp
  python -c 'import sys, vision_teleop; from importlib.metadata import version; print("python:", sys.executable); print("package:", vision_teleop.__file__); print("distribution:", version("ur5e-vision-teleop"))'
)
```

预期解释器仍是项目 Conda 的 Python；package 路径为 `/home/xiaopeng/workspace/ur5e-vision-teleop/src/vision_teleop/__init__.py`；distribution 为 `0.1.0`。括号内换目录不改变外部终端目录。若任一步失败，先保留错误并定位，暂不提交为已通过。

最后查看 `git status --short`。`src/` 和本轮更新的文档应可见；生成的 `.egg-info/` 不应作为新增文件出现（由 `.gitignore` 忽略）。不因空 package 创建测试套件，不把 pytest 启动等同于业务测试通过。收到执行结果后再回填 package 验收并提供提交命令。

验收后进入 P2 相机链路：先 RGB-D 获取、对齐、时间与深度检查，再接手关键点。数据契约按手册在各阶段实现前明确，不一次生成全部未来模块。

## 第五步故障记录：安装到了 base（2026-10-05）

用户在 `(base)` 下执行安装，`$(which python)` 展开为 `/home/xiaopeng/miniforge3/bin/python`（3.13.13），而不是项目环境的 3.11.16。editable 安装完成，但 `uv pip check` 报告 Python 版本不满足要求、numpy 未安装。base 下能导入空 package 只证明 editable 路径生效，不能作为项目环境通过的证据。保留 `requires-python` 和运行依赖，不为此修改项目约束。

恢复步骤（待用户执行）：仅从 base 卸载本项目，保留 base 的其他包；然后激活项目环境并使用绝对解释器路径安装。源目录已正确建立，不需要删除或重建。

```bash
uv pip uninstall --python /home/xiaopeng/miniforge3/bin/python ur5e-vision-teleop
cd /home/xiaopeng/workspace/ur5e-vision-teleop
conda activate ur5e-vision-teleop
which python
python --version
uv pip install --python /home/xiaopeng/miniforge3/envs/ur5e-vision-teleop/bin/python --no-deps -e .
uv pip check --python /home/xiaopeng/miniforge3/envs/ur5e-vision-teleop/bin/python
(
  cd /tmp
  /home/xiaopeng/miniforge3/envs/ur5e-vision-teleop/bin/python -c 'import sys, vision_teleop; from importlib.metadata import version; print("python:", sys.executable); print("package:", vision_teleop.__file__); print("distribution:", version("ur5e-vision-teleop"))'
)
```

验收预期仍为项目解释器、仓库 src 初始化文件、发行版本 0.1.0，以及项目环境依赖检查通过。卸载结果和恢复结果收到后再登记；目前 P1 未通过。不要向 base 安装 numpy 来消除这次报错，也不更改 Python 约束。

## 环境误装与修复记录（2026-10-05）

用户在 `(base)` 下执行了 `--python "$(which python)"`，它实际选择 Python 3.13.13，导致项目被 editable 安装进 base。空包能导入不表示 Python 版本和依赖满足要求。后续安装前必须核对终端环境和 `which python`；修复时直接使用目标解释器绝对路径。

已执行：仅从 `/home/xiaopeng/miniforge3/bin/python` 卸载 `ur5e-vision-teleop`；使用 `/home/xiaopeng/miniforge3/envs/ur5e-vision-teleop/bin/python` 重新 `--no-deps -e` 安装同一仓库。没有清理 base 的其他包，没有重建环境，没有修改依赖锁或业务源码。base 元数据确认 `base contains project: False`。

正确环境检查结果：`Checked 12 packages`，`All installed packages are compatible`。从 `/tmp` 使用目标解释器导入，解释器路径为项目 Python 3.11，package 路径为仓库的 `src/vision_teleop/__init__.py`，发行版本 `0.1.0`。P1 安装与导入验收通过，不代表后续功能测试通过。

用户终端仍需手动切换（工具无法改变另一终端的 shell 状态）：

```bash
conda activate ur5e-vision-teleop
cd /home/xiaopeng/workspace/ur5e-vision-teleop
which python
python --version
```

确认解释器匹配项目路径后再继续。当前不需要再次 install。待审阅提交的文件为 `src/vision_teleop/__init__.py`、`docs/development_handbook.md` 和本记录。
