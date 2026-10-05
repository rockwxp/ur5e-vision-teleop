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
| Python package 与测试 | 尚未创建 | 后续步骤 |

## 本轮已完成的验收（2026-10-05）

锁文件 profile：core + dev。以下精确版本来自实际生成的 lock；四个直接依赖的版本输出与锁一致。

| 类型 | 包与版本 |
|---|---|
| 直接依赖 | numpy 2.4.6、PyYAML 6.0.3、pytest 9.1.1、ruff 0.16.10 |
| 传递依赖 | iniconfig 2.3.0、packaging 26.3、pluggy 1.6.0、pygments 2.21.0 |

用户报告：compile 解析 8 个包；install 成功并新增 7 个包；check 检查 11 个已安装包，输出 `All installed packages are compatible`。解析数、此次新增数和整个环境已安装数含义不同，不需要相等；当前采用 install 而非 sync，因此不宣称环境只有锁中 8 个包。

导入验证输出：numpy 2.4.6、PyYAML 6.0.3。工具输出：ruff 0.16.10、pytest 9.1.1。此证据只证明当前基础依赖安装、声明关系与导入/工具启动通过；没有运行行为测试，不证明感知、相机或控制功能通过。

当前进度：基础依赖子阶段通过，P1 整体仍待最小 package、editable 安装与 import 验证。下一步先 review 并提交配置；暂不增加 perception/simulation 依赖，也不重复解析以免无意升级版本。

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

验收：安装命令成功，依赖检查通过，两个库能导入，开发工具能运行。这里只查看 pytest 版本；尚无测试文件，不执行空测试套件。本轮输出已回填上表，以下命令保留供复现。不要现在执行 `uv pip install -e .`：配置声明了未来 `src` 布局，但 package 源码尚不存在。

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
