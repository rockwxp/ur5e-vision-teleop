# UR5e 双手视觉遥操作从零开发手册

版本：0.6　日期：2026-10-05　状态：P1 基础环境与空 package 安装/导入通过，待提交后进入 P2

本手册用于手动建立一个全新的 GitHub 仓库，并从零实现 D435i、UR5e 与 Hand-E 的双手视觉遥操作。读者不需要理解或复用任何其他本地项目。目录、类、方法和测试是逐步实现的设计；当前实际文件与验收状态以第 21 节为准。当前已创建环境配置并完成 core + dev 依赖安装检查；已建立空 Python package，尚未实现业务代码或验证遥操作功能。

当前目标是稳定的纯遥操作。正式数据集采集、LeRobot、策略训练和自动执行属于后续阶段。当前保留轻量工程日志，用于定位误识别、抖动、延迟和控制失败。

确定的交互规则：左手伸展打开夹爪，左手握拳关闭夹爪；右手伸展时以三维平移控制末端 XYZ，右手握拳时仍以三维平移控制末端朝向。操作者不需要旋转手掌。机器人末端位置与朝向分模式控制。

## 1 如何使用本手册

本手册采用“先契约、再单模块、再逐层集成”的顺序。每一步都明确输入、处理、输出和验收证据。只完成当前阶段需要的文件，不一次性建立庞大空框架。一个阶段验收通过，再连接下一层；遇到错误先回到最后一个通过的阶段。

本文中有三类内容：已经由用户确认的产品规则、为新项目提出的工程设计、必须通过实验确定的参数。产品规则不能在代码里擅自改变；设计可通过记录决定调整；参数不能未经验证当作真机安全值。

唯一持续维护主文档为 `/home/xiaopeng/workspace/ur5e-vision-teleop/docs/development_handbook.md`，已由用户复制入新仓库。独立初稿不再更新，也不要再次复制覆盖本文件。项目 remote 为 `git@github.com:rockwxp/ur5e-vision-teleop.git`。

本文的终端块是给操作者逐步执行的环境命令，不是已执行记录。包含占位符的命令须先替换；依赖某个未来文件或方法的步骤会明确前置条件，不能提前运行。

## 2 系统目标与可评审需求

### 2.1 功能规则

| 编号 | 需求 | 直接验证 |
|---|---|---|
| R01 | 左手 OPEN 请求打开，FIST 请求关闭 | 单独左手实验及输出记录 |
| R02 | 右手 OPEN 的平移改变 TCP 位置，保持进入模式时的朝向 | 虚拟目标与仿真检查 |
| R03 | 右手 FIST 的平移改变 TCP 朝向，保持进入模式时的位置 | 虚拟目标与仿真检查 |
| R04 | 手掌旋转不是连续控制输入 | 不平移而转动手掌，不应生成运动意图 |
| R05 | 两种模式互斥，切换时停止并重新建立参考 | 时间序列测试 |
| R06 | 首次启用和切换后的第一个目标没有位姿跳变 | 锚定前后目标比较 |
| R07 | 右手失效、手型不明确或数据过期时受控停止 | 故障注入 |
| R08 | 左手失效保持夹爪状态，不自动开合 | 丢手实验 |
| R09 | 双手同时握拳是合法操作，不触发退出 | 组合手势测试 |
| R10 | 用户关闭全局使能后，不接受新的机械臂或夹爪动作 | 使能测试 |
| R11 | 右手失效后恢复须确认重新启用，不靠旧输入继续运动 | 恢复测试 |
| R12 | 感知、UI 和手势分类器不能直接调用机器人驱动 | 架构 review |
| R13 | 仿真与真机有明确入口与配置，默认不启动真机 | 入口与依赖检查 |
| R14 | 命令、批准目标和实际反馈分开观察与记录 | HUD 与日志检查 |

### 2.2 当前不开发的功能

不开发训练数据集格式、VLA、强化学习、自动物体识别、自动抓取和自主规划。不把 ROS 2、MoveIt、Isaac Lab 和 LeRobot 作为当前必要框架。它们可以在明确需求后另立阶段。

 人决定任务和运动方向；算法测量人的输入；控制系统约束并执行。6D 指末端三维位置与三维朝向，夹爪开合是额外通道。末端 XYZ 和朝向不同于六个机器人关节角。

### 2.3 长期项目范围与仓库边界

当前阶段目标是稳定纯遥操作，整个新项目的长期路线是“遥操作 -> 正式数采 -> 训练 -> 策略部署”。建议先在同一个新 GitHub 仓库中分模块、分阶段推进，不因进入新阶段而自动创建新仓库。仓库名称 `ur5e-vision-teleop` 不限制后续功能；若希望名称覆盖长期范围，可在手动创建时另选更宽的名称，并统一替换本文命令中的目录和仓库名。

单仓库不是单文件、单 package 或单运行环境。遥操作、数采、训练与部署有各自入口、配置、测试及依赖组。训练可以运行在另一台 GPU 电脑和独立环境中，不安装相机和机器人 SDK；遥操作电脑不因为同仓库而必须安装训练依赖。原始数据、模型权重和大型资产放在版本化外部存储，Git 保存清单、版本与配置。

| 阶段 | 将来新增职责 | 复用当前能力 | 当前是否实现 |
|---|---|---|---|
| 遥操作 | 双手输入、模式、稳定执行 | 本手册 P0 至 P11 | 当前开发目标 |
| 正式数采 | 任务场景相机、同步观测/动作、episode、质量检查 | 时间、状态反馈、批准动作、事件出口 | 延后 |
| 训练 | 数据读取、训练配置、评估、checkpoint | 已定义的动作与观测含义 | 延后 |
| 部署 | 策略推理、动作转换、控制源切换 | 约束、连续参考、后端与停止 | 延后 |

未来目录可增加 `collection/`、`learning/`、`deployment/` 和 `integrations/lerobot/`，但当前不创建空实现。只有在模块有独立维护者、发布周期、通用复用需求或明显依赖冲突时再评估拆仓库。若拆分，共享设备与契约做成可安装 package 并固定 release/tag/commit；数据生产与训练通过版本化数据格式衔接，禁止复制核心控制代码或临时修改 sys.path 互相导入。

### 2.4 现在保留的扩展点

未来扩展依靠明确接口，不依靠现在提前实现训练系统：

- 保留观测来源、坐标、单位、源时间、配置和模型版本，后续数采不用反向猜测含义。
- 将右手手势解释留在交互层，将通用 TCP/夹爪目标留在控制层；后续策略不需要模拟手势。
- 机械臂与夹爪由通用后端执行，不让设备驱动依赖 MediaPipe 或 LeRobot。
- 调试事件提供观察出口；正式同步 recorder 可以接入，但需另定义数据 schema，不能把调试日志直接称为训练数据。
- 未来策略输出先经过显式动作适配，再进入同一监督与执行路径；人和策略同一时刻只能有一个运动控制源，切换先 HOLD。
- 动作和观测语义改变时增加契约版本。当前夹爪 OPEN/CLOSE 不保证满足所有未来策略，扩展连续开度时需显式升级。

纯遥操作的操作者相机与将来学习使用的任务场景相机承担不同职责。数采阶段需规划看得见机械臂、物体和桌面的观察视角，并同步真实状态、请求动作和实际下发动作；当前只保留相机接口和时间信息，不增加采集硬件要求。

### 2.5 LeRobot 的接入时机

当前不安装、不继承 LeRobot 基类、不按它的框架约束核心实现。可以阅读其 Robot、Teleoperator、动作与观测接口了解后续适配，但学习这些资料不是当前开发前置条件。先理解并验证自己的感知、状态机、映射和设备闭环。

正式数采开始前再评估 LeRobot 是否适合所选机器人和训练路线。若采用，在独立 integration 层封装本项目输入与设备能力，不把 LeRobot 依赖扩散进 core。训练和部署也不是必须使用 LeRobot；到对应阶段基于数据格式、算法和硬件要求选择。[LeRobot 自定义硬件接口](https://huggingface.co/docs/lerobot/en/integrate_hardware)

## 3 从零建立 GitHub 与本地 Git 仓库

### 3.1 工具职责

| 工具 | 本项目中的职责 |
|---|---|
| Git | 本地提交历史、分支和 diff |
| GitHub | 远程代码、PR、review 和 CI |
| Conda | 独立 Python 解释器环境 |
| uv | Python 依赖解析、安装和锁定 |
| Python | 执行感知、映射、仿真和设备适配代码 |

### 3.2 安装与准备

当前已检测开发电脑为 Ubuntu 24.04.5 LTS、x86_64，详见 `docs/verification/P1_environment.md`。安装 Git 后执行 `git --version`。Conda 可采用 [Miniforge 官方安装器](https://github.com/conda-forge/miniforge)，选择匹配架构的发行文件，初始化 bash 并重新打开终端，用 `conda --version` 验证。uv 使用 [官方独立安装方式](https://docs.astral.sh/uv/getting-started/installation/)，执行 `uv --version` 验证。

uv 建议作为独立工具安装，不放入之后会被依赖同步清理的应用环境。不要向系统 Python 或 Conda base 安装项目运行包。Git 作者身份与 GitHub 认证不同：前者决定提交署名，后者决定远程访问权限。凭据不进入项目文件。

### 3.3 新建仓库与 clone

在 GitHub 手动创建新仓库，候选名称为 `ur5e-vision-teleop`。截至 2026-10-05，用户已创建此仓库并 clone；本节创建步骤保留供复现，不需重复执行。初期可设为 private；公开和许可证按项目归属决定。选择初始化 README，然后 clone 这个新仓库，避免同时在本地创建第二套初始历史。[GitHub 创建仓库说明](https://docs.github.com/en/repositories/creating-and-managing-repositories/creating-a-new-repository)

下面的 `YOUR_ACCOUNT` 必须替换为实际账户；仓库名也应与实际创建结果一致。

```bash
git clone https://github.com/YOUR_ACCOUNT/ur5e-vision-teleop.git
cd ur5e-vision-teleop
git status
git remote -v
```

在新仓库中设置提交身份，示例中的姓名和邮箱替换为自己的信息：

```bash
git config user.name "YOUR_NAME"
git config user.email "YOUR_EMAIL"
```

此时应看到 remote 指向刚创建的新项目。不要 clone 其他项目作为新项目骨架。可以阅读参考实现，但所有本项目接口通过后文设计建立。

### 3.4 第一个文档提交

手动建立 `docs/`，将本手册复制为 `docs/development_handbook.md`；编写 README 的目标、交互、当前阶段与手册入口。建立 `.gitignore`，忽略环境目录、缓存、模型大文件、录像和 outputs，但保留源码、模型清单和依赖锁。

```bash
mkdir -p docs
cp /home/xiaopeng/Documents/robot_perception/vision_teleop_development_handbook.md docs/development_handbook.md
git add README.md .gitignore docs/development_handbook.md
git diff --cached
git commit -m "docs: establish vision teleoperation design"
git push
```

执行 `git add` 前必须已经手动创建 `.gitignore`。复制命令的源路径适用于当前电脑，其他电脑先传输手册并替换路径。用户已完成新仓库与手册复制；不要再次从独立初稿覆盖主文档。当前阶段按第 4 节与环境验收记录继续。

后续每一阶段建立独立功能分支，先修改契约和验收条件，再实现。PR 说明触发条件、前后行为、验证结果和 R 编号。提交具体文件，不把录制数据或环境目录整体加入。

## 4 Conda uv 与 Python 的单一环境方案

### 4.1 本项目的明确选择

采用 Conda 管理运行解释器、uv pip 管理 Python package。运行时只有一个 Conda 环境，不再建立项目 `.venv`，不使用 `uv run` 或 `uv sync` 的 project 模式。使用 uv 时显式指定活动 Conda 的解释器。

当前解释器已确认 Python 3.11.16，Conda 环境名为 `ur5e-vision-teleop`，uv 为 0.11.21。core + dev 的安装、导入与工具启动已通过；perception、simulation 和 hardware 组合尚未安装验证。MediaPipe Python 支持说明是选型依据之一，实际还要检查各 package 的 wheel 和 SDK 版本。[MediaPipe Python setup](https://developers.google.com/edge/mediapipe/solutions/setup_python)

```bash
conda create -n ur5e-vision-teleop python=3.11 pip
conda activate ur5e-vision-teleop
python --version
which python
uv --version
```

验收：Python 是所选 3.11 环境的解释器；后续安装和启动必须使用它。终端同时出现其他 venv 时先退出，避免解释器与包路径不一致。

已存在此环境，不要重新执行 `conda create`；上面的命令仅供初次复现。当前实操见 `docs/verification/P1_environment.md`。

### 4.2 环境文件各自负责什么

| 文件 | 唯一职责 | 何时手动创建 |
|---|---|---|
| environment.yml | Conda 环境名称、channel、Python 与基础工具 | 环境阶段 |
| pyproject.toml | 项目元数据、package 构建、直接依赖与 extras | 当前已创建；源码随后建立 |
| requirements/teleop-linux-py311.lock.txt | 解析后的精确 Python 依赖组合 | 声明依赖并验证后 |
| dependencies/models.json | 模型来源、版本、hash 和许可 | 模型阶段 |

`environment.yml` 不再列出第二份 Python 应用依赖；`pyproject.toml` 是直接依赖来源，lock 是解析结果。当前选择 uv pip，不同时建立 `uv.lock`。Conda 层精确 build 锁可以在平台验证后补充，但不能与 Python lock 互相宣称管理同一批包。

### 4.3 当前步骤：先安装 core 与 dev 依赖

`environment.yml`、`pyproject.toml` 和 `.gitignore` 已创建；`requirements/README.md` 说明锁范围。发行包名为 `ur5e-vision-teleop`，未来 import package 为 `vision_teleop`。初次依赖安装时尚无源码；现已建立 `src/vision_teleop/__init__.py` 并完成项目 editable 安装，详见环境验收记录。

```bash
conda activate ur5e-vision-teleop
uv pip compile pyproject.toml --extra dev --python "$(which python)" -o requirements/teleop-linux-py311.lock.txt
uv pip install --python "$(which python)" -r requirements/teleop-linux-py311.lock.txt
uv pip check --python "$(which python)"
python -c 'import numpy, yaml; print(numpy.__version__, yaml.__version__)'
ruff --version
pytest --version
```

任何一步报错先停在该步骤定位。当前 profile 为 core + dev，尚不安装 perception、simulation、hardware 或 LeRobot。精确 lock 已由用户实际执行 compile 生成，core + dev 的安装、导入和工具启动通过，结果已回填 `docs/verification/P1_environment.md`。本轮锁定 numpy 2.4.6、PyYAML 6.0.3、pytest 9.1.1、ruff 0.16.10 及四个传递依赖。当前无需重复 compile；增加依赖时再更新锁。

### 4.4 后续扩展、锁定与恢复

当前声明 core（numpy、PyYAML）、dev（pytest、ruff）、perception（MediaPipe、RealSense、OpenCV contrib）、simulation（MuJoCo）。所有版本范围是待验证候选，精确版本以解析并验证的 lock 为准。只安装一个提供 `cv2` 的 OpenCV 分发；选择 contrib 以配合 MediaPipe 的依赖，后续仍需核对实际解析结果。

当前进入最小 package 步骤，详细命令和仓库外导入验收见 `docs/verification/P1_environment.md` 第五步。手动创建空 `src/vision_teleop/__init__.py` 后，再执行 `uv pip install --python "$(which python)" --no-deps -e .` 并验证 import/package discovery。只有该初始化文件创建后才执行。构建 backend 在隔离构建环境中安装，运行 lock 不冻结构建依赖。

感知阶段在 compile 命令加入 `--extra perception`；仿真阶段再加入 `--extra simulation`，同时更新锁的 profile 说明。新增依赖重新解析、检查 diff、安装并通过该阶段最小功能检查。模型资产不随 pip 自动获得，留到模型阶段建立清单。解析成功不等于运行兼容。

恢复时先建立干净 Conda 环境，再按所需 profile 的锁安装。如果使用 `uv pip sync --python "$(which python)" requirements/teleop-linux-py311.lock.txt`，先确认它覆盖当前所有需要的依赖；sync 会移除锁外的包，可能包括 pip 和本地 editable package。本项目源码存在时，在同步后单独 editable 安装。使用独立 uv 工具继续检查，不使用创建第二环境的 `uv sync` / `uv run`。

记录 OS、Python、uv、profile 与解析日期。相同平台的更新也要验证，不承诺此锁在其他平台可直接运行。参见 [uv 环境文档](https://docs.astral.sh/uv/pip/environments/) 与 [依赖锁定文档](https://docs.astral.sh/uv/pip/compile/)。

## 5 Package 模型与框架清单

### 5.1 Package 的最小集合

下表均为待选择、安装与验证的依赖，不继承任何本地其他项目的范围或锁。

| Package | 提供能力 | 本项目自己实现的部分 | 阶段 |
|---|---|---|---|
| numpy | 向量、矩阵与数组 | 坐标约定、特征与映射策略 | core |
| mediapipe | Hand Landmarker 关键点 | 双手角色、手型、质量与输出封装 | perception |
| pyrealsense2 | 相机 SDK、对齐、反投影 | 相机生命周期与时间契约 | perception |
| opencv-contrib-python（单一分发） | 图像转换和 HUD | 状态显示与交互 | perception |
| mujoco | 物理仿真、模型加载、雅可比 | TCP、IK、场景与后端 | simulation |
| scipy | 旋转转换与数学工具 | 控制语义和旋转顺序 | core，若选用 |
| PyYAML | YAML 配置解析 | schema 验证、单位、范围与版本 | core，已选择 YAML |
| pytest | 自动测试执行 | 真实行为测试与 fixtures | dev |
| ruff | 静态与格式检查 | review 和架构判断 | dev |
| ur_rtde | UR 控制与状态接收 | 真机生命周期、目标和停止适配 | hardware |
| pymodbus 或 pyserial | 串口/Modbus 通信基础 | Hand-E 协议与异步目标管理 | hardware，按路线 |

先确定实际 wheel 兼容性再冻结版本，不在没有证据时写“已验证版本”。OpenCV 的多个分发都可能提供 `cv2`；不能同时盲目安装普通、contrib、headless 版本。检查 MediaPipe 实际依赖，选择一个支持当前 GUI 且相容的分发。

GPU、PyTorch、CUDA 和训练框架不是第一阶段的必要依赖。相机 USB 权限、图形运行库属于 OS 层，不由 pip 或 uv 自动解决。

### 5.2 模型与资产

| 资产 | 来源 | 作用 | 必须记录 |
|---|---|---|---|
| hand_landmarker.task | Google 官方模型资源 | RGB 手关键点推理 | URL、模型变体、hash、许可、适用 package |
| UR5e MJCF | MuJoCo Menagerie 官方仓库 | 机械臂几何和动力学 | 上游提交、模型路径、许可 |
| 简化平行夹爪 | 自行描述或合适许可资产 | 仿真开合和工具几何 | 尺寸、TCP、近似限制 |
| 机器人现场参数 | 实际设备测量与配置 | TCP、质量、重心和边界 | 测量日期、安装版本与验证 |

Hand Landmarker package 与 `.task` 是两个依赖，模型不应假定随 pip 自动安装。按 [官方模型与接口文档](https://developers.google.com/edge/mediapipe/solutions/vision/hand_landmarker/python) 获取资产；下载后计算 SHA-256，登记实际值。不要编造 hash 或只记录移动 URL。

Menagerie 是模型资产，不是完整遥操作程序。首次获取可以放到 `third_party/mujoco_menagerie/`，此目录不直接提交大量网格；依赖清单保存实际测试提交和许可。首次选择提交必须经过模型加载验证，不继承别的项目固定的 commit。[UR5e 模型入口](https://github.com/google-deepmind/mujoco_menagerie/tree/main/universal_robots_ur5e)

第一版可以没有精确 Hand-E 动力学，但需要合理 TCP 和夹爪碰撞几何，并明确不能据此保证真实抓取。资产不足不能用看起来相似的夹爪悄悄替代。

### 5.3 框架选择

MediaPipe Tasks 负责感知任务，RealSense SDK 负责相机，MuJoCo 负责仿真，项目自有模块负责状态、映射和控制。LeRobot 在稳定遥操作后的正式数采阶段再评估；若采用，通过 Teleoperator/Robot 适配接入，当前不安装。[LeRobot 自定义硬件说明](https://huggingface.co/docs/lerobot/en/integrate_hardware)

真机候选采用 ur_rtde，但在控制器版本、网络、运行模式和停止行为验证以前，只是方案选择。[ur_rtde 接口说明](https://sdurobotics.gitlab.io/ur_rtde/pages/getting_started/quick_start.html)

## 6 新项目目录结构

目录按职责组织，避免把所有逻辑写进入口脚本。以下是逐阶段建立的目标结构，不是本次已经创建的代码文件。

```text
ur5e-vision-teleop/
  README.md
  .gitignore
  environment.yml
  pyproject.toml
  requirements/
    teleop-linux-py311.lock.txt
  docs/
    development_handbook.md
    decisions/                       设计决定
    verification/                    各阶段验收记录
  configs/
    camera.yaml
    perception.yaml
    gestures.yaml
    mapping.yaml
    simulation.yaml
    hardware.yaml                    真机阶段才建立
    limits.yaml
  src/vision_teleop/
    contracts.py                     数据对象与单位
    config.py                        配置加载与验证
    camera/
      source.py                      FrameSource 接口
      realsense.py                   D435i 适配
      playback.py                    调试 RGB-D 回放
    perception/
      detector.py                    双手模型推理
      identity.py                    角色与身份
      localization.py                掌部深度融合
      gestures.py                    OPEN FIST UNKNOWN
      filters.py                     位置滤波与手型时间确认
    interaction/
      enable.py                      用户运行使能
      state_machine.py               进入、切换、暂停和恢复
      mapper.py                      平移到位置或朝向
      gripper_intent.py               左手目标及去重
    control/
      supervisor.py                  分通道约束
      reference.py                   连续参考生成
      runtime.py                     控制编排与单一写入者
    backends/
      base.py                        设备契约
      mock.py
      mujoco.py
      ur5e.py                        真机阶段
      hand_e.py                      真机阶段
    diagnostics/
      overlay.py
      events.py
      metrics.py
  scripts/
    inspect_camera.py                P2 后才存在
    inspect_hands.py                 P3 后才存在
    inspect_intent.py                P6 后才存在
    teleop_mujoco.py                 P8 后才存在
    teleop_hardware.py               P10 后才存在
  tests/
    unit/
    integration/
    fixtures/                       小规模脱敏标注样本
  dependencies/
    models.json
  assets/
    perception/                     下载模型，不直接进入 Git
    simulation/                     自有 MJCF 及小型配置
  third_party/                      下载上游资产，不复制成项目代码
  outputs/                          调试日志与指标，Git 忽略
```

每个 Python package 的初始化与构建规则在 P1 实现时定义。不要为了遵照树图一次生成所有空类。每个新增文件必须有明确阶段和测试归属。

## 7 架构的整体逻辑

在线主线为：

```text
相机或回放
  -> 同帧 RGB-D
  -> 双手关键点
  -> 身份与角色
  -> 右手位置 / 两手手型 / 各自有效性
  -> 滤波与时间确认
  -> 交互状态机
  -> TCP 目标与夹爪目标
  -> 分通道约束
  -> 连续控制参考
  -> Mock / MuJoCo / UR5e 与 Hand-E
  -> 实际状态反馈
       -> 状态机、监督器、HUD 和调试记录
```

两类输入：右手位置是连续量，OPEN/FIST 是离散状态。感知输出测量，不直接决定机器人怎么动；状态机决定现在能否控制和处于哪个模式；映射器产生意图；监督器限制意图；执行器处理设备语义。

| 模块 | 输入 | 输出 | 不承担的职责 |
|---|---|---|---|
| 相机 | 硬件流或回放文件 | RGB-D 与时间 | 不识别手、不控制机器人 |
| 感知 | 图像与深度 | 手、位置、手型证据 | 不访问驱动 |
| 交互 | 感知、使能、反馈 | 模式与锚定决定 | 不进行设备通信 |
| 映射 | 稳定输入、参考 | TCP/夹爪意图 | 不绕过约束 |
| 监督 | 意图、反馈、限制 | 批准或拒绝目标 | 不识别手势 |
| 连续参考 | 批准目标、时间 | 本周期参考 | 不刷新源输入寿命 |
| 后端 | 参考或夹爪目标 | 执行状态和反馈 | 不解释原始关键点 |
| 诊断 | 事件与快照 | 显示和指标 | 不直接下发运动 |

代码依赖单向指向 contracts 和各层公开接口。runtime 组装模块，反馈通过对象传入，不允许感知模块通过全局变量偷偷读驱动。基础 contracts 不导入 MediaPipe、RealSense 或机器人 SDK。

## 8 坐标 单位与控制语义

### 8.1 坐标约定

RGB 检测使用未镜像图像；HUD 可以镜像但同步转换标注。相机光学系为 X 右、Y 下、Z 前，单位米。定义操作输入方向 right、up、forward，forward 的符号现场确认。机器人目标在基座坐标系表示，TCP 是夹爪控制点，不是随意选的法兰原点。

内部长度使用米、角度使用弧度、时间使用 monotonic ns。HUD 可显示厘米和度。姿态用单位四元数 xyzw 或旋转矩阵；夹爪意图用 OPEN/CLOSE，不让 missing 隐式变成 OPEN。

操作方向映射与相机到机器人完整外参分开登记。相对遥操作可以按验证过的操作方向映射；如果未来定位真实场景点，需要相机外参。不能把方便操作者的轴映射叫成已经完成外参标定。

### 8.2 候选映射

| 右手输入 | 平移模式 | 旋转模式 |
|---|---|---|
| 左右 | 基座 Y 方向移动 | 基座 Z 轴旋转 |
| 上下 | 基座 Z 方向移动 | 基座 X 轴旋转 |
| 前后 | 基座 X 方向移动 | 基座 Y 轴旋转 |

这是候选交互配置，符号和方向通过虚拟目标实验固定。第一版采用基座固定轴，避免工具轴随朝向变化。平移增益单位 m/m，旋转增益单位 rad/m。

### 8.3 绝对目标而非重复积分

进入模式时记录手位置 `h0`、机器人实际位置 `p0` 和实际朝向 `R0`。

平移模式：`p_target = p0 + A_position × (h - h0)`，`R_target = R0`。

旋转模式：`p_target = p0`，`w = A_rotation × (h - h0)`，`R_target = Exp(w) × R0`。

w 是基座轴旋转向量，Exp 表示转换为旋转矩阵。旋转左乘约定写入契约。人的手只平移，没有掌部旋转输入。

roll/pitch/yaw 用于说明和显示；组合旋转后显示值可能耦合。这里控制的是三维朝向，不是直接逐项累加 Euler 角。若需要精确逐项 RPY 目标，必须另定顺序与奇异区域策略。UR 的 rx/ry/rz 通常是旋转向量，不能直接填 HUD 的 RPY。[UR 官方说明](https://www.universal-robots.com/manuals/EN/HTML/SW5_24/Content/prod-scriptmanual/all_scripts/rpy2rotvec_rpy_vector.htm)

同一绝对目标在高频循环被多次读取，只表示继续追踪，不能每次重复增加位移。旋转范围要有限制，第一版不支持无限转圈。模式切换丢弃旧参考，不把平移量继承成角度。

## 9 数据 pipeline 的逐层契约

| 顺序 | 输入 | 处理 | 输出 | 本层可独立看到的结果 |
|---|---|---|---|---|
| 1 | 相机 | 配对、对齐、取时钟 | CameraFrame | RGB、数值深度与 frame sequence |
| 2 | RGB | 双手关键点模型 | DetectionBatch | 两手 21 点、handedness |
| 3 | 检测与历史 | 身份匹配和角色保持 | BimanualObservation | 左右角色、身份是否确定 |
| 4 | 右手点与同帧深度 | 稳健取深度、反投影 | PalmMeasurement | 三维位置、有效率与离散度 |
| 5 | 两手点 | 手指几何特征 | GestureEvidence | OPEN/FIST/UNKNOWN 候选 |
| 6 | 位置与手势证据 | 位置滤波、时间确认 | OperatorSnapshot | 稳定位置、手型与各自 age |
| 7 | 快照、使能、反馈 | 模式与停止/锚定 | InteractionDecision | 状态及切换原因 |
| 8 | 决定、快照与锚点 | 位移映射、左手目标 | TeleopIntent | 虚拟 TCP 与夹爪目标 |
| 9 | 意图与反馈 | 约束与有效性检查 | ApprovedIntent | 原目标、批准目标或拒绝原因 |
| 10 | 批准目标与时间 | 插值和后端执行 | ExecutionReport | 下发、执行与实际反馈 |

左右手必须保留独立有效性。左手手型可仅由 RGB 判断，不要求绝对深度；右手位置控制要求有效深度。不能因左手深度缺失拒绝一个可信手型，也不能因右手关键点存在就认为位置可靠。

### 9.1 深度定位

掌部选稳定锚点，伸展与握拳尽量使用相同解剖区域，不用指尖。小邻域过滤零、非有限值、背景混入与离散异常；检查有效比例，再用稳健深度反投影。反投影使用与实际图像 profile 匹配的内参和畸变处理。[RealSense 坐标与投影文档](https://github.com/realsenseai/librealsense/wiki/Projection-in-RealSense-SDK-2.0)

先拒绝错误测量，再做滤波。深度缺失输出 invalid，不无限沿用上次深度。先用指数平滑 baseline，再评估 One Euro。身份变化、时间回退或长丢失重置滤波器。模型的相对 z 和 world 手形不是相机中的真实绝对位置。

### 9.2 时间与数据新鲜度

保存设备原始时间、帧编号、主机接收时间、推理结束、目标生成、发送和反馈时间。同进程比较用 monotonic；wall time 仅用于日志日期。没有建立设备时钟到主机的关系时，接收时间 age 只是代理指标，不能称为精确采集到执行延迟。

转发不得重新赋时间延长旧测量寿命。重复帧或非递增源时间不产生新意图。每个意图有 intent_id，源数据丢失后控制循环独立触发停止。

## 10 数据对象设计

以下名称是新项目设计。实现时选择 dataclass 等方式，但先让字段、单位和失效含义可评审。

| 对象 | 核心字段 | 不变条件 |
|---|---|---|
| CameraFrame | session_id、sequence、设备时间、receive_ns、RGB、depth_m、intrinsics、frame_id | 同帧对应、尺寸正确、内存所有权明确 |
| DetectionBatch | source_sequence、手列表、推理时间 | 空列表表示没检测到，不返回旧结果 |
| HandDetection | landmarks21、handedness label/score | 分类 score 不等于全部关键点可靠性 |
| BimanualObservation | left/right、track_id、identity_valid、原因 | 列表顺序不决定左右角色 |
| PalmMeasurement | position_m、depth_valid_fraction、spread_m、valid | invalid 不是假零位置 |
| GestureEvidence | label、特征与原因、source_sequence | 退化输出 UNKNOWN |
| StableGesture | label、confirmed_since、last_seen、valid | 两手分别确认，按真实时间 |
| OperatorSnapshot | 右手位置、两手稳定手型、独立时间/有效性、身份 | 相关字段可追溯同帧来源 |
| InteractionDecision | 会话状态、右手模式、arm/gripper enable、reanchor、reason | 全局使能与通道使能不同 |
| TcpTarget | absolute position、orientation xyzw、mode、frame_id、intent_id、valid_until | 单位四元数、绝对目标 |
| GripperTarget | OPEN/CLOSE、intent_id、源时间、有效期 | None 表示无新目标，不表示打开 |
| TeleopIntent | 可选 TCP、可选夹爪、配置版本、源信息 | 两通道独立有效 |
| RobotFeedback | joint pos/vel、实际 TCP、夹爪反馈、fault、feedback 时间 | desired 与 measured 不混合 |
| ApprovedIntent | 批准目标、限制信息、源 id、有效期 | 拒绝目标不能进入执行 |
| ExecutionReport | sent/accepted/limited/rejected、目标、反馈、原因 | 发送成功不代表到达 |
| DebugEvent | 状态、时间、id、原因、配置版本 | 不包含 token 等敏感值 |

不使用一个七维数组替代所有语义。即使数学上动作有七个量，夹爪的缺失、机械臂 HOLD、源时间和模式仍需字段明确表达。

## 11 类与方法职责

### 11.1 数据采集和感知

| 类或接口 | 方法 | 输入与输出 | 状态与错误 |
|---|---|---|---|
| FrameSource | start/read/close | read(timeout) -> CameraFrame | 启停可控、幂等 close；超时显式报告 |
| RealSenseSource | 实现 FrameSource | D435i -> RGB-D | 设备序列号选择、SDK 封装 |
| PlaybackSource | 实现 FrameSource | 调试录制 -> RGB-D | EOF 正常结束；回放时钟与源时钟分开 |
| HandDetector | detect/close | CameraFrame -> DetectionBatch | 模型加载失败不降级；双手上限 2 |
| HandIdentityTracker | update/reset | DetectionBatch -> BimanualObservation | 历史关联；歧义 invalid |
| PalmLocalizer | estimate | frame/right -> PalmMeasurement | 必须同帧；深度异常拒绝 |
| HandGestureClassifier | classify | hand -> GestureEvidence | OPEN/FIST/UNKNOWN，无设备副作用 |
| PositionFilter | update/reset | position/time -> 稳定位置 | 身份与 session 隔离 |
| GestureStabilizer | update/reset | evidence/time -> StableGesture | 独立候选计时、失效立即 invalid |

MediaPipe 选择同步 VIDEO 接口作为初始方案，使用真实单调时间并保持同帧深度。它的内部检测/跟踪优化不等于项目已完成持续身份管理。掌部三维形状可以辅助手型判断，但不要求计算掌部朝向四元数。

### 11.2 交互与映射

| 类或接口 | 方法 | 输入与输出 | 状态与错误 |
|---|---|---|---|
| EnableInput | read/consume_edges/reset | 用户输入 -> 使能状态与边沿 | 仿真锁存与硬件持续使能各自适配 |
| InteractionStateMachine | update/request_enable/request_disable/on_stop_complete/fault | snapshot/feedback -> decision | 唯一决定切换与锚定的模块 |
| TeleopMapper | anchor/map/reset | snapshot/decision -> TeleopIntent | 保存 h0、p0、R0；不访问 SDK |
| GripperIntentManager | update/reset | 左手 stable gesture -> 新目标或 None | 明确状态、去重、失效保持 |

OPEN/FIST 分类要考虑全部相关手指，不只数三根手指。拇指单独处理，手形不符合证据时 UNKNOWN。手型过渡不立即启动另一模式。右手的手掌朝向变化没有进入 mapper 的输入字段。

### 11.3 控制与设备

| 类或接口 | 方法 | 输入与输出 | 状态与错误 |
|---|---|---|---|
| SafetySupervisor | evaluate/reset | intent/feedback/context -> ApprovedIntent 或拒绝 | 两通道分别检查、全局故障阻断 |
| ReferenceGenerator | set_target/step/request_stop/reset | 批准目标/time -> 连续参考 | 不重复积分；源有效期仍受检查 |
| ArmBackend | connect/observe/send_reference/request_stop/stop_status/close | reference -> ExecutionReport | 单写入者；停止反馈与关闭不同 |
| MockArmBackend | 实现 ArmBackend | 确定性虚拟设备 | 用于契约，不冒充物理机器人 |
| MujocoArmBackend | 实现 ArmBackend、step_simulation | TCP 参考 -> IK/关节目标 | 误差和失败显式报告 |
| UR5eArmBackend | 实现 ArmBackend | 参考 -> ur_rtde | 通信和控制器 fault 不自动复位 |
| GripperBackend | connect/activate/set_target/observe/close | OPEN/CLOSE -> 执行反馈 | 独立异步，不阻塞机械臂 |
| HandEBackend | 实现 GripperBackend | 所选连接路线 -> 夹爪 | 激活/位置/速度/力/fault |

### 11.4 编排与观察

| 类或接口 | 方法 | 作用 |
|---|---|---|
| TeleopRuntime | ingest/tick/shutdown | 组装流程、读取反馈、监督和执行 |
| ConfigLoader | load/validate/fingerprint | 配置类型、单位与范围验证；加载不连接设备 |
| Overlay | render | 显示测量、状态、目标和反馈，无业务决策 |
| DebugRecorder | record/flush/close | 有界异步日志，统计丢事件 |
| Metrics | record/summary/reset | 模块耗时、age、误触发、切换与控制误差 |

每个公有方法实现时补参数、返回类型、前置条件、失败结果、阻塞上限和线程归属。不能用同一个 None 混淆“没有手”和“设备故障”。入口脚本只加载配置、组装对象和启动/清理。

## 12 状态机与完整业务流程

### 12.1 状态分层

会话状态：INIT、READY、ACTIVE、HOLD、FAULT、ESTOP、SHUTDOWN。右手模式：NONE、TRANSLATE、ROTATE、SWITCHING、ANCHORING。左手夹爪意图单独维护，避免把所有双手组合写成巨大的枚举。

| 情况 | 状态机处理 | 结果 |
|---|---|---|
| 初始化完成 | 保持设备，等待明确启用 | READY |
| 启用且右手 OPEN 稳定 | 读取实际位姿并锚定 | TRANSLATE |
| 启用且右手 FIST 稳定 | 读取实际位姿并锚定 | ROTATE |
| 右手模式改变 | 暂停、停止确认、新手型确认、锚定 | 新模式 |
| 右手 UNKNOWN/丢失/过期 | 停止，清参考 | HOLD，确认重新启用 |
| 左手无效 | 无新夹爪目标 | 保持当前夹爪 |
| 全局使能关闭 | 两通道禁止新动作，机械臂停止 | HOLD |
| 设备 fault/反馈过期 | 请求停止，禁止新动作 | FAULT |
| 物理急停 | 禁止普通命令，不自动复位 | ESTOP |
| 退出 | 停止确认、关闭连接 | SHUTDOWN，不回零、不自动开夹爪 |

### 12.2 模式切换的顺序

确认新手型候选后，不再发送旧模式运动；请求受控停止，等待反馈证明已经稳定；新手型确认通过后，保存实际 TCP 与当前手位置；首目标等于实际位姿；再开始映射后续位移。

不能 sleep 固定时间后假设停止完成。停止确认超时进入故障或 HOLD。模式手型过渡期间手的位移不继承。保持当前朝向或位置，是保持锚定时的值，不是每一帧重新锁定实际反馈，否则会产生逐步漂移。

### 12.3 分通道使能

右手失效可以仅暂停机械臂；全局使能仍有效、左手可靠且夹爪无故障时，左手可继续开合。用户主动关闭全局使能或进入全局故障时，二者都不接受新动作。HUD 必须分别显示“机械臂暂停”和“会话禁用”。

### 12.4 举例

先启用，右手伸展并向上移动，TCP 上移；右手握拳时停止并重建参考，再向上移动则调整基座 X 轴旋转；左手握拳只关闭夹爪。再把右手伸展，以当前倾斜朝向为固定朝向继续平移。双手同时握拳不退出。

## 13 并发与控制执行

感知与控制使用不同周期。相机/模型按实际帧率输出快照；控制定时检查反馈和源数据 age，生成连续参考。相机阻塞、GUI、日志和夹爪等待不能阻塞停止。

建议初期单进程、感知 worker、控制 worker 与夹爪 I/O worker 分工，UI 按图形库主线程约束运行。先用清晰的队列与不可变快照，不为复杂性引入服务。独立进程是否必要由测量决定。

感知到控制采用最新有效快照、有界缓冲；状态切换和故障事件可靠传递。控制每次读取一份一致快照，不能位置属于一帧、手型属于另一帧。机械臂只有一个运动写入者，其他模块只提交意图。

ReferenceGenerator 将批准目标变成满足线/角速度与变化率约束的连续参考。源输入过期，立即进入停止路径，即使旧目标尚未到达。被拒绝的目标不留在隐藏队列里，不能稍后解除限制后自动追上。

## 14 仿真与真机后端

### 14.1 Mock

先开发确定性的 Mock 设备：连接、读取位置与朝向、接收参考、返回反馈、受控停止和故障注入。它使你在没有相机和机器人时测试控制契约。Mock 的理想反馈不代表真机性能。

### 14.2 MuJoCo

从官方 UR5e 模型建立新场景，自己定义夹爪安装、TCP site、关节 actuator 和反馈。先不加入复杂抓取接触，只证明 TCP 的两种模式。之后再加入桌面和简化夹爪。

用当前关节作为 IK 初值，通过 TCP 雅可比实现阻尼最小二乘等数值方法，处理位置和朝向误差、关节范围、步长与不收敛。平移模式仍约束朝向，旋转模式仍约束位置。TCP 在允许空间内，不代表整条机械臂无碰撞。[MuJoCo API](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html)

仿真物理时间、输入时间和渲染频率分开。窗口暂停或渲染卡顿不能导致恢复后执行积压手部动作。IK 不收敛报告拒绝，不继续累积目标。

### 14.3 UR5e

先确认 PolyScope、网络、运行模式、SDK 和控制脚本。候选用 servoL 跟踪 TCP 参考，或经已验证 IK 后用 servoJ。正式选择记录为设计决定；不直接拿频繁 moveL 当作未经验证的连续遥操作方案。

初期先只读反馈，再单轴小范围运动，再接手部意图。验证停止命令、反馈与超时，不把停止更新等同停止运动。机器人控制器安全配置和实体急停必须独立存在，软件监督不能替代。

### 14.4 Hand-E

确认实际接线与 URCap 后选择一条通信路线。直接 RS-485 Modbus RTU 与 UR 集成路线不同，不假设普通数字 I/O 就能控制它。速度、力、激活、目标位置和 fault 依设备说明与实测配置。[Hand-E 控制文档](https://assets.robotiq.com/website-assets/support_documents/document/online/Hand-E_Instruction_Manual_Web_20190329.zip/Hand-E_Instruction_Manual_Web/Content/4.%20Control.htm)

夹爪 worker 异步执行目标，机械臂循环只读反馈与提交请求。初始化状态未知时先读状态，不默认打开。退出、暂停和丢手不自动释放物体。请求关闭、实际闭合、接触物体分别显示。

## 15 参数与配置的验证方式

| 参数组 | 要记录的内容 | 如何验证 |
|---|---|---|
| 相机 | serial、尺寸、fps、frame_id | 枚举与同帧对齐 |
| 模型 | 路径、hash、API 版本 | 加载及双手输出 |
| 深度 | 距离范围、邻域、有效比例、离散度 | 静止和坏深度实验 |
| 手型 | OPEN/FIST 特征阈值、确认时间、滞回 | 标注回放与混淆统计 |
| 滤波 | alpha/cutoff、reset gap | 抖动与延迟同时比较 |
| 映射 | 轴符号、m/m、rad/m、死区、旋转范围 | 虚拟目标单轴实验 |
| 控制 | 周期、输入 age、反馈 age、停止超时 | deadline 与故障注入 |
| 约束 | 工作空间、速度、加速度、关节范围 | 仿真与现场独立验证 |
| 夹爪 | 路线、地址、速度、力、超时 | 夹爪独立测试 |

候选实验初值可用相机 30 Hz、仿真参考 100 Hz、手型确认 200 ms、输入 age 150 ms、平移增益 0.3 m/m、旋转增益 2 rad/m。它们是待验证实验参数，不是实际文件内容、测试结论或真机安全值。

时间确认使用真实时间而不是固定帧数。Python sleep 不保证硬实时；真机周期按接口要求和 deadline 测量确定。配置加载要有类型与范围验证，不通过就启动失败；运行日志保存配置 fingerprint。

## 16 从零逐步实现与每步验收

本节决定实际开发顺序。每个阶段只生成其对应代码，并在 PR 中用输入样本和输出证据证明行为。当前所有阶段均为“待开始”，本次仅完成手册。

### P0 仓库与手册

操作：按第 3 节建立新仓库，提交 README、忽略规则和本文。输出：自己的远程仓库与第一条文档历史。验收：remote 正确，Git 里无环境和大资产，本文可打开。Review：没有引用不理解的项目实现，没有声称功能已完成。

### P1 环境与 package

操作：创建 Conda 环境，手动建立 metadata、src package 与初始依赖，按第 4 节安装。输出：可导入的空业务 package、清晰依赖来源和验证记录。验收：解释器路径、包安装与 uv pip check 正确。Review：只有一个 runtime 环境，尚不存在的 extras 不用于运行。

### P2 只读相机

输入：D435i。实现：FrameSource、RealSenseSource、CameraFrame 和 inspect_camera。输出：RGB、深度、内参、时间与序列号。验收：不导入机器人驱动，断连有明确错误，数值深度可保存再回放。Review：深度图与 RGB 正确对应，不用伪彩色图替代原始深度。

### P3 双手关键点与身份

输入：P2 的 CameraFrame。实现：HandDetector、角色与身份、inspect_hands。输出：两手关键点与独立身份有效性。验收：左右手分别举起、同时出现、分离、交叉；歧义时明确 UNKNOWN/invalid。Review：不依检测列表顺序、不把镜像标签当已验证左右手。

### P4 OPEN FIST 分类

输入：P3 的两手关键点。实现：分类器和两手独立 stabilizer。输出：候选手型、稳定手型、确认时间。验收：左右手各测试伸展、握拳、过渡、侧视与遮挡；保存标注与混淆统计。Review：所有相关手指被考虑，不把不确定手型强制分类。

### P5 右手三维位置

输入：右手掌部点与同帧深度。实现：PalmLocalizer、PositionFilter。输出：原始/滤波位置、质量与原因。验收：伸展和握拳分别静止及移动；无效深度、背景混入和异常跳变能拒绝。Review：不用手掌旋转或指尖作为运动输入，先判质量再滤波。

### P6 交互与虚拟目标

输入：P4/P5 快照、使能、虚拟反馈。实现：状态机、mapper、左手目标、inspect_intent。输出：虚拟 TCP、夹爪意图、模式事件。验收：模式切换重建参考，首目标零变化，旋掌不产生运动；右手失效后确认恢复，双拳合法。Review：位置/朝向固定量、轴和单位明确。

### P7 Mock 控制闭环

输入：TeleopIntent。实现：监督器、连续参考、Mock、runtime。输出：批准目标、执行报告和反馈。验收：重复快照不重复积分，陈旧数据受控停止，拒绝目标不延迟执行；左手独立可操作。Review：只有一个运动写入者，停止由反馈确认。

### P8 MuJoCo 分模式遥操作

输入：P7 相同目标契约。实现：模型加载、TCP、IK 和仿真入口。输出：可见机器人位姿及误差。验收：XYZ 模式朝向保持、朝向模式位置保持；失效暂停；IK 不收敛不会继续推进。Review：不把腕部关节单独运动等同末端 RPY。

### P9 稳定性与诊断

输入：完整链路和故障场景。实现：HUD、异步记录与 metrics。输出：可重复的误判、切换、误差和延迟结果。验收：至少 100 次模式切换、30 次左手开合和30次右手丢失恢复，记录次数、失败与条件，不只写成功率。Review：误触发与漏触发均报告，日志不阻塞停止。

可先提出仿真稳态误差目标为位置 2 mm、角度 1°，并单独统计保持误差与停止时间；实验前在验收记录固定。若模型和控制限制导致未达到，说明原因并评审调整，不悄悄改标准。

### P10 真机设备独立接入

输入：现场参数与已通过 P9 的控制契约。实现：UR5e 后端只读到低速单轴，Hand-E 独立验证，再整合。输出：真实反馈、停止证据、夹爪状态。验收：TCP、方向、工具参数、使能、故障与停止全部明确。Review：仿真入口不能启动真机，配置不复制他人现场数值。

### P11 稳定真机纯遥操作

先单模式，再切换，再双手组合；受控范围内重复实验。输出：已验证配置、操作指南和已知限制。验收标准根据现场设备确定，不用仿真通过代替。通过后另行编写正式数采阶段设计，才考虑 LeRobot 和训练。

## 17 日常开发与 Code review

### 17.1 每个阶段的提交流程

建立功能分支 -> 阅读对应契约 -> 更新本阶段计划 -> 实现最小模块 -> 单模块验收 -> 与上一阶段集成 -> 更新 verification 记录 -> 提交 PR -> review -> 合并。分支与 PR 对应一个清晰行为，环境升级和真机接入不混入手势 PR。

测试工具安装并配置后，可运行：

```bash
ruff check src tests scripts
pytest
git diff --check
```

空 tests 不应被解释成所有功能测试通过。硬件测试与无硬件 CI 分开标记；CI 不连接机器人、不要求相机。文档编辑只做文档检查，不运行设备。

### 17.2 Review 必查

- [ ] 当前阶段、R 编号、实际完成状态明确。
- [ ] 每个字段可说明来源、单位、坐标系、时间及失效含义。
- [ ] 感知层不调用驱动，入口脚本不塞业务算法。
- [ ] 右手 OPEN/FIST 选择模式，连续输入只有掌部平移。
- [ ] 左手开合独立，双拳不触发退出。
- [ ] 过渡手型不产生运动，切换停止确认并重建参考。
- [ ] 首目标零变化；保持量固定于模式锚定时刻。
- [ ] 身份歧义、深度失效、旧帧和反馈过期均有明确拒绝行为。
- [ ] 转发不刷新源数据寿命，同目标不重复积分。
- [ ] 请求、批准、发送、实际反馈分开。
- [ ] 夹爪通信、相机、UI 和日志不阻塞机械臂停止。
- [ ] 退出不自动开夹爪、回零或复位硬件 fault。
- [ ] 默认诊断/仿真，真机单独显式入口。
- [ ] 依赖、模型和配置具有版本及验证证据。
- [ ] 测试覆盖失效路径，不仅复制实现公式。

### 17.3 Review 结果如何写

每条问题附文件、行号、触发条件、后果和建议。静态判断与实机结果分开。P0/P1 包括失效持续运动、单位错误、切换跳变和默认真机启动；必须修复后才能验收。可用性和诊断缺口可按阶段登记，但不能把未实现的碰撞或奇异检查布尔默认值当证据。

PR 需要回答：本次实现什么、输入什么、输出什么、谁调用谁、出错怎么处理、如何验证。这样你能沿着数据流理解实现，而不是只看一大批文件。

## 18 工程日志与界面

HUD 显示左右角色、候选/稳定手型、TRANSLATE/ROTATE/HOLD、全局及通道使能、源 age、右手定位质量、当前目标/实际 TCP、夹爪请求/反馈、切换进度和故障原因。明确标记 Mock、MuJoCo 或真实设备。

调试事件保存 session、源 sequence、intent_id、配置版本和时间链。指标包括有效跟踪、深度失败、身份歧义、手型误触发/漏触发、模式切换、停止耗时、控制误差、各循环 p50/p95/max 与 deadline misses。

日志采用有界异步队列；丢事件计数，不能阻塞控制。这不是正式训练数据集。录制 RGB-D 时保存数值深度、相机参数与时间，供回放复现。共享调试样本前检查人物隐私，不将大录像默认提交 Git。

## 19 常见错误与定位顺序

| 现象 | 先看哪层 | 重点检查 |
|---|---|---|
| 找不到相机 | P2 | USB、权限、序列号、其他程序占用 |
| 左右反了 | P3 | 原始/镜像输入、标注转换与单手实验 |
| 手型来回跳 | P4 | 分类证据、过渡 UNKNOWN、时间确认 |
| 握拳时位置跳 | P5/P6 | 锚点、手型过渡和重新参考 |
| 虚拟目标正确但机器人错 | P7/P8 | 坐标、TCP、旋转表示、IK |
| 切模式突然转 | P6/P7 | 旧锚点、积压意图、停止确认 |
| 开夹爪时机械臂卡 | P7/P10 | worker 阻塞和锁占用 |
| HOLD 后继续动 | P7/P10 | 后端停止语义及实际反馈 |
| 参数修改无效 | 配置层 | 是否真正加载、profile 和 fingerprint |
| uv 安装却无法导入 | P1 | 解释器路径、环境和 package discovery |

排错时先保留触发样本，再定位最早出现错误的层。不要同时调模型阈值、滤波增益和机器人速度，否则无法判断改善来自哪里。

## 20 待确认信息与设计决定

开始 P0/P1 不需要等待全部硬件信息。进入相关阶段前补齐：系统版本、D435i 安装/距离、手型样本、旋转方向体验、UR PolyScope 与网络、Hand-E 接线与 URCap、TCP/质量/重心、工作区域、使能输入和真实停止验收。

`docs/decisions/` 记录重大决定：问题、选择、理由、代价、验证与调整条件。当前基线决定是新项目独立实现、Conda 加 uv pip 单环境、双手分模式、绝对 TCP 目标、基座轴旋转、夹爪独立通道、先 Mock/MuJoCo 后真机。

## 21 持续维护与实现状态

正文保持当前要求；版本历史由 Git 保留。需求变化先更新手册，再列受影响模块和测试；实现完成后回填验收记录。代码不应静默改变已确认交互。后续 review 引用本文 R 编号、数据契约和 P 阶段。

| 阶段 | 当前状态 | 证据 |
|---|---|---|
| 手册 | v0.6，仓库文件为唯一维护版本 | 本文 |
| P0 新仓库 | 仓库与 remote 已建立，手册已复制 | 环境提交 `6d76b41`；本轮新增指南待提交 |
| P1 环境与 package | core + dev 检查通过；空 package 已建立但误装到 base，项目环境安装与导入待恢复验收 | `docs/verification/P1_environment.md` |
| P2 至 P9 感知与仿真 | 待开始 | 尚无 |
| P10 至 P11 真机 | 待开始 | 尚无 |
| 数采训练 | 后续范围 | 不在当前开发任务 |

| 版本 | 日期 | 说明 |
|---|---|---|
| 0.1 | 2026-10-04 | 从零项目、明确数据流与逐步验收的首版手册；不依赖任何其他本地仓库 |
| 0.2 | 2026-10-04 | 明确当前稳定纯遥操作目标、单仓库分阶段扩展、独立运行环境、LeRobot 可选接入及未来契约边界 |
| 0.3 | 2026-10-05 | 登记实际新仓库、Python/uv/OS，创建环境配置，明确 core + dev 的解析安装步骤；尚无应用代码 |
| 0.4 | 2026-10-05 | 回填用户实际解析、安装、依赖检查、库导入与工具版本；基础依赖通过，P1 package 骨架仍待完成 |
| 0.5 | 2026-10-05 | 确认环境配置提交；新增手动建立最小 package、editable 安装与仓库外导入的步骤，执行结果待回填 |
| 0.6 | 2026-10-05 | 记录空 package 误装到 base 的原因与恢复命令；保留 Python 3.11 约束，使用明确解释器路径重新验收 |
| 0.6 | 2026-10-05 | 修复 base 误装，正确 Python 3.11 环境 editable 安装与仓库外导入通过；P1 验收完成 |

## 22 参考资料与适用范围

1. [xArm 参考仓库](https://github.com/pablofntdz/xarm-gesture-control)：可阅读相机、关键点、手势及控制组织。其关节模式不是本项目 TCP 朝向控制，气动夹爪不是 Hand-E。不把它作为新仓库复制骨架。
2. [MediaPipe Hands](https://arxiv.org/abs/2006.10214)：理解手掌检测与关键点跟踪；不能替代绝对深度和机器人控制。
3. [MediaPipe Framework](https://arxiv.org/abs/1906.08172)：理解感知管线、时间流和调度；本项目使用高层 Tasks 接口。
4. [MediaPipe Hand Landmarker](https://developers.google.com/edge/mediapipe/solutions/vision/hand_landmarker/python)：实现时核对当前模型、API、输出和时间要求。
5. [RealSense SDK](https://github.com/realsenseai/librealsense)：设备、对齐、反投影与安装资料。
6. [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie)：官方仿真模型与许可。
7. [ur_rtde](https://sdurobotics.gitlab.io/ur_rtde/pages/getting_started/quick_start.html)：真机控制与反馈接口。
8. [Conda 环境指南](https://docs.conda.io/projects/conda/en/stable/user-guide/tasks/manage-environments.html) 与 [uv 文档](https://docs.astral.sh/uv/pip/environments/)：环境及依赖操作。

架构、状态机、候选参数和验收顺序是本项目设计，不是上游资料已经证明的稳定能力。稳定性证据由你按 P0 至 P11 逐步建立并 review。
