# ur5e-vision-teleop

从零实现 UR5e 双手视觉遥操作。当前目标：稳定的纯遥操作；正式数采、训练与部署后续分阶段接入同一仓库。

| 输入 | 控制含义 |
|---|---|
| 左手伸展 / 握拳 | 打开 / 关闭夹爪 |
| 右手伸展并移动 | 控制末端 XYZ，保持朝向 |
| 右手握拳并移动 | 控制末端朝向，保持位置 |

操作者不需要旋转手掌；平移和旋转模式互斥。

- [开发手册](docs/development_handbook.md)：需求、架构、数据流与 review 基准。
- [当前环境步骤与验收记录](docs/verification/P1_environment.md)：从配置到安装的操作顺序。
- [依赖锁说明](requirements/README.md)：锁的生成、范围与恢复。

当前已有环境声明与文档，尚未实现 Python package、感知或控制代码。Conda 管理 Python 3.11，独立 uv 工具管理 Python 依赖；当前不使用 LeRobot。
