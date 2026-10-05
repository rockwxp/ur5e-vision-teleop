# 依赖锁

直接依赖来自 `../pyproject.toml`，不要手工填写传递依赖版本。当前第一份锁的 profile 为 **core + dev**，平台为 Ubuntu x86_64 / Python 3.11。

在仓库根目录、激活 Conda 环境后执行：

```bash
uv pip compile pyproject.toml --extra dev --python "$(which python)" -o requirements/teleop-linux-py311.lock.txt
uv pip install --python "$(which python)" -r requirements/teleop-linux-py311.lock.txt
uv pip check --python "$(which python)"
```

截至 2026-10-05，锁文件已实际生成，core + dev 安装、依赖检查与导入/工具启动通过，详见 `../docs/verification/P1_environment.md`。当前无需重新 compile。未来引入 perception 或 simulation 时，将对应 `--extra` 加入 compile 命令，更新本文件中的 profile，检查版本 diff，再安装并验证。不要用部分 profile 的锁同步一个已安装完整功能依赖的环境。

`uv pip install -r` 用于当前分步安装，不会清理未列出的包。需要严格恢复时另建干净 Conda 环境后安装此锁；已有环境采用 `uv pip sync` 前先核对 profile，sync 会移除锁外的包。当前不要使用 `uv sync` 或 `uv run`，避免额外创建 `.venv`。

构建 backend 属于隔离构建依赖，不由这份运行依赖锁冻结。当前仅安装依赖；创建 `src/vision_teleop/` 并检查 package discovery 后，再单独 editable 安装本项目。解析成功与 `uv pip check` 通过不等于相机、模型或机器人功能通过。
