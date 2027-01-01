# OpenDelivery 原生工具调用

Web 助手默认使用 `OPEN_DELIVERY_PLANNER=tools`。OpenClaw 通过本地插件调用 Python 后端。聊天不加载地图和机器人快照。模型用 `od_read` 按需查事实，用 `od_submit` 暂存一个完整操作。后端只在本轮 CLI 成功返回有效回复后启动异步任务。文本里的 JSON 不能触发执行。前端继续使用原有的任务编号和进度订阅。

预约和持久化需要 [LangGraph 工作进程](../langgraph/README.md)。

## 安装和重新部署

默认使用 `openai/gpt-6-luna`、low 推理和 OpenClaw 内置的 `openai-chatgpt-responses` 路由。模型定义在 [active.patch.json](active.patch.json)。不要为 Luna 强制指定 Codex agentRuntime。后端默认跟随 Gateway，部署时清除旧的 `OPENCLAW_MODEL` 和 `OPENCLAW_THINKING` 覆盖。

以下步骤适用于 OpenDelivery 专用的 OpenClaw 2026.9.4 实例。Gateway 和后端须使用同一 Linux 用户并共享 /tmp。安装按 ID 合并 OpenAI 自定义模型，保留其他模型定义。安装会替换同名插件、模型允许列表和 main 的 tools.alsoAllow，并将 Gateway 设为本地回环监听。共享实例请先合并自定义设置。备份和认证状态只放在仓库外。

在仓库根目录、启动 Gateway 前运行。脚本安装本地工具插件，应用模型和工具补丁并校验配置。它不安装 OpenClaw 本身。空白状态卷首次启动时，OpenClaw 可能需要从 npm 下载运行依赖，请预留网络访问和启动时间。

```sh
bash ops/openclaw/setup.sh
openclaw config get agents.defaults.model.primary
openclaw plugins inspect opendelivery-tools
```

Docker 部署应持久化容器用户的 `~/.openclaw`，在相同挂载、用户和网络环境中运行脚本。使用服务名 web、工作目录为仓库根目录的 Compose 部署时，可在维护窗口内执行以下命令。先确认没有正在执行的任务。

```sh
docker compose run --rm --no-deps web bash ops/openclaw/setup.sh
```

已有有效登录时复用原状态卷。新卷或登录过期时，使用有 Luna 权限的账号在运行环境内完成设备登录，并确保该环境可以访问 OpenAI 和 ChatGPT。不要把登录输出、运行时配置或状态目录提交到 Git。

```sh
openclaw models auth login --provider openai --device-code
```

将本目录的 `AGENTS.md` 和 `skills/` 合并到 OpenClaw 工作区，保留本机已有规则。内置路由无需安装 `codex.settings.toml`。启动或重启 Gateway 使插件生效，Docker 中由启动脚本管理 Gateway 时启动或重建 web 服务。随后在助手中发送“只查询机器人状态，不执行动作”，核对日志中出现 `od_read`、`gpt-6-luna` 且没有新任务。配置校验本身无法确认账号权限。

## 接口与边界

- `od_read` 支持 jobs、robots、points、status_templates 和后端白名单中的只读动作。points 支持 floor_id、query 和 offset，每页 20 条。同轮相同楼层的搜索和翻页复用点位目录。提交路线时再次检查实时点位。jobs 也支持 offset 分页。raw 仅用于用户明确要求的原始结果。每轮最多 16 次读取。
- `od_submit` 支持 cancel_scheduled、reschedule、create_delivery、pickup_and_return、startup_sim、create_sim、stop_task 和 shutdown_sim。create_delivery 接收同一机器人的有序 stops。离线导航由模型明确指定 start_first。先验证整份计划及所有点位，含上线最多 8 步。创建新编号须使用 create_sim。用户意图和授权语义仍由模型判断。
- 每次请求有独立的临时 Unix 套接字和随机 turn，目录权限 0700。后端核对插件运行时的会话键。旧 turn 随请求结束失效。启用 LangGraph 时工作进程从 SQLite 恢复任务，按会话、请求编号及活动路线去重。
- 日志中检查 assistant.model_started 的 planner、assistant.tool_call、assistant.plan_validated 和 assistant.job_queued。测试使用模拟机器人和真实 Node 插件，不发导航命令。

```sh
python3 ops/openclaw/test_setup.py
python3 -m unittest discover -s backend/tests -p 'test_assistant*.py'
python3 -m unittest discover -s backend/tests -p 'test_openclaw_chat.py'
```

回退时在 Python 后端启动环境中设置 `OPEN_DELIVERY_PLANNER=legacy` 并重载后端，恢复旧 JSON 规划路径。若需还原 Gateway，恢复备份的工具配置和规则，禁用 opendelivery-tools 并重启 Gateway。工具调用失败不会自动改用文本 JSON 重试。
