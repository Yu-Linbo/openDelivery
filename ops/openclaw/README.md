# OpenDelivery 原生工具调用

Web 助手默认使用 `OPEN_DELIVERY_PLANNER=tools`。OpenClaw 通过本地插件调用 Python 后端。聊天不加载地图和机器人快照。模型用 `od_read` 按需查事实，用 `od_submit` 暂存一个完整操作。后端只在本轮 CLI 成功返回有效回复后启动异步任务。文本里的 JSON 不能触发执行。前端继续使用原有的任务编号和进度订阅。

预约和持久化需要 [LangGraph 工作进程](../langgraph/README.md)。

## 安装

在仓库根目录执行。以下步骤适用于已配置的本机 OpenClaw 2026.9.4 和 main agent。Gateway 和后端需要同一 Linux 用户及同一个 /tmp。插件不依赖额外 npm 包。先备份 OpenClaw 配置和规则。安装会覆盖同名插件，配置补丁会替换 main 的 tools.alsoAllow 数组，已有自定义条目时先合并。

```sh
openclaw plugins install --force --accept-capabilities ./ops/openclaw/opendelivery-tools
openclaw config patch --file ops/openclaw/tools.patch.json --dry-run --json
openclaw config patch --file ops/openclaw/tools.patch.json
openclaw config validate
openclaw plugins inspect opendelivery-tools
systemctl --user restart openclaw-gateway.service
```

同步本目录 AGENTS.md 和 skills/opendelivery-operations/SKILL.md 到对应的工作区，若有 Codex 独立技能副本也需同步。确认没有运行中的助手任务后再重载 Python 后端，保留 ROS 和 Gazebo。插件为复制安装，修改插件源码后需重新安装并重启 Gateway。

## 接口与边界

- `od_read` 支持 jobs、robots、points、status_templates 和后端白名单中的只读动作。points 支持 floor_id、query 和 offset，每页 20 条。同轮相同楼层的搜索和翻页复用点位目录。提交路线时再次检查实时点位。jobs 也支持 offset 分页。raw 仅用于用户明确要求的原始结果。每轮最多 16 次读取。
- `od_submit` 支持 cancel_scheduled、reschedule、create_delivery、pickup_and_return、startup_sim、create_sim、stop_task 和 shutdown_sim。create_delivery 接收同一机器人的有序 stops。离线导航由模型明确指定 start_first。先验证整份计划及所有点位，含上线最多 8 步。创建新编号须使用 create_sim。用户意图和授权语义仍由模型判断。
- 每次请求有独立的临时 Unix 套接字和随机 turn，目录权限 0700。后端核对插件运行时的会话键。旧 turn 随请求结束失效。启用 LangGraph 时工作进程从 SQLite 恢复任务，按会话、请求编号及活动路线去重。
- 日志中检查 assistant.model_started 的 planner、assistant.tool_call、assistant.plan_validated 和 assistant.job_queued。测试使用模拟机器人和真实 Node 插件，不发导航命令。

```sh
python3 -m unittest discover -s backend/tests -p 'test_assistant*.py'
python3 -m unittest discover -s backend/tests -p 'test_openclaw_chat.py'
```

回退时在 Python 后端启动环境中设置 `OPEN_DELIVERY_PLANNER=legacy` 并重载后端，恢复旧 JSON 规划路径。若需还原 Gateway，恢复备份的工具配置和规则，禁用 opendelivery-tools 并重启 Gateway。工具调用失败不会自动改用文本 JSON 重试。

---

## 历史记录 · OpenClaw 成本与指令精简（2026-10-01）

## 模型状态

切换前真实请求使用 `openai/gpt-5.6-sol`、`medium`。用户指定的目标是 `openai/gpt-6.1-sol`、`low`（light 对应官方 low）。本机目录尚无该模型，已添加官方规格及 Codex / ChatGPT 路由条目；配置校验通过，但真实请求 HTTP 400：

> The 'gpt-6.1-sol' model is not supported when using Codex with a ChatGPT account.

因此当前默认恢复为已验证的 `openai/gpt-5.6-sol`、`low`，避免中断助手。`active.patch.json` 是可用配置，`config.patch.json` 是待账户开放后使用的目标配置。若改用 OpenAI API，需先在 OpenClaw 安全配置 API 认证，将目标模型条目的 `api` 改为 `openai-responses`，再验证真实请求；不能把订阅路由当作 API 路由。不要在聊天、仓库或日志写密钥。

官方参数来源：[GPT-6.1 Sol](https://developers.openai.com/api/docs/models/gpt-6.1-sol)。

## 已应用的精简

- 工作区 `AGENTS.md` 从 8716 bytes 的通用模板改为配送相关的简短规则；保留会话隔离、语言匹配、实时事实和隐私约束，删除日记必读、群聊表情、语音和无关主动检查。
- 重写 operations skill，移除旧的“全部请求共用 main session”要求。Codex 的通用技能在此 agent 的独立配置中禁用，operations 作为可显式调用的参考保留；OpenClaw 的自动技能清单设为空，Codex skill 的 `allow_implicit_invocation: false` 避免常规请求已经携带规则时再次读取 skill。
- main 的动态工具配置由 messaging 改为 minimal，仅提供 session_status。MCP 当前为空，配送由 bridge 白名单执行；不新增与配送无关的 MCP。原有频道配置仍保留。
- 每轮提示精简重复规则；浏览器只提供 view/floor/robot_id，不注入网址或浏览器声称的在线列表。在线状态仅来自后端实时快照。
- 点位目录完整序列化，取消 6000 字符截断，避免切坏 JSON 或丢失候选点。后端继续仅校验参数与执行 AI 计划，不使用关键词选意图、机器人或点位。
- bridge 显式使用 low 推理，覆盖旧会话的 minimal/medium；模型随 Gateway 的已验证默认值，部署可用 OPENCLAW_MODEL 显式覆盖。
- Codex 配置自动压缩阈值为 24000 tokens，工具结果预算 1200 tokens。历史会话不 reset；管理员保存的旧消息保持完整。
- 平台日志记录实际模型、prompt_tokens、cache_read、output_tokens。这些是 runtime 报告值；不要把包含缓存的上下文总量当作未缓存输入计费。

## 安装与恢复

安装前已备份到 `~/.openclaw/backups/model-cost-20261001-192915/`，含 OpenClaw 配置、原 AGENTS、原 skill 和 Codex 配置。备份含认证信息，应仅在原机器保护保存，不复制到仓库。

```sh
openclaw config patch --file ops/openclaw/active.patch.json --dry-run --json
openclaw config patch --file ops/openclaw/active.patch.json
openclaw config validate
```

`AGENTS.md`、skills 目录同步到 `~/.openclaw/workspace/`。operations skill 同步到该 agent 的 `codex-home/skills/`；`codex.settings.toml` 安装到该 agent 的 config.toml 时须保留已有 projects trust 配置。只重新加载 Gateway 和 Python 后端，不停止 ROS/Gazebo。

模型更换后必须用无执行的真实计划请求核实 `agentMeta.model`、`requestShaping.thinking` 和原始 turn_context，不能只检查配置。验证应覆盖在线机器人、全部离线时复用已有机器人、空快照不自动创建、英中文回复、否定请求，以及多站顺序计划。

## 实测结果

最近真实用户会话 `opendelivery-4a76d395403440dd850d42f8b38ffab8` 的英文配送计划包含两次导航，平台日志记录 job `023c78aab7f14b0ba4dc1613b60aa999` 已 completed。此前一轮模型输入 22231 tokens，其中 19968 命中缓存。另一个旧 main 会话报告约 79925 tokens 上下文，历史累积也是成本来源。

最终 3 个隔离规划测试均通过，机器人执行线程被拦截：在线 robot1 的英文取货送货；仅离线 robot1 时中文计划选择新 robot2 并先上线；英文否定执行请求返回 chat/空 actions。原始轨迹均确认 gpt-5.6-sol / low，每轮只有一次模型采样、零工具调用，输入分别 12298 / 12303 / 12279 tokens。测试使用固定机器人快照和两点目录；该数值不是线上费用承诺，真实输入取决于地图规模、历史和缓存。之前类似验证约 19350 tokens 输入。

上述“离线时新建 robot2”为 10 月 1 日的旧策略。10 月 4 日起按最新要求改为优先上线已有离线机器人，空快照返回澄清，自动新建编号不再作为导航前置步骤。

现有相关 Python 检查合计 56 项通过（11 bridge、18 assistant、19 web monitor、8 i18n），skill 校验和 git diff --check 通过；后端重载后游客 session 接口正常。目标 6.1 Sol 的真实验证仍被账户权限阻止。
