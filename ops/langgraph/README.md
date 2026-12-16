# 配送调度与恢复

在聊天面板中可以说“明天早上九点，让 robot1 从一楼前台取货，送去四楼办公室”。机器人和地点以本机目录为准。接着可以问“我预约了哪些配送？”，说“改到明天下午两点半”或“取消刚才的预约”。未指定将来时间时，明确的操作请求立即进入队列。预约只支持单次配送和取货返回，使用北京时间。相对时间以收到这轮请求时为准。周期任务和条件触发尚未实现。

## 管理预约

聊天面板中的“任务”按当前对话列出运行中、排队、预约和历史任务。每页显示 20 条，预约按时间从近到远排列。面板可见时每 5 秒刷新，编辑时间期间暂停自动刷新。页面直接调用任务接口，不调用大模型。

改期只修改执行时间，保持原任务编号、机器人和取送顺序。后台在同一 SQLite 写事务内检查归属、版本、状态及同路线相同时间的冲突。其他页面已更改预约或调度器已领取任务时，请刷新列表确认最新状态。

## 环境

Web 后端保留 ROS Foxy 的 Python 3.8。在仓库根目录用 uv 创建独立的 Linux Python 3.12 环境。依赖版本见 requirements.lock。已安装 Python 3.12 时也可直接创建 venv 并用 pip 安装同一份锁定文件。

```sh
export UV_PYTHON_INSTALL_DIR="$PWD/.graph-runtime/python"
uv venv --python 3.12 .graph-runtime/venv
uv pip install --python .graph-runtime/venv/bin/python -r ops/langgraph/requirements.lock
.graph-runtime/venv/bin/python -E backend/tests/test_delivery_graph.py
python3 backend/tests/test_graph_worker.py
```

安装 [OpenDelivery 工具插件](../openclaw/README.md) 1.2 或更新版本。重载 Web 后端后，server.py 在主进程启动时托管 delivery_graph.py，自动重启退出的工作进程。父进程关闭后工作进程通过 stdin EOF 退出。工作进程按数据库文件加独占锁。查询和执行均使用同一后端端口，不需要开放新的服务端口。

- `OPEN_DELIVERY_GRAPH_PYTHON` 可指定独立解释器路径，默认为项目的 .graph-runtime/venv/bin/python。
- `OPEN_DELIVERY_JOBS_DB` 可以指定任务库，默认为 backend/data/assistant_jobs.sqlite。请限制数据库及备份访问权限。会话消息仍在原来的 assistant_sessions.sqlite。
- 找不到独立解释器时，仅支持内存模式的立即执行。更改解释器或回退规划协议前，请先核对待执行任务。切换到 legacy 不会自动取消已登记任务。旧数据库重新挂载后，尚在执行窗口的任务可以继续运行。

## 工作流程

OpenClaw 负责自然语言理解和工具参数。Web 后端验证同一轮的工具提交和模型返回，按会话持久化计划。工作进程每秒查一次到期任务，同一机器人串行执行路线，停止请求可以独立处理。执行期间无需网页、模型或第二次对话。

1. ready 读取最新状态、解析目标，取货返回还会记录起点。已上线的机器人无需再次启动。不可用或忙碌时报告失败，不替换机器人。已预约时在线的机器人若到时离线，且计划没有授权上线，则停止。
2. send 在下发前写入 SQLite 检查点，记录确定的导航 task_id、目标和超时截止时间。
3. observe 只等待该 task_id 对应的 Finished，或等待已下发的上线请求就绪。重启遇到待确认动作时只核实原动作，无法确认则失败。导航回执因连接中断而丢失时，继续核对原编号，绝不重发导航。停止指令绑定提交时的任务编号，执行前复核并在收到 Terminated 后确认。若已切换到新任务，停止请求失败，不会中断新任务。
4. commit 保存本步结果并移至下一步。done 写入最终状态。登录用户可在原会话查看进度，游客可在原浏览器会话中查询预约。

同一会话的 request_id 可复用原任务。不同请求若对应相同的机器人、点位序列和预约时间，且同一会话中已有待执行或运行中的任务，将复用它。已完成后可以再次明确下单。该机制无法保证外部 ROS 服务恰好执行一次。

程序默认允许最多 5 分钟的排队或恢复延迟。超过窗口的未开始步骤标为失败，避免停机后执行过期指令。正在等待导航或上线的步骤沿用原截止时间。没有定时清理历史记录，生产维护时需关注数据库大小。

## 验证

test_delivery_graph.py 使用临时数据库和模拟动作。test_graph_worker.py 使用本机临时 HTTP 端口模拟两段导航，在第一段下发后关闭工作进程，再启动新进程核对两次下发的目标和编号。两组测试不读取生产任务，不下发真实机器人指令。浏览器回归测试使用模拟数据。安装 playwright-core 后，设置 CHROME_BIN 指向 Chrome，并运行 `node web/tests/assistant_tasks_browser.cjs`。
