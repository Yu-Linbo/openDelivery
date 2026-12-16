# OpenDelivery Backend API

Backend base URL defaults to `http://<host>:8001`.

Web pages must use these HTTP APIs for all runtime data and operations. The frontend must not read workspace files directly; maps, robot state, logs, and downloads are exposed by backend endpoints.

## Web APIs

These endpoints are used by `web/app.js`.

### Bootstrap

- `GET /api/web/bootstrap`
  - Purpose: initial Web payload.
  - Returns: `floors`, `robot_status_cache`, `pose`, `log_bag`, `timestamp`.

### Robot Presence And Lifecycle

- `GET /api/robot/status/cache`
  - Purpose: list known robots from persisted status plus live pose/managed process state. The Web robot selector filters this response to `online: true`.
  - Returns: `{ items: [...] }`; each item includes `localization_method`
    (`slam_toolbox`, `gazebo_ground_truth`, or legacy `amcl`).

- `GET /api/robot/pose`
  - Purpose: current pose snapshot.
  - Returns: `{ timestamp, source, robots }`.

- `GET /api/robot/pose/stream`
  - Purpose: SSE stream for pose updates.

### Per-robot Navigation Settings

- `GET /api/robot/settings?robot_id=<id>`
  - Returns the selected robot's server-side settings, source (`defaults` or `saved`),
    online/navigation readiness, and last runtime-apply result.
- `POST /api/robot/settings`
  - Body: `{"robot_id":"robot2","settings":{"max_linear_speed":0.18,"max_angular_speed":0.6,"inflation_radius":0.55}}`
  - Atomically stores values under that robot ID in `backend/data/robot_settings.json`.
  - When the robot and Nav2 controller are online, applies values immediately to the
    namespaced controller, recoveries server, and local/global costmaps. Otherwise
    `runtime.state` is `pending_restart`; a navigation stack launched by this workspace
    loads the saved values on its next start. Independently managed physical robots must
    mount or synchronize the same configuration source in their machine-side startup.
  - Limits: linear speed `0.05..2.0 m/s`, angular speed `0.1..3.0 rad/s`, inflation
    radius `0.22..3.0 m`.

- `POST /api/ros/lifecycle/startup`
  - Body: `{ "robot_id": "robot2", "sim_mode": "sim" }`
  - Purpose: start selected robot simulation stack.

- `POST /api/ros/lifecycle/startup-cancel`
  - Body: `{ "robot_id": "robot2" }`
  - Purpose: cancel frontend pending startup state.

- `POST /api/ros/lifecycle/shutdown`
  - Body: `{ "robot_id": "robot2" }`
  - Purpose: shutdown selected robot simulation stack.

### Maps And Monitor

- `GET /api/floors`
  - Purpose: list available map floors.
  - Returns: `{ floors: ["nh_102", ...] }`.

- `GET /api/maps/{floor}`
  - Purpose: read map data through backend.
  - Returns: `{ floor, pgm, yaml }`.

- `GET /api/mapping/live?robot_id={robot}`
  - Purpose: live mapping occupancy grid snapshot.

- `POST /api/mapping/save`
  - Body: `{ "map_name": "...", "robot_id": "robot2" }`
  - Purpose: save the current occupancy grid and slam_toolbox pose graph.
  - Returns: `yaml`, `pgm`, `pose_graph` and `pose_graph_data` paths; the request
    fails if either pose-graph file was not produced.

- `GET /api/maps/{floor}/assets`
  - Purpose: load semantic PNG/legend and map-scoped semantic points.
  - Point file: `map/{floor}/{floor}_points.json`.
  - Point types include `elevator_inside`, `elevator_waiting`, `standby`, `custom`, and
    `relocalization`; legacy `elevator` remains readable as an elevator-inside point.

- `POST /api/maps/{floor}/assets/points`
  - Body: `{ "points": [{ "id": "lift_a", "name": "A座电梯内", "type": "elevator_inside|elevator_waiting|standby|custom|relocalization", "x": 1, "y": 2, "yaw": 0 }] }`.
  - Purpose: atomically replace map-scoped points. IDs must be unique; coordinates must be finite numbers.

- `POST /api/maps/{floor}/assets/raster` / `semantic`
  - Body: PGM `pgm_data` or PNG `png_data` base64 data URL.
  - Purpose: atomically save map-editor raster/semantic layers; image validity and dimensions are checked. Existing file permissions are preserved.
  - Raster payloads must contain a complete grayscale PGM with the existing map's dimensions; semantic payloads must contain a PNG with the same dimensions. Other image formats and dimension changes are rejected before writing.

- `GET /api/robot/{robot_id}/task`
  - Returns the latest ROS task snapshot, robot ID and last reported floor in `status.floor`. The task is null before its first update. This polling endpoint skips process, sensor, log and settings inspection.

- `GET /api/robot/{robot_id}/detail`
  - Purpose: read-only robot detail payload: status, robot-scoped ROS nodes, process CPU/memory and log summary.

- `GET /api/robot/{robot_id}/scan_2d`
  - Purpose: current 2D scan overlay. Returns HTTP 200 with `available: false` until data arrives.

- `GET /api/robot/{robot_id}/planned_path`
  - Purpose: current planned path overlay. Returns HTTP 200 with `available: false` until data arrives.

### Robot Commands

- `POST /api/robot/command`
  - Purpose: map switch and localization commands.
  - Typical body: `{ "type": "localize_nav_command", "robot_id": "robot2", "mode": "both", "map_name": "nh_102", "x": 0, "y": 0, "yaw": 0 }`.

### Gazebo Web View

- `GET /api/gazebo/topdown/state`
  - Purpose: read topdown camera model pose.

- `GET /api/gazebo/top_camera/status`
  - Purpose: topdown image availability and freshness.

- `GET /api/gazebo/top_camera`
  - Purpose: compatibility endpoint returning the latest raw RGB frame as Base64 JSON.

- `GET /api/gazebo/top_camera.jpg`
  - Purpose: low-latency JPEG frame for the web monitor; includes `X-Frame-Seq`
    and `X-Frame-Age-Sec` response headers.

- `POST /api/gazebo/set_model_state`
  - Purpose: move Gazebo model/camera through backend.

### Logs

- `GET /api/log_bag/matches`
  - Purpose: list indexed backup bags plus active `log_bag/{robot}/*_terminal_bag` directories.
  - Active bags are returned with `live: true`, `deletable: false`, and `downloadable: false`; they remain read-only replayable before the 10 MiB rotation threshold is reached.

  - Recorder timestamps are CST (`+08:00` / filename suffix `+0800`); task-scoped bags expose their task IDs in `tags`.
- `GET /api/log_bag/matches?robot_name={robot}`
  - Purpose: read one robot's indexed and active bags.
  - If neither `match.json` nor an active bag exists, returns the robot entry with `no_log: true` and empty `bags`.

- `POST /api/log_bag/download`
  - Body: `{ "files": ["log_bag/robot2/backup/bags/20260609T080918_terminal_bag", "log_bag/robot2/backup/logs/20260609T080918_terminal_log.txt"] }`
  - Purpose: download selected log files/directories as a zip.
  - Zip layout: flat top-level entries only — `*_terminal_bag/` directories and `*_terminal_log.txt` files (no `log_bag/.../backup/...` prefix).

- `POST /api/log_bag/replay`
  - Multi-bag body: `{ "bags": ["log_bag/robot2/backup/bags/first_terminal_bag", "log_bag/robot2/backup/bags/second_terminal_bag"] }` (up to 24).
  - Legacy single-bag body remains supported: `{ "bag": "log_bag/robot2/backup/bags/first_terminal_bag" }`.
  - Purpose: read rosbag2 SQLite directories in read-only mode, sort them by recorded start time, and concatenate them into one offline timeline with a 1 µs boundary between bags so the final frame of one bag remains selectable.
  - Multi-bag requests skip a bag that has been removed by retention or cannot be parsed when at least one other bag can play; HTTP 200 includes `skipped_bags: [{"bag": "...", "error": "..."}]` and corresponding `warnings`. A single invalid bag returns 400 (or 404 if missing); if every selected bag fails, the request returns 400 (or 404 when all are missing). Paths outside `log_bag` still reject the whole request.
  - Returns: bag segments/topic metadata plus decoded pose, scan, path, `RobotStatus`, `TaskStatus`, velocity, a deduplicated `timeline.maps` derived from `RobotStatus.current_map`, and bounded aspect-preserving JPEG preview samples from `/<robot>/front_camera/image_raw` and `/<robot>/front_down_camera/image_raw`. Each sample identifies its segment and source bag. This endpoint never starts a ROS node or publishes a topic.

## Web And AI Shared APIs

These are safe for both Web and future AI workflows when called through backend.

- `GET /api/robot/waypoints?robot_id={robot}`
  - List waypoints.

- `POST /api/robot/waypoints/record`
  - Body: `{ "robot_id": "robot2", "name": "home", "x": 0, "y": 0, "yaw": 0 }`
  - Record waypoint.

- `POST /api/robot/waypoints/goto`
  - Body: `{ "robot_id": "robot2", "name": "home" }`
  - Navigate to waypoint.

- `POST /api/robot/motion/goto`
  - Body: `{ "robot_id": "robot2", "x": 0, "y": 0, "yaw": 0, "floor_id": "floor1" }`
  - Creates a navigation `TaskInfo` on `/<robot>/task_info`; `task_manager` forwards it to the
    navigation executor instead of the Web backend sending a Nav2 action directly.

- `GET /api/robot/{robot_id}/task`
  - Returns the latest ROS task snapshot, robot ID and last reported floor in `status.floor`. The task is null before its first update. This polling endpoint skips process, sensor, log and settings inspection.

- `GET /api/robot/{robot_id}/detail`
  - Includes the latest root `TaskStatus` as `task`, including `work_queue`, `model_status`,
    aggregate status, pose index/count, and progress for the robot detail task tab.

- `POST /api/robot/motion/velocity`
  - Body: `{ "robot_id": "robot2", "linear": 0.1, "angular": 0.0, "seconds": 1, "confirmed": true }`
  - Confirmed timed velocity command.

- `POST /api/robot/motion/teleop`
  - Body: `{ "robot_id": "robot2", "linear": 0.2, "angular": 0, "active": true, "confirmed": true, "session_id": "...", "sequence": 1 }`.
  - Purpose: hold-to-drive Web teleop through `/<robot>/advance/cmd_vel`. The ROS bridge switches heartbeat control mode to `JOY` while active, publishes zero and restores `AUTO` on release, and ignores stale sequence numbers. A 0.8 s renewable lease automatically stops output after browser/network loss.

## Reserved For AI / Debug

These endpoints are not primary Web user workflows. Keep them backend-only and use with care.

- `POST /api/ros/read-only`
  - Body: `{ "cmd": "ros2 topic list", "timeout": 15 }`
  - Read-only ROS introspection allowlist.

- `GET /api/ros/lifecycle/status`
  - Lifecycle component status.

- `POST /api/ros/lifecycle/transition`
  - Component lifecycle transition.

- `GET /api/ros/debug/nodes`
  - Debug node table.

- `POST /api/ros/debug/nodes/lifecycle_set`
  - Debug lifecycle transition by node name.

- `GET /api/ros/nodes/status`
  - Managed/discovered ROS node status.

- `POST /api/ros/nodes/create`
  - Create supported managed ROS node.

- `POST /api/ros/nodes/control`
  - Start/pause/restart managed node.

- `POST /api/ros/nodes/discovered/kill`
  - Kill discovered ROS node.

- `POST /api/assistant/chat`
  - Body: `{ "message": "...", "session_id": "opendelivery-...", "context": { ... } }`
  - The default planner uses the [OpenDelivery plugin](../ops/openclaw/README.md) through the local OpenClaw Gateway. Only a validated native `od_submit` call can stage an operation. Text replies cannot launch a task.
  - Optional `request_id` is 32 lowercase hexadecimal characters. Retrying with the same ID in this conversation returns the stored job. The durable planner returns `engine: "langgraph"`, `job_id`, `job_status`, and `run_at` (Unix seconds or null). An accepted job is not proof of arrival.
  - With the [graph runtime](../ops/langgraph/README.md), `od_submit` takes an optional future ISO 8601 `run_at` with offset for a one-time route. Use `od_read(resource="jobs")` for current-conversation jobs and `cancel_scheduled` with matching robot and job IDs to cancel a pending job. Use `reschedule` with a new `run_at` to update a future reservation. Both operations return a receipt and preserve the original job ID.
  - Logged-in users must submit their current server-owned session. New conversations use a unique OpenClaw `--session-key`; the original conversation and guest requests continue using the existing main session.
  - The model selects a robot and destinations from on-demand `od_read` results. The backend validates the complete route and expands explicit `start_first` and ordered stops into allowlisted actions. The original `OPEN_DELIVERY_PLANNER=legacy` mode accepts JSON plans.
  - Native responses use `decision` values `execute` for a staged plan, `query` for reads and `chat` for other replies including clarification. The legacy path also supports `clarify`. Only explicit raw reads return API data in `actions`.
  - Replies include `language`, `status_text`, and the selected `robot_id`; status text follows the request language, independently of the frontend locale. All route legs are awaited, including the return leg of a pickup round trip. Plans support up to eight actions including prerequisites.
- `POST /api/assistant/session`
  - Body: `{ "session_id": "...", "history": [{ "role": "user", "text": "..." }] }`.
  - Returns `{ "authenticated": true/false, "user": "...", "session": {...} }`. On the first authenticated visit, imports up to 50 existing browser messages. Subsequent visits load the current persisted conversation. Guests do not create a server session.
- `POST /api/assistant/reset`
  - Body: `{ "session_id": "current session id" }`. Login required (403 for guests). Archives the current conversation and returns an empty new session. A stale session id returns 409 without creating another conversation.
- `GET /api/assistant/sessions` / `GET /api/assistant/sessions/{session_id}`
  - Login required. Lists the current user's active and archived conversations, or returns that conversation's messages. Other users' sessions return 404.
  - Admin UI: `/opendelivery/assistant-admin.html` (or `assistant-admin.html` on a local frontend).
- `POST /api/assistant/tasks`
  - Send `session_id` and `action` (`list`, `reschedule` or `cancel`). The backend limits access to the current conversation. A signed-in user must provide the active session ID. Guest access uses the browser session ID.
  - `list` accepts a nonnegative `offset` and returns up to 20 `items` plus `more`. Running and queued tasks come first, followed by reservations in execution order and then past jobs.
  - Changes require `job_id`, `robot_id` and the integer `revision` returned by the list. Rescheduling also requires a future ISO 8601 `run_at` with a time zone. A successful change returns `job_id`, `status` and a text `reply`. HTTP 409 means the change could not be applied. Refresh before retrying.
- `GET /api/assistant/jobs/{job_id}`
  - Returns concise progress and terminal results for a background assistant action sequence.
  - Final action results are also saved to the conversation that started the job, even if it has since been archived.

Assistant histories are persisted in `backend/data/assistant_sessions.sqlite` (override with `OPEN_DELIVERY_ASSISTANT_DB`), excluded from git. Identity comes from `X-Auth-User`, accepted only when the TCP peer matches `OPEN_DELIVERY_AUTH_PROXIES` (default `100.64.0.2`, the existing linbo.lol proxy). `guest`, missing headers, and headers from other peers are anonymous. Do not add browser/client addresses to this trusted list.

The linbo.lol nginx `/opendelivery/api/` location must overwrite `X-Auth-User` with `$linbo_user`, the identity returned by its existing `auth_request`. See [assistant deployment](../docs/assistant-sessions.md).

- `GET /api/ros/threads/status`
  - Backend ROS bridge thread status.

- `POST /api/ros/threads/control`
  - Backend ROS bridge thread control.

### bag 回放关联日志

- `GET /api/log_bag/text?path={URL编码的录制日志相对路径}`：返回 `path`、`text`、`bytes`、`truncated`、`limit_bytes`。只读 `log_bag` 内 `.log` / `.txt` 文件；拒绝目录穿越和越界符号链接。大文件仅返回末尾 2 MiB 中的完整行。路径非法返回 400，文件不存在返回 404，读取失败返回 500。
- `POST /api/log_bag/replay` 的 `timeline.logs` 包含 bag 中可用的 `rcl_interfaces/msg/Log` 消息（`t`、`epoch`、`level`、`node`、`message`）。多 bag 合并时添加 `segment_index`、`bag`，`t` 使用合并回放时间轴。

播放器优先使用 bag 自带日志；无此消息时自动读取索引中的关联文本日志，并根据对应 segment 的 `source_start_time_ns` 进行同步。没有日志或读取失败不会阻断地图、相机及状态回放。详见 [日志规范](../docs/logging.md)。
