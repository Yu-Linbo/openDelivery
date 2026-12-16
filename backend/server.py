#!/usr/bin/env python3
import base64
import contextvars
import json
import gzip
import math
import os
import queue
import re
import shlex
import shutil
import subprocess
import sys
import threading
import time
import signal
import zipfile
import uuid
from datetime import datetime
from io import BytesIO
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import List, Optional, Tuple
from urllib.parse import parse_qs, unquote, urlparse

from ros_sensor_store import (
    get_gazebo_models,
    get_planned_path,
    get_scan,
    get_scans,
    augment_topdown_for_api,
    get_topdown_image,
    get_topdown_jpeg,
    get_topdown_image_status,
)
from robot_lifecycle import RobotLifecycleOrchestrator, run_shell_process_group
import map_assets
import bag_replay
import ros_node_store
import ros_task_store
import openclaw_chat
import assistant_sessions
import assistant_jobs
import robot_settings
import log_files
import logging
import diagnostic_logging
import navigation_processes

_BACKEND_DIR = Path(__file__).resolve().parent
if str(_BACKEND_DIR) not in sys.path:
    sys.path.insert(0, str(_BACKEND_DIR))

LOGGER = logging.getLogger("opendelivery.server")
ROOT_DIR = Path(__file__).resolve().parent.parent
MAP_DIR = ROOT_DIR / "map"
LOG_BAG_DIR = ROOT_DIR / "log_bag"
ROBOT_SETTINGS_PATH = Path(
    os.environ.get("OPEN_DELIVERY_ROBOT_SETTINGS_PATH")
    or ROOT_DIR / "backend" / "data" / "robot_settings.json"
)
ROBOT_SETTINGS = robot_settings.RobotSettingsStore(ROBOT_SETTINGS_PATH)
MAX_LOG_BAG_REPLAY_SELECTION = 24
_LOG_BAG_DELETE_LOCK = threading.Lock()


def _configure_ros_transport(root_dir: Path, env=None):
    """Make direct backend starts use the same compatible Fast DDS profile."""
    target = os.environ if env is None else env
    target.setdefault("ROS_LOCALHOST_ONLY", "1")
    target.setdefault("RCUTILS_CONSOLE_OUTPUT_FORMAT", "[{severity}] [{time}] [{name}]: {message}")
    target.setdefault("RCUTILS_COLORIZED_OUTPUT", "0")
    repo_profile = str(Path(root_dir) / "backend" / "fastdds_udp_only.xml")
    target.setdefault("FASTRTPS_DEFAULT_PROFILES_FILE", repo_profile)
    # A long-running start_web_stack.sh may still carry the repository's old
    # UDPv4 value after a backend-only supervisor restart. Normalize that known
    # legacy combination while preserving unrelated user-supplied profiles.
    if (
        target.get("FASTRTPS_DEFAULT_PROFILES_FILE") == repo_profile
        and str(target.get("FASTDDS_BUILTIN_TRANSPORTS") or "").upper() == "UDPV4"
    ):
        target["FASTDDS_BUILTIN_TRANSPORTS"] = "DEFAULT"
    else:
        target.setdefault("FASTDDS_BUILTIN_TRANSPORTS", "DEFAULT")
    return target


# ``start_web_stack.sh`` exports these values, but developers also commonly run
# ``python3 backend/server.py`` directly. Configure them before ros_tf_bridge
# imports rclpy so the bridge, Gazebo world and robot stacks stay consistent.
_configure_ros_transport(ROOT_DIR)


def _rpy_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> Tuple[float, float, float]:
    """Roll, pitch, yaw (rad) for ``gz model -R -P -Y`` fallback; same convention as common ROS utilities."""
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 1e-12:
        return 0.0, 0.0, 0.0
    qx /= norm
    qy /= norm
    qz /= norm
    qw /= norm

    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    sinp = 2.0 * (qw * qy - qz * qx)

    # At pitch +/-90 degrees the usual roll/yaw formula becomes atan2(0, 0).
    # Choosing roll=0 and deriving the equivalent heading from the rotation
    # matrix preserves the topdown camera's world yaw instead of dropping it.
    if abs(sinp) >= 1.0 - 1e-9:
        roll = 0.0
        pitch = math.copysign(math.pi / 2.0, sinp)
        matrix_01 = 2.0 * (qx * qy - qz * qw)
        matrix_11 = 1.0 - 2.0 * (qx * qx + qz * qz)
        yaw = math.atan2(-matrix_01, matrix_11)
        return roll, pitch, yaw

    roll = math.atan2(sinr_cosp, cosr_cosp)
    pitch = math.asin(sinp)
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def try_publish_topdown_camera_pose(
    model_name: str,
    x: float,
    y: float,
    z: float,
    reference_frame: str,
    orientation: Optional[Tuple[float, float, float, float]],
):
    """Use the bridge-to-Gazebo topic for interactive overhead-camera motion."""
    if (
        model_name != "topdown_camera"
        or reference_frame != "world"
        or orientation is None
    ):
        return None
    try:
        import ros_command_queue

        ox, oy, oz, ow = orientation
        ros_command_queue.enqueue_command_and_wait(
            {
                "type": "topdown_camera_pose",
                "x": float(x),
                "y": float(y),
                "z": float(z),
                "orientation": {
                    "x": float(ox),
                    "y": float(oy),
                    "z": float(oz),
                    "w": float(ow),
                },
            },
            timeout=0.5,
        )
    except (RuntimeError, TimeoutError, queue.Full):
        return None
    return {"ok": True, "output": "topdown_camera_pose_topic"}


def call_gazebo_set_model_state(
    root_dir: Path,
    model_name: str,
    x: float,
    y: float,
    z: float,
    yaw: float,
    reference_frame: str,
    orientation: Optional[Tuple[float, float, float, float]] = None,
):
    """Call /gazebo/set_model_state via ros2 CLI with sourced workspace.

    Positions are in ``reference_frame`` (typically Gazebo ``world``).
    If ``orientation`` is ``(qx, qy, qz, qw)``, it is applied; otherwise yaw-only about Z (legacy).
    """
    fast_disabled = os.environ.get("GAZEBO_SET_STATE_DISABLE_FAST", "").strip().lower() in (
        "1",
        "true",
        "yes",
    )
    if not fast_disabled:
        try:
            from gazebo_set_state_client import try_set_model_state_fast

            fast = try_set_model_state_fast(
                model_name,
                x,
                y,
                z,
                yaw,
                reference_frame,
                orientation=orientation,
            )
            if fast is not None:
                return fast
        except RuntimeError:
            raise
        except Exception:  # noqa: BLE001
            pass

    ros_distro = (os.environ.get("ROS_DISTRO") or "foxy").strip()
    install_setup = Path(root_dir) / "install" / "setup.bash"
    install_src = f'source "{install_setup}"' if install_setup.is_file() else "true"

    # Preflight: in some setups service list can show stale entries, while the service
    # is actually unreachable from this process (common with cross-container DDS).
    probe_cmd = (
        f'set -eo pipefail; source "/opt/ros/{ros_distro}/setup.bash"; '
        f'cd "{root_dir}" && {install_src}; '
        "python3 - <<'PY'\n"
        "import rclpy\n"
        "from gazebo_msgs.srv import SetModelState\n"
        "rclpy.init()\n"
        "node = rclpy.create_node('set_model_state_probe_web')\n"
        "cli = node.create_client(SetModelState, '/gazebo/set_model_state')\n"
        "ok = cli.wait_for_service(timeout_sec=1.5)\n"
        "print('OK' if ok else 'NO')\n"
        "node.destroy_node()\n"
        "rclpy.shutdown()\n"
        "PY"
    )
    probe = subprocess.run(
        ["bash", "-lc", probe_cmd],
        capture_output=True,
        text=True,
        timeout=6.0,
        env=os.environ.copy(),
    )
    if probe.returncode != 0 or "OK" not in (probe.stdout or ""):
        # Fallback: use Gazebo native transport command, which is often more reliable
        # than ROS service calls in mixed host/container DDS setups.
        q_model = shlex.quote(str(model_name))
        if orientation is not None:
            ox, oy, oz, ow = orientation
            r, p, y_ang = _rpy_from_quaternion(ox, oy, oz, ow)
            rpy = f"-R {float(r)} -P {float(p)} -Y {float(y_ang)}"
        else:
            rpy = f"-R 0.0 -P 0.0 -Y {float(yaw)}"
        gz_cmd = (
            f'cd "{root_dir}" && '
            f"gz model -m {q_model} "
            f"-x {float(x)} -y {float(y)} -z {float(z)} "
            f"{rpy}"
        )
        gz_proc = subprocess.run(
            ["bash", "-lc", gz_cmd],
            capture_output=True,
            text=True,
            timeout=8.0,
            env=os.environ.copy(),
        )
        if gz_proc.returncode != 0:
            msg = (gz_proc.stderr or gz_proc.stdout or "").strip() or "gz model failed"
            raise RuntimeError(
                "set_model_state service unreachable and gz fallback failed: " + msg
            )
        return {
            "ok": True,
            "output": (gz_proc.stdout or "").strip(),
            "fallback": "gz model",
        }

    q_model = shlex.quote(str(model_name))
    q_ref = shlex.quote(str(reference_frame))
    if orientation is not None:
        ox, oy, oz, ow = orientation
        ori = f"orientation: {{x: {float(ox)}, y: {float(oy)}, z: {float(oz)}, w: {float(ow)}}}"
    else:
        ori = (
            f"orientation: {{x: 0.0, y: 0.0, "
            f"z: {math.sin(float(yaw) / 2.0)}, w: {math.cos(float(yaw) / 2.0)}}}"
        )
    payload = (
        "{model_state: {"
        f"model_name: {q_model}, "
        "pose: {"
        f"position: {{x: {float(x)}, y: {float(y)}, z: {float(z)}}}, "
        f"{ori}"
        "}, "
        "twist: {"
        "linear: {x: 0.0, y: 0.0, z: 0.0}, "
        "angular: {x: 0.0, y: 0.0, z: 0.0}"
        "}, "
        f"reference_frame: {q_ref}"
        "}}"
    )
    cmd = (
        f'set -eo pipefail; source "/opt/ros/{ros_distro}/setup.bash"; '
        f'cd "{root_dir}" && {install_src}; '
        "ros2 service call /gazebo/set_model_state gazebo_msgs/srv/SetModelState "
        f"{shlex.quote(payload)}"
    )
    proc = subprocess.run(
        ["bash", "-lc", cmd],
        capture_output=True,
        text=True,
        timeout=12.0,
        env=os.environ.copy(),
    )
    if proc.returncode != 0:
        msg = (proc.stderr or proc.stdout or "").strip() or "ros2 service call failed"
        raise RuntimeError(msg)
    out = (proc.stdout or "").strip()
    ok = ("success: True" in out) or ("success=true" in out)
    if not ok:
        raise RuntimeError(out or "set_model_state returned non-success")
    return {"ok": True, "output": out}


class RosNodeManager:
    """Manage configurable ROS node processes for web control page."""

    def __init__(self, root_dir: Path):
        self._root_dir = Path(root_dir)
        self._lock = threading.Lock()
        self._procs = {}
        self._last_error = ""
        self._managed_nodes = self._load_managed_nodes()

    def _load_managed_nodes(self):
        raw = (os.environ.get("ROS_MANAGED_NODES_JSON") or "").strip()
        if raw:
            try:
                data = json.loads(raw)
                if isinstance(data, list):
                    out = []
                    for item in data:
                        if not isinstance(item, dict):
                            continue
                        node_id = str(item.get("id") or "").strip()
                        if not node_id:
                            continue
                        out.append(
                            {
                                "id": node_id,
                                "name": str(item.get("name") or node_id),
                                "start_cmd": str(item.get("start_cmd") or "").strip(),
                                "stop_cmd": str(item.get("stop_cmd") or "").strip(),
                                "match": str(item.get("match") or node_id).strip(),
                                "match_regex": bool(item.get("match_regex")),
                                "persistent": bool(item.get("persistent")),
                                "note": str(item.get("note") or "").strip(),
                            }
                        )
                    if out:
                        return out
            except Exception as exc:  # noqa: BLE001
                self._last_error = f"invalid ROS_MANAGED_NODES_JSON: {exc}"

        return [
            {
                "id": "simulation_world",
                "name": "simulation_world",
                "persistent": True,
                "start_cmd": (
                    "ros2 launch simulate simulate.launch.py "
                    "robot_name:=simulation_world namespace:=simulation_world "
                    "start_gazebo:=true spawn_robot:=false use_sim_time:=true"
                ),
                "stop_cmd": (
                    "pkill -f 'ros2 launch simulate simulate.launch.py.*"
                    "robot_name:=simulation_world' || true; "
                    "pkill -f 'gzserver .*openDelivery/install/simulate/share/simulate/worlds/"
                    "drawn_model.world' || true"
                ),
                "match": "robot_name:=simulation_world",
                "match_regex": False,
                "note": "共享 Gazebo/Xvfb 世界（不属于任何单台机器人）",
            },
        ]

    _NODE_ID_VALID = re.compile(r"^[a-zA-Z0-9][a-zA-Z0-9_-]{0,63}$")

    @classmethod
    def _sanitize_node_fragment(cls, v: str, field_name: str) -> str:
        s = (v or "").strip()
        if not cls._NODE_ID_VALID.match(s):
            raise ValueError(f"{field_name} invalid: use [a-zA-Z0-9_-], 1-64 chars, start with letter/digit")
        return s

    def _make_fake_pub_spec(self, robot_name: str, current_map: str) -> dict:
        rn = self._sanitize_node_fragment(robot_name, "robot_name")
        cm = self._sanitize_node_fragment(current_map, "current_map")
        node_id = f"fake_pub_{rn}"
        return {
            "id": node_id,
            "name": node_id,
            "persistent": False,
            "start_cmd": f"cd src/fake/scripts && python3 fake_pub.py --ros-args -p robot_name:={rn} -p current_map:={cm}",
            "stop_cmd": f"pkill -f 'python3 fake_pub.py.*robot_name:={rn}' || true",
            "match": f"robot_name:={rn}",
            "note": f"假数据发布 (robot_name={rn}, current_map={cm})",
        }

    def create_fake_pub_node_and_start(self, robot_name: str, current_map: str):
        spec = self._make_fake_pub_spec(robot_name, current_map)
        with self._lock:
            exists = any(s.get("id") == spec["id"] for s in self._managed_nodes)
            if not exists:
                self._managed_nodes.append(spec)
        # 默认创建后立即启动；若已存在则按重启语义处理，避免重复拉起
        status = self.control(spec["id"], "restart")
        return {"node_id": spec["id"], "status": status}

    def _make_slam_mapping_spec(self, robot_name: str = "sim_robot") -> dict:
        rn = self._sanitize_node_fragment(robot_name, "robot_name")
        svc = (
            f"ros2 service call /{rn}/slam/set_stack_lifecycle_transition "
            f"custom_msgs_srvs/srv/SetStackLifecycleTransition "
            f"'{{node_name: \"slam\", transition: \"mapping\"}}'"
        )
        stop_svc = (
            f"ros2 service call /{rn}/slam/set_stack_lifecycle_transition "
            f"custom_msgs_srvs/srv/SetStackLifecycleTransition "
            f"'{{node_name: \"slam\", transition: \"inactive\"}}'"
        )
        return {
            "id": "slam_bringup_mapping",
            "name": "slam_bringup_mapping",
            "persistent": False,
            "start_cmd": svc,
            "stop_cmd": stop_svc,
            "match": f"/{rn}/slam/lifecycle_manager",
            "note": f"SLAM mapping via slam lifecycle manager (robot={rn})",
        }

    def create_slam_mapping_node_and_start(self, robot_name: str = "sim_robot"):
        spec = self._make_slam_mapping_spec(robot_name)
        with self._lock:
            for i, s in enumerate(self._managed_nodes):
                if s.get("id") == spec["id"]:
                    self._managed_nodes[i] = spec
                    break
            else:
                self._managed_nodes.append(spec)
        status = self.control(spec["id"], "restart")
        return {"node_id": spec["id"], "status": status}

    @property
    def managed_nodes(self):
        return list(self._managed_nodes)

    def _bash_prefix(self):
        ros_distro = (os.environ.get("ROS_DISTRO") or "foxy").strip()
        install_setup = self._root_dir / "install" / "setup.bash"
        install_src = f'source "{install_setup}"' if install_setup.is_file() else "true"
        fastdds_transport = os.environ.get("FASTDDS_BUILTIN_TRANSPORTS") or "DEFAULT"
        fastdds_profile = os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE") or str(
            self._root_dir / "backend" / "fastdds_udp_only.xml"
        )
        return (
            # Don't use `set -u` because ROS setup.bash may reference
            # optional env vars (e.g. AMENT_TRACE_SETUP_FILES) that aren't set.
            f"export FASTDDS_BUILTIN_TRANSPORTS={shlex.quote(fastdds_transport)}; "
            f"export FASTRTPS_DEFAULT_PROFILES_FILE={shlex.quote(fastdds_profile)}; "
            f'set -eo pipefail; source "/opt/ros/{ros_distro}/setup.bash"; '
            f'cd "{self._root_dir}" && {install_src}; '
        )

    def _find_pids(self, match_text: str, *, match_regex: bool = False):
        if not match_text:
            return []
        try:
            pattern = re.compile(match_text) if match_regex else None
        except re.error:
            return []
        try:
            proc = subprocess.run(
                ["ps", "-eo", "pid=,args="],
                capture_output=True,
                text=True,
                timeout=2.0,
            )
        except Exception:
            return []
        pids = []
        for line in (proc.stdout or "").splitlines():
            txt = line.strip()
            if not txt:
                continue
            matched = bool(pattern.search(txt)) if pattern else match_text in txt
            if not matched:
                continue
            parts = txt.split(None, 1)
            if not parts:
                continue
            try:
                pid = int(parts[0])
            except ValueError:
                continue
            if pid == os.getpid():
                continue
            pids.append(pid)
        return pids

    def _node_status(self, spec):
        node_id = spec["id"]
        with self._lock:
            proc = self._procs.get(node_id)
        proc_running = bool(proc and proc.poll() is None)
        pids = self._find_pids(
            spec.get("match") or "",
            match_regex=bool(spec.get("match_regex")),
        )
        running = proc_running or bool(pids)
        return {
            "id": node_id,
            "name": spec.get("name") or node_id,
            "running": running,
            "managed": True,
            "persistent": bool(spec.get("persistent")),
            "pid": proc.pid if proc_running else None,
            "process_count": len(pids),
            "note": spec.get("note") or "",
        }

    def _run_shell(self, cmd: str, timeout: float = 15.0):
        if not cmd:
            raise ValueError("empty command")
        full_cmd = self._bash_prefix() + cmd
        return run_shell_process_group(
            full_cmd,
            timeout=timeout,
            env=os.environ.copy(),
        )

    def _start_node(self, spec):
        node_id = spec["id"]
        start_cmd = (spec.get("start_cmd") or "").strip()
        if not start_cmd:
            raise RuntimeError(f"node {node_id} has no start_cmd")
        full_cmd = self._bash_prefix() + start_cmd
        log_dir = _BACKEND_DIR / "logs"
        try:
            log_dir.mkdir(parents=True, exist_ok=True)
        except OSError:
            log_dir = None
        collector = None
        log_path = None
        if log_dir is not None:
            safe_id = re.sub(r"[^a-zA-Z0-9_.-]+", "_", str(node_id))[:120] or "node"
            log_path = log_dir / f"managed_{safe_id}.log"
            try:
                # Preflight the destination before attaching a subprocess pipe.
                with open(log_path, "a", encoding="utf-8"):
                    pass
                collector = subprocess.Popen(
                    [sys.executable, str(_BACKEND_DIR / "managed_logging.py"), "--path", str(log_path), "--node", str(node_id)],
                    stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, start_new_session=True,
                )
            except OSError:
                diagnostic_logging.event(LOGGER, logging.WARNING, "managed.log_unavailable", node_id=node_id, exc_info=True)
                log_path = None
        try:
            proc = subprocess.Popen(
                ["bash", "-lc", full_cmd],
                cwd=str(self._root_dir),
                stdout=collector.stdin if collector else subprocess.DEVNULL,
                stderr=subprocess.STDOUT if collector else subprocess.DEVNULL,
                env=os.environ.copy(),
                preexec_fn=os.setsid,
            )
        except Exception:
            diagnostic_logging.event(LOGGER, logging.ERROR, "managed.start_failed", node_id=node_id, exc_info=True)
            raise
        finally:
            if collector:
                collector.stdin.close()
        with self._lock:
            self._procs[node_id] = proc
        diagnostic_logging.event(LOGGER, logging.INFO, "managed.started", node_id=node_id, pid=proc.pid,
                                 log_path=str(log_path) if log_path else None, collector_pid=collector.pid if collector else None,
                                 command=diagnostic_logging.safe_text(start_cmd))
        log_context = contextvars.copy_context()
        def watch():
            return_code = proc.wait()
            requested = bool(getattr(proc, "_opendelivery_stop_requested", False))
            diagnostic_logging.event(LOGGER, logging.INFO if requested or return_code == 0 else logging.ERROR,
                                     "managed.exited", node_id=node_id, pid=proc.pid, return_code=return_code,
                                     stop_requested=requested, log_path=str(log_path) if log_path else None)
            if collector:
                code = collector.wait()
                if code:
                    diagnostic_logging.event(LOGGER, logging.ERROR, "managed.collector_failed", node_id=node_id, return_code=code)
        threading.Thread(target=lambda: log_context.run(watch), daemon=True, name=f"managed-log-{node_id}").start()

    def _stop_node(self, spec):
        node_id = spec["id"]
        with self._lock:
            proc = self._procs.get(node_id)
        if proc and proc.poll() is None:
            proc._opendelivery_stop_requested = True
            diagnostic_logging.event(LOGGER, logging.INFO, "managed.stop_requested", node_id=node_id, pid=proc.pid)
            try:
                os.killpg(proc.pid, signal.SIGTERM)
                proc.wait(timeout=3.0)
            except Exception as err:
                diagnostic_logging.event(LOGGER, logging.WARNING, "managed.stop_escalated", node_id=node_id, pid=proc.pid, error=str(err))
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except Exception:
                    diagnostic_logging.event(LOGGER, logging.ERROR, "managed.stop_failed", node_id=node_id, pid=proc.pid, exc_info=True)
        if node_id.startswith('navigation_'):
            robot_id = node_id[len('navigation_'):]
            pids = navigation_processes.stop_navigation(robot_id)
            diagnostic_logging.event(LOGGER, logging.INFO, 'managed.navigation_stopped',
                                     node_id=node_id, robot_id=robot_id, matched_pids=pids)
            return
        stop_cmd = (spec.get("stop_cmd") or "").strip()
        if stop_cmd:
            self._run_shell(stop_cmd)

    def _spec_by_id(self, node_id: str):
        for spec in self._managed_nodes:
            if spec["id"] == node_id:
                return spec
        return None

    def list_ros_nodes(self):
        # Reuse the graph of the backend's persistent rclpy bridge. Spawning a
        # ros2 CLI process on every status poll leaks Fast DDS SHM artifacts on
        # Foxy and eventually breaks rosbag topic discovery.
        snapshot = ros_node_store.get_snapshot()
        return snapshot.get("nodes") if isinstance(snapshot.get("nodes"), list) else []

    def status(self):
        managed = [self._node_status(spec) for spec in self._managed_nodes]
        with self._lock:
            last_error = self._last_error
        try:
            discovered = self.list_ros_nodes()
        except Exception:
            discovered = []
        return {
            "managed_nodes": managed,
            # ros2 node list can block due to DDS discovery; keep it best-effort.
            "discovered_nodes": discovered,
            "last_error": last_error,
            "timestamp": time.time(),
        }

    def kill_discovered_node(self, node_name: str):
        name = (node_name or "").strip()
        if not name.startswith("/"):
            raise ValueError("node_name must start with /")
        token = name.lstrip("/")
        if not token:
            raise ValueError("invalid node_name")

        # Best-effort: match by common ROS2 CLI node remap args or node name token.
        patterns = [f"__node:={token}", f"__node:=/{token}", f"/{token}", token]
        pids = []
        seen = set()
        for pat in patterns:
            for pid in self._find_pids(pat):
                if pid in seen:
                    continue
                seen.add(pid)
                pids.append(pid)
        killed = 0
        for pid in pids:
            try:
                os.kill(pid, signal.SIGTERM)
                killed += 1
            except Exception:
                continue
        return {"node_name": name, "matched_pids": pids, "killed_count": killed}

    def control(self, node_id: str, action: str):
        spec = self._spec_by_id(node_id)
        if not spec:
            raise ValueError(f"unknown node_id: {node_id}")
        action = (action or "").strip().lower()
        if action == "stop":
            action = "pause"
        if action not in ("start", "pause", "restart"):
            raise ValueError("action must be start|pause|restart")

        persistent = bool(spec.get("persistent"))
        try:
            if action == "start":
                self._start_node(spec)
            elif action == "pause":
                self._stop_node(spec)
                # 非长期节点：暂停后直接下线（kill 成功后从列表消失）
                if not persistent:
                    with self._lock:
                        self._managed_nodes = [
                            s for s in self._managed_nodes if s.get("id") != node_id
                        ]
                        self._procs.pop(node_id, None)
            else:
                self._stop_node(spec)
                self._start_node(spec)
            with self._lock:
                self._last_error = ""
        except Exception as exc:  # noqa: BLE001
            with self._lock:
                self._last_error = str(exc)
            raise
        return self.status()


def list_floors():
    if not MAP_DIR.exists():
        return []
    floors = []
    for entry in MAP_DIR.iterdir():
        if not entry.is_dir():
            continue
        floor = entry.name
        if (entry / f"{floor}.pgm").exists() and (entry / f"{floor}.yaml").exists():
            floors.append(floor)
    floors.sort()
    return floors


def _list_mapping_floor_labels() -> list:
    try:
        from ros_tf_bridge import _load_robot_specs, list_mapping_robot_ids_from_status_store

        ids = [str(s["id"]) for s in _load_robot_specs()]
        # Mapping floors: follow persisted robot_status store directly.
        # Do not gate by transient live pose list, so robot*_mapping appears immediately.
        mapping_ids = set(list_mapping_robot_ids_from_status_store())
        if mapping_ids:
            ids = [rid for rid in ids if rid in mapping_ids] + [
                rid for rid in sorted(mapping_ids) if rid not in ids
            ]
        else:
            ids = []
        return [f"{rid}_mapping" for rid in ids]
    except Exception:
        return []


def list_floors_for_api() -> list:
    saved = list_floors()
    mapping_labels = _list_mapping_floor_labels()
    seen = set()
    out = []
    for x in mapping_labels + saved:
        if x in seen:
            continue
        seen.add(x)
        out.append(x)
    return out


def _read_pgm_tokens(raw):
    tokens = []
    i = 0
    n = len(raw)
    while i < n and len(tokens) < 4:
        while i < n and raw[i] in b" \t\r\n":
            i += 1
        if i >= n:
            break
        if raw[i] == 35:  # '#'
            while i < n and raw[i] not in b"\r\n":
                i += 1
            continue
        start = i
        while i < n and raw[i] not in b" \t\r\n":
            i += 1
        tokens.append(raw[start:i].decode("ascii"))
    return tokens, i


def parse_pgm(raw):
    tokens, idx = _read_pgm_tokens(raw)
    if len(tokens) != 4:
        raise ValueError("invalid PGM header")

    magic, width_s, height_s, max_val_s = tokens
    width = int(width_s)
    height = int(height_s)
    max_val = int(max_val_s)
    expected_len = width * height

    while idx < len(raw) and raw[idx] in b" \t\r\n":
        idx += 1
    body = raw[idx:]

    if magic == "P2":
        data_tokens = body.decode("ascii").split()
        data = [int(x) for x in data_tokens]
    elif magic == "P5":
        if max_val < 256:
            data = list(body[:expected_len])
        else:
            expected_bytes = expected_len * 2
            raw_body = body[:expected_bytes]
            if len(raw_body) < expected_bytes:
                raise ValueError("PGM binary data incomplete")
            data = [int.from_bytes(raw_body[i : i + 2], "big") for i in range(0, expected_bytes, 2)]
    else:
        raise ValueError("unsupported PGM format")

    if len(data) < expected_len:
        raise ValueError("PGM data incomplete")

    return {"width": width, "height": height, "maxVal": max_val, "data": data[:expected_len]}


_MAP_NAME_VALID = re.compile(r"^[a-zA-Z0-9][a-zA-Z0-9_-]{0,63}$")
# Absolute OccupancyGrid topic, e.g. /robot1/mapping or /nh_119/mapping (nav2 map_saver_cli -t).
_MAP_TOPIC_VALID = re.compile(
    r"^/[A-Za-z0-9][A-Za-z0-9_-]*(?:/[A-Za-z0-9][A-Za-z0-9_-]*)*/mapping$"
)


def _sanitize_map_topic(raw: str) -> str:
    t = (raw or "").strip()
    if not t:
        return ""
    if len(t) > 256 or ".." in t or "//" in t:
        raise ValueError("map_topic invalid or too long")
    if not _MAP_TOPIC_VALID.match(t):
        raise ValueError(
            "map_topic must be an absolute topic ending with /mapping, "
            "e.g. /robot1/mapping (only letters, digits, _ and - in each segment)"
        )
    return t


def _sanitize_map_name(name: str) -> str:
    s = (name or "").strip()
    if not _MAP_NAME_VALID.match(s):
        raise ValueError(
            "map_name must be 1–64 chars: letter/digit start, then [a-zA-Z0-9_-]"
        )
    return s


def _normalize_saved_map_yaml_image(yaml_path: Path) -> None:
    """Rewrite ``image:`` to the PGM basename only (portable; same directory as the yaml)."""
    raw = yaml_path.read_text(encoding="utf-8")
    lines = raw.splitlines()
    new_lines: List[str] = []
    replaced = False
    for line in lines:
        stripped = line.lstrip()
        if stripped.startswith("image:"):
            indent = line[: len(line) - len(stripped)]
            value = stripped[len("image:") :].strip()
            if len(value) >= 2 and value[0] == value[-1] and value[0] in "\"'":
                value = value[1:-1]
            basename = Path(value).name
            new_lines.append(f"{indent}image: {basename}")
            replaced = True
        else:
            new_lines.append(line)
    if replaced:
        text = "\n".join(new_lines)
        if not text.endswith("\n"):
            text += "\n"
        yaml_path.write_text(text, encoding="utf-8")


def read_floor_map(floor):
    safe_floor = Path(floor).name
    if safe_floor != floor:
        raise FileNotFoundError("invalid floor name")
    floor_dir = MAP_DIR / safe_floor
    pgm_path = floor_dir / f"{safe_floor}.pgm"
    yaml_path = floor_dir / f"{safe_floor}.yaml"
    if not pgm_path.exists() or not yaml_path.exists():
        raise FileNotFoundError("map file missing")
    pgm = parse_pgm(pgm_path.read_bytes())
    yaml_text = yaml_path.read_text(encoding="utf-8")
    return pgm, yaml_text


class RobotPoseProvider:
    """Multi-robot snapshot for web display. Each robot has id, name, active_floor, pose."""

    def __init__(self):
        self._lock = threading.Lock()
        self._running = True
        self._thread = None
        self._ros_thread = None
        self._ros_stop_event = None
        self._ros_last_error = ""

        raw = (os.environ.get("ROBOT_POSE_MODE") or "ros2_tf").strip().lower()
        if raw in ("", "default"):
            raw = "ros2_tf"

        # 默认：真数据来自 ROS2 TF。仅当显式 ROBOT_POSE_MODE=mock 时使用假轨迹演示。
        if raw == "mock":
            self._mode = "mock"
            self._pose = {
                "timestamp": time.time(),
                "source": "mock",
                "robots": self._mock_robots_seed(),
            }
            self._thread = threading.Thread(target=self._run, daemon=True)
            self._thread.start()
            return

        if raw in ("none", "empty"):
            self._mode = raw
            self._pose = self._empty_snapshot("empty")
            return

        if raw != "ros2_tf":
            LOGGER.warning("unknown ROBOT_POSE_MODE=%r, using empty robots", raw)
            self._mode = "empty"
            self._pose = self._empty_snapshot("empty")
            return

        self._mode = "ros2_tf"
        self._pose = self._empty_snapshot("ros2_tf")
        self.start_ros_threads()

    @staticmethod
    def _empty_snapshot(source):
        return {
            "timestamp": time.time(),
            "source": source,
            "robots": [],
        }

    @staticmethod
    def _mock_robots_seed():
        return [
            {
                "id": "robot-1",
                "name": "送餐-01",
                "frame_id": "map",
                "active_floor": "nh_102",
                "pose": {"x": 3.0, "y": 3.0, "yaw": 0.0},
                "velocity": {"linear": 0.0, "angular": 0.0},
                "localization": "ok",
                "task_status": "Monitoring",
            },
            {
                "id": "robot-2",
                "name": "送餐-02",
                "frame_id": "map",
                "active_floor": "nh_103",
                "pose": {"x": 4.0, "y": 4.0, "yaw": 0.0},
                "velocity": {"linear": 0.0, "angular": 0.0},
                "localization": "ok",
                "task_status": "Idle",
            },
        ]

    def _apply_ros_update(self, robots, stamp):
        with self._lock:
            self._pose = {
                "timestamp": float(stamp),
                "source": "ros2_tf",
                "robots": json.loads(json.dumps(robots)),
            }

    def _run(self):
        t = 0.0
        while self._running:
            if self._mode == "mock":
                x1 = 3.0 + 1.8 * math.cos(t / 7.0)
                y1 = 3.0 + 1.4 * math.sin(t / 5.0)
                yaw1 = math.atan2(math.cos(t / 5.0), -math.sin(t / 7.0))
                x2 = 5.0 + 1.2 * math.sin(t / 6.0)
                y2 = 5.0 + 1.0 * math.cos(t / 4.0)
                yaw2 = t * 0.15
                with self._lock:
                    self._pose["timestamp"] = time.time()
                    self._pose["source"] = "mock"
                    robots = self._pose["robots"]
                    if len(robots) >= 1:
                        robots[0]["pose"] = {
                            "x": round(x1, 3),
                            "y": round(y1, 3),
                            "yaw": round(yaw1, 3),
                        }
                        robots[0]["velocity"] = {"linear": 0.25, "angular": 0.08}
                    if len(robots) >= 2:
                        robots[1]["pose"] = {
                            "x": round(x2, 3),
                            "y": round(y2, 3),
                            "yaw": round(yaw2, 3),
                        }
                        robots[1]["velocity"] = {"linear": 0.2, "angular": 0.05}
                t += 0.2
            time.sleep(0.2)

    def get_pose(self):
        with self._lock:
            return json.loads(json.dumps(self._pose))

    def get_primary_robot(self):
        """First robot, for legacy /api/robot/status."""
        with self._lock:
            robots = list(self._pose.get("robots") or [])
        if not robots:
            return None
        return json.loads(json.dumps(robots[0]))

    def _set_error(self, msg: str) -> None:
        with self._lock:
            self._ros_last_error = msg

    def _clear_error(self) -> None:
        with self._lock:
            self._ros_last_error = ""

    def _start_ros_bridge_once(self) -> None:
        from ros_tf_bridge import start_ros_tf_thread

        self._ros_stop_event = threading.Event()
        self._ros_thread = start_ros_tf_thread(
            self._apply_ros_update,
            stop_event=self._ros_stop_event,
        )

    def start_ros_threads(self) -> dict:
        if self._mode != "ros2_tf":
            return self.get_ros_threads_status()
        if self._ros_thread and self._ros_thread.is_alive():
            return self.get_ros_threads_status()
        try:
            self._start_ros_bridge_once()
            self._clear_error()
            LOGGER.info("ROS2 TF bridge started")
        except Exception as exc:  # noqa: BLE001
            msg = (
                f"ROS2 TF unavailable ({exc}). "
                "Install/sourced ROS2 + rclpy/tf2, or set ROBOT_POSE_MODE=mock for local demo."
            )
            LOGGER.warning("%s", msg)
            self._set_error(msg)
            with self._lock:
                self._pose = self._empty_snapshot("ros2_unavailable")
        return self.get_ros_threads_status()

    def stop_ros_threads(self) -> dict:
        if self._mode != "ros2_tf":
            return self.get_ros_threads_status()
        try:
            from ros_tf_bridge import request_ros_shutdown
        except Exception:
            request_ros_shutdown = None
        if self._ros_stop_event:
            self._ros_stop_event.set()
        if request_ros_shutdown:
            request_ros_shutdown()
        t = self._ros_thread
        if t and t.is_alive():
            t.join(timeout=3.0)
        self._ros_thread = None
        self._ros_stop_event = None
        return self.get_ros_threads_status()

    def restart_ros_threads(self) -> dict:
        self.stop_ros_threads()
        return self.start_ros_threads()

    def get_ros_threads_status(self) -> dict:
        t = self._ros_thread
        running = bool(t and t.is_alive())
        with self._lock:
            err = self._ros_last_error
        return {
            "mode": self._mode,
            "threads": [
                {
                    "name": "ros_tf_bridge",
                    "running": running,
                    "managed": self._mode == "ros2_tf",
                    "note": "TF + /<robot_id>/mapping (OccupancyGrid) subscriber thread",
                }
            ],
            "last_error": err,
            "timestamp": time.time(),
        }


POSE_PROVIDER = RobotPoseProvider()
ROS_NODE_MANAGER = RosNodeManager(ROOT_DIR)
ROBOT_LIFECYCLE = RobotLifecycleOrchestrator(ROOT_DIR, ROS_NODE_MANAGER)


class SimPresenceState:
    """Backend-owned sim button phase table."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._phase_by_robot = {}
        self._post_offline_until_ms = {}
        self._shutdown_busy = {}
        self._global_starting_robot = ""
        self._starting_at_ms = {}

    def mark_starting(self, rid: str) -> None:
        with self._lock:
            was_starting = self._phase_by_robot.get(rid) == "starting"
            self._phase_by_robot[rid] = "starting"
            self._global_starting_robot = rid
            if not was_starting:
                self._starting_at_ms[rid] = int(time.time() * 1000)
            self._post_offline_until_ms.pop(rid, None)

    def starting_age_sec(self, rid: str):
        with self._lock:
            started = self._starting_at_ms.get(rid)
        if not started:
            return None
        return max(0.0, (time.time() * 1000 - started) / 1000.0)

    def mark_start_failed(self, rid: str) -> None:
        with self._lock:
            self._phase_by_robot[rid] = "idle"
            self._starting_at_ms.pop(rid, None)
            if self._global_starting_robot == rid:
                self._global_starting_robot = ""

    def mark_online_by_status(self, rid: str) -> None:
        with self._lock:
            self._phase_by_robot[rid] = "sim_online"
            if self._global_starting_robot == rid:
                self._global_starting_robot = ""

    def mark_shutdown_busy(self, rid: str, busy: bool) -> None:
        with self._lock:
            self._shutdown_busy[rid] = bool(busy)

    def mark_shutdown_done(self, rid: str) -> None:
        with self._lock:
            self._shutdown_busy[rid] = False
            self._phase_by_robot[rid] = "idle"
            self._post_offline_until_ms[rid] = int(time.time() * 1000) + 4000
            if self._global_starting_robot == rid:
                self._global_starting_robot = ""

    def snapshot(self) -> dict:
        with self._lock:
            return {
                "phase_by_robot": dict(self._phase_by_robot),
                "post_offline_until_ms": dict(self._post_offline_until_ms),
                "shutdown_busy": dict(self._shutdown_busy),
                "global_starting_robot": self._global_starting_robot,
                "now_ms": int(time.time() * 1000),
            }

    def apply_liveness(self, rows: list, managed_by_id=None) -> None:
        managed_by_id = managed_by_id or {}
        with self._lock:
            now_ms = int(time.time() * 1000)
            for rid, until in list(self._post_offline_until_ms.items()):
                if until <= now_ms:
                    self._post_offline_until_ms.pop(rid, None)
            online_by_id = {str(r.get("id")): bool(r.get("online")) for r in rows}
            for rid, online in online_by_id.items():
                if online:
                    self._post_offline_until_ms.pop(rid, None)
                    self._starting_at_ms.pop(rid, None)
                    if self._phase_by_robot.get(rid) == "starting":
                        self._phase_by_robot[rid] = "sim_online"
                        if self._global_starting_robot == rid:
                            self._global_starting_robot = ""
                else:
                    if self._phase_by_robot.get(rid) == "sim_online" and not self._shutdown_busy.get(rid):
                        self._phase_by_robot[rid] = "idle"
                        if self._global_starting_robot == rid:
                            self._global_starting_robot = ""
                    elif self._phase_by_robot.get(rid) == "starting":
                        mn = managed_by_id.get(rid) or {}
                        sim_proc_running = bool(mn.get("running"))
                        started = self._starting_at_ms.get(rid)
                        startup_probe_grace_ms = 5_000
                        stale_ms = 120_000
                        age_ms = now_ms - started if started else 0
                        if started and (
                            age_ms > stale_ms
                            or (age_ms > startup_probe_grace_ms and not sim_proc_running)
                        ):
                            self._phase_by_robot[rid] = "idle"
                            self._starting_at_ms.pop(rid, None)
                            if self._global_starting_robot == rid:
                                self._global_starting_robot = ""


SIM_PRESENCE = SimPresenceState()


SIM_BOOT_GRACE_SEC = 90.0
DDS_RECOVERY_GRACE_SEC = float(
    os.environ.get("OPEN_DELIVERY_DDS_RECOVERY_GRACE_SEC") or 75.0
)
_DDS_RECOVERY_LOCK = threading.Lock()
_DDS_RECOVERY_PENDING = set()


def _backend_is_supervised() -> bool:
    explicit = str(
        os.environ.get("OPEN_DELIVERY_BACKEND_SUPERVISED") or ""
    ).strip().lower()
    if explicit in ("1", "true", "yes"):
        return True
    # Rolling backend restarts can still be handled by an already-running
    # start_web_stack.sh whose environment predates the explicit marker.
    try:
        parent_cmdline = Path(f"/proc/{os.getppid()}/cmdline").read_bytes()
    except OSError:
        return False
    return b"start_web_stack.sh" in parent_cmdline


def _robot_live_online(rid: str) -> bool:
    """True when /<rid>/robot_status is live in the pose bridge or recent in store."""
    for r in POSE_PROVIDER.get_pose().get("robots") or []:
        if not isinstance(r, dict):
            continue
        if str(r.get("id") or "").strip() == rid and r.get("heartbeat_online") is not False:
            return True
    try:
        import ros_robot_status_store

        last = ros_robot_status_store.get_last_status(rid)
        if last and time.time() - float(last.get("updated_at") or 0) < 3.0:
            return True
    except Exception:
        pass
    return False


def _run_startup_heartbeat_recovery_check(rid: str, terminate_fn=None) -> bool:
    """Restart a supervised backend once when its DDS participant is wedged.

    The robot stack is a separate process group and remains running. A fresh
    backend process creates a new DDS participant, which restores discovery and
    heartbeat delivery without restarting Gazebo or the robot stack.
    """
    if not _backend_is_supervised() or _robot_live_online(rid):
        return False

    managed = ROS_NODE_MANAGER.status().get("managed_nodes") or []
    robot_process_running = any(
        str(item.get("id") or "") == rid and bool(item.get("running"))
        for item in managed
        if isinstance(item, dict)
    )
    if not robot_process_running:
        return False

    LOGGER.warning("%s stack is running but heartbeat is missing; restarting supervised backend to rebuild the DDS participant", rid)
    if terminate_fn is None:
        terminate_fn = lambda: os.kill(os.getpid(), signal.SIGTERM)
    terminate_fn()
    return True


def _schedule_startup_heartbeat_recovery(rid: str, grace_sec=None) -> bool:
    """Schedule one recovery check for a user-triggered simulation startup."""
    if not _backend_is_supervised():
        return False
    with _DDS_RECOVERY_LOCK:
        if rid in _DDS_RECOVERY_PENDING:
            return False
        _DDS_RECOVERY_PENDING.add(rid)

    delay = DDS_RECOVERY_GRACE_SEC if grace_sec is None else float(grace_sec)

    def _watch() -> None:
        try:
            time.sleep(max(0.0, delay))
            _run_startup_heartbeat_recovery_check(rid)
        finally:
            with _DDS_RECOVERY_LOCK:
                _DDS_RECOVERY_PENDING.discard(rid)

    threading.Thread(
        target=_watch,
        name=f"dds_recovery_{rid}",
        daemon=True,
    ).start()
    return True


def _build_presence_rows() -> dict:
    try:
        import ros_robot_status_store

        cache_items = ros_robot_status_store.list_all_last_status()
    except Exception:
        cache_items = []
    cache_by_id = {}
    for it in cache_items:
        rid = str((it or {}).get("robot_id") or "").strip()
        if rid:
            cache_by_id[rid] = it

    pose = POSE_PROVIDER.get_pose()
    live = pose.get("robots") if isinstance(pose, dict) else []
    live = live if isinstance(live, list) else []
    live_by_id = {}
    for r in live:
        if not isinstance(r, dict):
            continue
        rid = str(r.get("id") or "").strip()
        if rid:
            live_by_id[rid] = r
    ids = sorted(set(live_by_id.keys()) | set(cache_by_id.keys()))
    rows = []
    for rid in ids:
        lr = live_by_id.get(rid) or {}
        ci = cache_by_id.get(rid) or {}
        online = bool(lr) and (lr.get("heartbeat_online") is not False)
        floor = str(lr.get("active_floor") or ci.get("current_map") or "").strip()
        rows.append(
            {
                "id": rid,
                "name": str(lr.get("name") or lr.get("id") or ci.get("robot_name") or rid),
                "online": online,
                "floor": floor,
                "robot_model": str(lr.get("robot_model") or ci.get("robot_model") or ""),
                "persisted_current_map": str(ci.get("current_map") or "").strip(),
                "current_position": str(lr.get("current_position") or ci.get("current_position") or "unknown;"),
                "persisted_robot_status": str(ci.get("robot_status") or "").strip(),
                "persisted_task_status": str(ci.get("task_status") or "").strip(),
                "live_robot_status": str(lr.get("robot_status") or "").strip(),
                "live_task_status": str(lr.get("task_status") or "").strip(),
                "persisted_is_simulation": bool(ci.get("is_simulation")),
                "live_is_simulation": bool(lr.get("is_simulation")),
                "task_progress": float(
                    lr.get("task_progress") if lr.get("task_progress") is not None
                    else ci.get("task_progress", -1.0)
                ),
            }
        )
    managed = ROS_NODE_MANAGER.status().get("managed_nodes") or []
    managed_by_id = {
        str(m.get("id")): m for m in managed if isinstance(m, dict) and m.get("id")
    }
    SIM_PRESENCE.apply_liveness(rows, managed_by_id)
    st = SIM_PRESENCE.snapshot()
    for r in rows:
        rid = str(r.get("id") or "")
        phase = str(st["phase_by_robot"].get(rid) or "idle")
        shutdown_busy = bool(st["shutdown_busy"].get(rid))
        post_offline_until = int(st["post_offline_until_ms"].get(rid) or 0)
        global_starting = str(st["global_starting_robot"] or "")
        now_ms = int(st["now_ms"])
        label = "仿真上线"
        action = "bringup"
        disabled = False
        title = ""
        extra_class = ""
        is_sim = bool(r.get("persisted_is_simulation") or r.get("live_is_simulation"))
        if phase == "starting":
            label = "仿真上线..."
            action = "pending"
            disabled = True
        elif phase == "sim_online":
            extra_class = "btn-sim-bringup--offline"
            if shutdown_busy:
                label = "仿真离线..."
                action = "pending"
                disabled = True
            else:
                label = "仿真离线"
                action = "shutdown"
        elif (not r.get("online")) and post_offline_until and now_ms < post_offline_until:
            label = "离线"
            action = "pending"
            disabled = True
            extra_class = "btn-sim-bringup--offline"
        elif r.get("online") and is_sim:
            label = "仿真离线"
            action = "shutdown"
            disabled = False
            extra_class = "btn-sim-bringup--offline"
            title = "检测到仿真机器人在线，可直接执行仿真离线"
        elif r.get("online"):
            # 仍显示「仿真上线」会误导用户以为可点；明确为已在线且非仿真栈。
            label = "已在线(非仿真)"
            action = "pending"
            disabled = True
            title = "非仿真机器人已在线；此处仅用于仿真栈上下线"
        elif global_starting and global_starting != rid:
            disabled = True
            title = "另一台机器人正在仿真上线中"
        r["sim_button"] = {
            "phase": phase,
            "label": label,
            "action": action,
            "disabled": disabled,
            "title": title,
            "extra_class": extra_class,
        }
    return {"items": rows, "timestamp": time.time()}


def _lifecycle_get_quick(root_dir: Path, node_name: str, timeout_s: float = 1.0) -> dict:
    ros_distro = (os.environ.get("ROS_DISTRO") or "foxy").strip()
    install_setup = root_dir / "install" / "setup.bash"
    install_src = f'source "{install_setup}"' if install_setup.is_file() else "true"
    cmd = (
        f'set -eo pipefail; source "/opt/ros/{ros_distro}/setup.bash"; '
        f'cd "{root_dir}" && {install_src}; ros2 lifecycle get {shlex.quote(node_name)}'
    )
    proc = subprocess.Popen(
        ["bash", "-lc", cmd],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
        env=os.environ.copy(), start_new_session=True,
    )
    try:
        stdout, stderr = proc.communicate(timeout=timeout_s)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        proc.communicate()
        return {"available": True, "state": "timeout", "raw": "timeout"}
    txt = (stdout or stderr or "").strip()
    # Remove ANSI escape sequences from ros2 CLI output before parsing.
    txt_clean = re.sub(r"\x1B\[[0-9;]*[A-Za-z]", "", txt)
    if proc.returncode != 0:
        return {"available": False, "state": "missing", "raw": txt_clean}
    # ros2 lifecycle get output differs across distros/plugins:
    # - "state: [3] active"
    # - "active [3]"
    m = re.search(r"state:\s*\[\s*(\d+)\s*\]\s*([^\r\n]+)", txt_clean, re.IGNORECASE)
    if m:
        return {"available": True, "state": m.group(2).strip().lower(), "id": int(m.group(1)), "raw": txt_clean}
    m2 = re.search(r"\b([A-Za-z_]+)\s*\[\s*(\d+)\s*\]", txt_clean)
    if m2:
        return {"available": True, "state": m2.group(1).strip().lower(), "id": int(m2.group(2)), "raw": txt_clean}
    return {"available": True, "state": "unknown", "raw": txt_clean}


def _lifecycle_set_quick(root_dir: Path, node_name: str, transition: str, timeout_s: float = 2.0) -> dict:
    t = str(transition or "").strip().lower()
    if t not in ("configure", "activate", "deactivate", "cleanup", "shutdown"):
        raise ValueError("transition must be configure|activate|deactivate|cleanup|shutdown")
    ros_distro = (os.environ.get("ROS_DISTRO") or "foxy").strip()
    install_setup = root_dir / "install" / "setup.bash"
    install_src = f'source "{install_setup}"' if install_setup.is_file() else "true"
    cmd = (
        f'set -eo pipefail; source "/opt/ros/{ros_distro}/setup.bash"; '
        f'cd "{root_dir}" && {install_src}; ros2 lifecycle set {shlex.quote(node_name)} {t}'
    )
    proc = subprocess.run(
        ["bash", "-lc", cmd],
        capture_output=True,
        text=True,
        timeout=timeout_s,
        env=os.environ.copy(),
    )
    raw = (proc.stdout or proc.stderr or "").strip()
    if proc.returncode != 0:
        raise RuntimeError(raw or "lifecycle set failed")
    return {"ok": True, "raw": raw}


def _build_debug_nodes_view() -> dict:
    discovered = ROS_NODE_MANAGER.list_ros_nodes()
    names = sorted({str(n.get("name") or "").strip() for n in discovered if isinstance(n, dict)})
    names = [n for n in names if n]
    
    def _is_lifecycle_candidate(node_name: str) -> bool:
        n = str(node_name or "")
        hints = (
            "/slam/lifecycle_manager",
            "/slam/mapping",
            "/slam/localizing",
            "/heartbeat",
            "/lifecycle_manager_",
            "/bt_navigator",
            "/controller_server",
            "/planner_server",
            "/recoveries_server",
            "/waypoint_follower",
        )
        return any(h in n for h in hints)

    nodes = []
    for nm in names:
        lc_capable = _is_lifecycle_candidate(nm)
        # Lifecycle transitions remain available on demand, but the background
        # table never creates ROS CLI participants just to display a state.
        lc = (
            {"available": True, "state": "unknown", "raw": "persistent-graph"}
            if lc_capable
            else {"available": False, "state": "missing", "raw": "not-lifecycle-candidate"}
        )
        nodes.append(
            {
                "name": nm,
                "running": True,
                "lifecycle": lc,
                "module_lifecycle_manager": nm.endswith("/slam/lifecycle_manager") or nm.endswith("/navigation/lifecycle_manager"),
                "can_kill": True,
                "kill_api": "/api/ros/nodes/discovered/kill",
                "lifecycle_transitions": (
                    ["configure", "activate", "deactivate", "cleanup", "shutdown"]
                    if nm.endswith("/slam/lifecycle_manager") or nm.endswith("/navigation/lifecycle_manager")
                    else []
                ),
            }
        )
    return {
        "nodes": nodes,
        "last_error": "",
        "timestamp": time.time(),
    }


class RosDebugNodesTable:
    """Background-maintained table for ROS debug node cards."""

    def __init__(self, refresh_sec: float = 2.0):
        self._refresh_sec = max(0.5, float(refresh_sec))
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._table = {
            "nodes": [],
            "last_error": "",
            "timestamp": 0.0,
            "table_timestamp": 0.0,
        }
        self.refresh_once()
        self._thread = threading.Thread(target=self._run, daemon=True, name="ros-debug-nodes-table")
        self._thread.start()

    def _run(self) -> None:
        while not self._stop_event.wait(self._refresh_sec):
            self.refresh_once()

    def stop(self) -> None:
        self._stop_event.set()
        t = getattr(self, "_thread", None)
        if t and t.is_alive():
            t.join(timeout=1.0)

    def refresh_once(self) -> None:
        stamp = time.time()
        try:
            data = _build_debug_nodes_view()
            if not isinstance(data, dict):
                raise RuntimeError("invalid debug nodes payload")
            nodes = data.get("nodes") if isinstance(data.get("nodes"), list) else []
            with self._lock:
                prev_nodes = self._table.get("nodes") if isinstance(self._table.get("nodes"), list) else []
            prev_by_name = {}
            for p in prev_nodes:
                if not isinstance(p, dict):
                    continue
                pn = str(p.get("name") or "").strip()
                if pn:
                    prev_by_name[pn] = p
            for node in nodes:
                if isinstance(node, dict):
                    nn = str(node.get("name") or "").strip()
                    lc = node.get("lifecycle") if isinstance(node.get("lifecycle"), dict) else {}
                    if lc.get("state") == "timeout" and nn in prev_by_name:
                        prev_lc = prev_by_name[nn].get("lifecycle")
                        if isinstance(prev_lc, dict):
                            prev_state = str(prev_lc.get("state") or "").strip().lower()
                            if prev_state not in ("", "timeout", "missing", "unknown"):
                                merged = dict(prev_lc)
                                merged["raw"] = "timeout; using previous cached lifecycle state"
                                merged["from_cache"] = True
                                node["lifecycle"] = merged
                    node["table_ts"] = stamp
            table = {
                "nodes": nodes,
                "last_error": str(data.get("last_error") or ""),
                "timestamp": float(data.get("timestamp") or stamp),
                "table_timestamp": stamp,
            }
            with self._lock:
                self._table = table
        except Exception as exc:  # noqa: BLE001
            with self._lock:
                # Preserve last successful rows; only update error + table timestamp.
                self._table["last_error"] = str(exc)
                self._table["table_timestamp"] = stamp

    def snapshot(self) -> dict:
        with self._lock:
            return json.loads(json.dumps(self._table))


ROS_DEBUG_NODES_TABLE = RosDebugNodesTable(
    refresh_sec=float(os.environ.get("ROS_DEBUG_NODES_REFRESH_SEC") or 2.0)
)


def _robot_process_metrics(robot_id: str) -> list:
    """Read-only CPU/memory snapshot for processes associated with one robot."""
    rid = str(robot_id or "").strip()
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,64}", rid):
        return []
    try:
        proc = subprocess.run(
            ["ps", "-eo", "pid=,pcpu=,pmem=,rss=,args="],
            capture_output=True, text=True, timeout=2.0,
        )
    except Exception:
        return []
    markers = (
        f"robot_name:={rid}", f"namespace:={rid}", f"--robot-name {rid}",
        f"sim_bringup.sh {rid}", f"/{rid}/",
    )
    rows = []
    for line in (proc.stdout or "").splitlines():
        parts = line.strip().split(None, 4)
        if len(parts) < 5 or not any(marker in parts[4] for marker in markers):
            continue
        if "/ros2 lifecycle get " in parts[4]:
            continue
        try:
            rows.append({
                "pid": int(parts[0]), "cpu_percent": float(parts[1]),
                "memory_percent": float(parts[2]), "rss_kb": int(parts[3]),
                "command": parts[4],
            })
        except (TypeError, ValueError):
            continue
    rows.sort(key=lambda row: row["cpu_percent"], reverse=True)
    return rows[:32]


def _robot_task_payload(robot_id):
    """Polling path for the graph. Avoid bag scans and process/sensor inspection."""
    import ros_robot_status_store

    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}", robot_id):
        raise ValueError("invalid robot_id")
    status = ros_robot_status_store.get_last_status(robot_id) or {}
    return {"robot_id": robot_id, "status": {"floor": status.get("current_map") or ""},
            "task": ros_task_store.get_status(robot_id)}


def _robot_detail_payload(robot_id: str) -> dict:
    rid = str(robot_id or "").strip()
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,64}", rid):
        raise ValueError("invalid robot_id")
    presence = _build_presence_rows()
    row = next((item for item in presence.get("items", []) if item.get("id") == rid), None)
    pose_snapshot = POSE_PROVIDER.get_pose()
    pose_row = next(
        (item for item in (pose_snapshot.get("robots") or [])
         if str((item or {}).get("id") or "") == rid),
        None,
    )
    table = ROS_DEBUG_NODES_TABLE.snapshot()
    prefix = f"/{rid}/"
    nodes = [
        node for node in (table.get("nodes") or [])
        if str((node or {}).get("name") or "").startswith(prefix)
    ]
    scan_data = get_scan(rid) or {}
    path_data = get_planned_path(rid) or {}
    logs = _list_log_bag_matches(rid, limit_per_robot=12)
    for robot_logs in logs.get("robots", []):
        for bag in robot_logs.get("bags", []):
            bag.pop("topics", None)
    return {
        "robot_id": rid, "status": row or {"id": rid, "online": False},
        "pose": pose_row or {
            "id": rid,
            "localization": "lost",
            "pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
        },
        "sensors": {
            "scan_2d": {
                "available": bool(scan_data),
                "frame_id": str(scan_data.get("frame_id") or ""),
                "coordinates": str(scan_data.get("coordinates") or ""),
                "localized": bool(scan_data.get("localized", False)),
                "point_count": len(scan_data.get("hits") or []),
            },
            "planned_path": {
                "available": bool(path_data),
                "frame_id": str(path_data.get("frame_id") or ""),
                "point_count": len(path_data.get("points") or []),
            },
        },
        "nodes": nodes, "processes": _robot_process_metrics(rid),
        "task": ros_task_store.get_status(rid),
        "logs": logs,
        "settings": _robot_settings_payload(rid),
        "timestamp": time.time(),
    }


def _robot_navigation_nodes_ready(robot_id: str) -> bool:
    rid = robot_settings.validate_robot_id(robot_id)
    expected = {
        f"/{rid}/navigation/controller_server",
        f"/{rid}/navigation/recoveries_server",
        f"/{rid}/navigation/local_costmap/local_costmap",
        f"/{rid}/navigation/global_costmap/global_costmap",
    }
    try:
        nodes = ROS_DEBUG_NODES_TABLE.snapshot().get("nodes") or []
    except Exception:
        return False
    running = {
        str((node or {}).get("name") or "")
        for node in nodes
        if bool((node or {}).get("running"))
    }
    return expected.issubset(running)


def _robot_settings_payload(robot_id: str) -> dict:
    record = ROBOT_SETTINGS.get(robot_id)
    rid = record["robot_id"]
    record["online"] = _robot_live_online(rid)
    record["navigation_ready"] = _robot_navigation_nodes_ready(rid)
    record["persistence"] = {
        "state": "saved" if record["source"] == "saved" else "defaults",
        "scope": "robot",
        "restart_persistent": True,
    }
    return record


def _save_robot_settings(data: dict) -> dict:
    if not isinstance(data, dict):
        raise ValueError("body must be an object")
    rid = robot_settings.validate_robot_id(data.get("robot_id"))
    payload = data.get("settings") if isinstance(data.get("settings"), dict) else data
    ROBOT_SETTINGS.save(rid, payload)
    if not _robot_live_online(rid):
        runtime = {
            "state": "pending_restart",
            "message": "配置已绑定并保存到该机器人；机器人离线，将在下次由本平台启动导航栈时加载",
            "applied": [],
            "errors": [],
        }
    else:
        runtime = robot_settings.apply_runtime(
            rid,
            ROBOT_SETTINGS.get(rid)["settings"],
            lambda command: ROS_NODE_MANAGER._run_shell(command, timeout=6.0),
        )
    ROBOT_SETTINGS.record_apply(rid, runtime)
    result = _robot_settings_payload(rid)
    result["ok"] = True
    result["runtime"] = runtime
    return result


def _navigation_task_command(data: dict) -> dict:
    """Validate a Web map goal and convert it to the root TaskInfo bridge command."""
    if not isinstance(data, dict):
        raise ValueError("body must be an object")
    robot_id = str(data.get("robot_id") or "").strip()
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}", robot_id):
        raise ValueError("invalid robot_id")
    x = float(data.get("x"))
    y = float(data.get("y"))
    yaw = float(data.get("yaw", 0))
    if not all(math.isfinite(value) for value in (x, y, yaw)):
        raise ValueError("x, y and yaw must be finite")
    task_id = str(data.get("task_id") or "").strip()
    if not task_id:
        task_id = f"web_nav_{int(time.time() * 1000)}_{uuid.uuid4().hex[:6]}"
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}", task_id):
        raise ValueError("invalid task_id")
    return {
        "type": "navigation_task",
        "robot_id": robot_id,
        "task_id": task_id,
        "task_name": str(data.get("task_name") or "Web navigation goal"),
        "floor_id": str(data.get("floor_id") or ""),
        "x": x,
        "y": y,
        "yaw": yaw,
    }


def _task_control_command(data: dict) -> dict:
    """Validate a Web task control request for the root TaskCommand bridge."""
    if not isinstance(data, dict):
        raise ValueError("body must be an object")
    robot_id = str(data.get("robot_id") or "").strip()
    task_id = str(data.get("task_id") or "").strip()
    command = str(data.get("command") or "").strip().lower()
    pattern = r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}"
    if not re.fullmatch(pattern, robot_id):
        raise ValueError("invalid robot_id")
    if not re.fullmatch(pattern, task_id):
        raise ValueError("invalid task_id")
    if command not in ("pause", "resume", "terminate"):
        raise ValueError("command must be pause, resume, or terminate")
    return {
        "type": "task_command",
        "robot_id": robot_id,
        "task_id": task_id,
        "command": command,
    }



def _safe_log_bag_path(raw_path: str) -> Path:
    raw = str(raw_path or "").strip()
    if not raw:
        raise ValueError("empty log file path")
    p = Path(raw)
    if not p.is_absolute():
        p = ROOT_DIR / p
    p = p.resolve()
    root = LOG_BAG_DIR.resolve()
    try:
        p.relative_to(root)
    except ValueError as exc:
        raise ValueError("path is outside log_bag") from exc
    return p


def _log_bag_display_path(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(ROOT_DIR.resolve()))
    except ValueError:
        return str(path)


def _terminal_bag_delete_target(raw_path: str) -> Tuple[Path, str, Path]:
    bag_path = _safe_log_bag_path(raw_path)
    relative = bag_path.relative_to(LOG_BAG_DIR.resolve())
    if (
        len(relative.parts) != 4
        or relative.parts[1:3] != ("backup", "bags")
        or not relative.parts[3].endswith("_terminal_bag")
        or bag_path.parent != (LOG_BAG_DIR / relative.parts[0] / "backup" / "bags").resolve()
    ):
        raise ValueError("only indexed xxx_terminal_bag directories can be deleted")
    return bag_path, relative.parts[0], LOG_BAG_DIR / relative.parts[0] / "backup" / "match.json"


def _entry_txt_values(meta: dict) -> List[str]:
    raw = meta.get("txt")
    if raw is None:
        raw = meta.get("txt_paths")
    if raw is None:
        raw = meta.get("text_log")
    if isinstance(raw, str):
        return [raw] if raw.strip() else []
    if isinstance(raw, list):
        return [str(value) for value in raw if str(value or "").strip()]
    return []


def _atomic_write_json(path: Path, payload: dict) -> None:
    temporary = path.with_name(f".{path.name}.{uuid.uuid4().hex}.tmp")
    try:
        with open(temporary, "w", encoding="utf-8") as stream:
            json.dump(payload, stream, ensure_ascii=False, indent=2)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        try:
            temporary.unlink()
        except FileNotFoundError:
            pass


def _indexed_txt_paths() -> set:
    references = set()
    for match_path in LOG_BAG_DIR.glob("*/backup/match.json"):
        try:
            data = json.loads(match_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            continue
        entries = []
        if isinstance(data.get("bags"), dict):
            entries.extend(data["bags"].items())
        if isinstance(data.get("records"), list):
            entries.extend(
                (meta.get("bag"), meta)
                for meta in data["records"]
                if isinstance(meta, dict)
            )
        for raw_bag, meta in entries:
            if not isinstance(meta, dict):
                continue
            try:
                if not _safe_log_bag_path(raw_bag).is_dir():
                    continue
            except ValueError:
                continue
            for raw in _entry_txt_values(meta):
                try:
                    references.add(_safe_log_bag_path(raw))
                except ValueError:
                    continue
    return references


def _txt_is_live_recorder_target(path: Path, robot_name: str) -> bool:
    robot_dir = LOG_BAG_DIR / robot_name
    for link in robot_dir.glob("*_terminal_log.txt"):
        if not link.is_symlink():
            continue
        try:
            if link.resolve() == path:
                return True
        except OSError:
            continue
    return False


def _delete_log_bags(raw_bags: list) -> dict:
    if not isinstance(raw_bags, list) or not raw_bags:
        raise ValueError("bags must be a non-empty array")
    if len(raw_bags) > 10000:
        raise ValueError("at most 10000 bags can be deleted together")

    targets = []
    seen = set()
    for raw in raw_bags:
        bag_path, robot_name, match_path = _terminal_bag_delete_target(str(raw))
        if bag_path in seen:
            continue
        if not bag_path.is_dir():
            raise FileNotFoundError(f"bag does not exist: {raw}")
        targets.append((bag_path, robot_name, match_path))
        seen.add(bag_path)
    robot_names = {item[1] for item in targets}
    if len(robot_names) != 1:
        raise ValueError("all selected bags must belong to the same robot")

    match_path = targets[0][2]
    try:
        data = json.loads(match_path.read_text(encoding="utf-8"))
    except FileNotFoundError as exc:
        raise FileNotFoundError("match.json does not exist") from exc
    if not isinstance(data, dict):
        raise ValueError("match.json must contain a JSON object")

    target_paths = {item[0] for item in targets}
    removed_meta = []
    matched_paths = set()
    raw_index = data.get("bags")
    if isinstance(raw_index, dict):
        kept = {}
        for raw_path, meta in raw_index.items():
            try:
                indexed_path = _safe_log_bag_path(raw_path)
            except ValueError:
                indexed_path = None
            if indexed_path in target_paths:
                matched_paths.add(indexed_path)
                if isinstance(meta, dict):
                    removed_meta.append(meta)
            else:
                kept[raw_path] = meta
        data["bags"] = kept
    records = data.get("records")
    if isinstance(records, list):
        kept_records = []
        for meta in records:
            try:
                indexed_path = _safe_log_bag_path(meta.get("bag")) if isinstance(meta, dict) else None
            except ValueError:
                indexed_path = None
            if indexed_path in target_paths:
                matched_paths.add(indexed_path)
                removed_meta.append(meta)
            else:
                kept_records.append(meta)
        data["records"] = kept_records
    missing_index = target_paths - matched_paths
    if missing_index:
        missing = ", ".join(sorted(path.name for path in missing_index))
        raise ValueError(f"bag is not indexed in match.json: {missing}")

    candidate_txt = set()
    for meta in removed_meta:
        for raw in _entry_txt_values(meta):
            try:
                candidate_txt.add(_safe_log_bag_path(raw))
            except ValueError:
                continue

    staged = []
    try:
        for bag_path, _, _ in targets:
            temporary = bag_path.with_name(f".{bag_path.name}.deleting-{uuid.uuid4().hex}")
            bag_path.rename(temporary)
            staged.append((bag_path, temporary))
    except OSError:
        for original, temporary in reversed(staged):
            if temporary.exists() and not original.exists():
                temporary.rename(original)
        raise
    data["updated_at"] = time.strftime("%Y-%m-%dT%H:%M:%S%z")
    try:
        _atomic_write_json(match_path, data)
    except Exception:
        for original, temporary in reversed(staged):
            if temporary.exists() and not original.exists():
                temporary.rename(original)
        raise

    for _, temporary in staged:
        shutil.rmtree(temporary)

    references = _indexed_txt_paths()
    deleted_txt = []
    kept_txt = []
    robot_name = targets[0][1]
    expected_logs_dir = (LOG_BAG_DIR / robot_name / "backup" / "logs").resolve()
    for txt_path in sorted(candidate_txt):
        if (
            txt_path.parent != expected_logs_dir
            or not txt_path.name.endswith("_terminal_log.txt")
            or txt_path in references
            or _txt_is_live_recorder_target(txt_path, robot_name)
        ):
            kept_txt.append(_log_bag_display_path(txt_path))
            continue
        if txt_path.is_file() or txt_path.is_symlink():
            txt_path.unlink()
            deleted_txt.append(_log_bag_display_path(txt_path))

    return {
        "ok": True,
        "deleted_bags": [_log_bag_display_path(item[0]) for item in targets],
        "deleted_txt": deleted_txt,
        "kept_txt": kept_txt,
    }


def _normalize_log_bag_entry(robot_name: str, bag_path: str, meta: dict) -> dict:
    live = bool(meta.get("live", False))
    deletable = bool(meta.get("deletable", not live))
    downloadable = bool(meta.get("downloadable", not live))
    txt_raw = meta.get("txt")
    if txt_raw is None:
        txt_raw = meta.get("txt_paths")
    if txt_raw is None:
        txt_raw = meta.get("text_log")
    if isinstance(txt_raw, str):
        txt_paths = [txt_raw]
    elif isinstance(txt_raw, list):
        txt_paths = [str(x) for x in txt_raw if str(x or "").strip()]
    else:
        txt_paths = []

    tags_raw = meta.get("tags", [])
    if isinstance(tags_raw, list):
        tags = [str(x) for x in tags_raw if str(x or "").strip()]
    elif str(tags_raw or "").strip():
        tags = [str(tags_raw)]
    else:
        tags = []

    files = [bag_path] + txt_paths
    normalized_files = []
    for fp in files:
        try:
            p = _safe_log_bag_path(fp)
        except ValueError:
            continue
        normalized_files.append(
            {
                "path": _log_bag_display_path(p),
                "kind": "bag" if p.suffix == ".bag" or p.name.endswith("_terminal_bag") else "txt",
                "exists": p.exists(),
                "is_dir": p.is_dir(),
                "downloadable": downloadable,
            }
        )

    return {
        "robot_name": str(meta.get("robot_name") or robot_name),
        "bag": normalized_files[0]["path"] if normalized_files else str(bag_path),
        "txt": [f["path"] for f in normalized_files if f["kind"] == "txt"],
        "tags": tags,
        "started_at": meta.get("started_at"),
        "ended_at": meta.get("ended_at"),
        "bytes": meta.get("bytes"),
        "reason": meta.get("reason"),
        "topics": meta.get("topics") or (meta.get("important_fields") or {}).get("topics") or [],
        "files": normalized_files,
        "live": live,
        "deletable": deletable,
        "downloadable": downloadable,
    }


def _live_log_bag_tags(bag_path: Path) -> List[str]:
    marker = bag_path / ".opendelivery_task_tags"
    try:
        lines = marker.read_text(encoding="utf-8").splitlines()
    except OSError:
        return []
    tags = []
    for line in lines:
        try:
            tag = str(json.loads(line)).strip()
        except (json.JSONDecodeError, TypeError, ValueError):
            tag = line.strip().strip('"')
        if tag and tag not in tags:
            tags.append(tag)
    return tags


def _live_log_bag_started_at(bag_path: Path) -> str:
    match = re.match(r"^(\d{8}T\d{6}[+-]\d{4})", bag_path.name)
    if match:
        try:
            return datetime.strptime(match.group(1), "%Y%m%dT%H%M%S%z").isoformat()
        except ValueError:
            pass
    try:
        modified = bag_path.stat().st_mtime
    except OSError:
        modified = time.time()
    return time.strftime("%Y-%m-%dT%H:%M:%S%z", time.localtime(modified))


def _live_log_bag_size(bag_path: Path) -> int:
    total = 0
    try:
        children = bag_path.rglob("*")
        for child in children:
            try:
                if child.is_file():
                    total += child.stat().st_size
            except OSError:
                continue
    except OSError:
        return total
    return total


def _live_log_bag_entries(robot_name: str) -> list:
    robot_dir = LOG_BAG_DIR / robot_name
    if not robot_dir.is_dir():
        return []
    entries = []
    for bag_path in sorted(robot_dir.glob("*_terminal_bag"), reverse=True):
        if not bag_path.is_dir() or bag_path.parent != robot_dir:
            continue
        display_path = _log_bag_display_path(bag_path)
        entries.append(
            (
                display_path,
                {
                    "robot_name": robot_name,
                    "tags": _live_log_bag_tags(bag_path),
                    "started_at": _live_log_bag_started_at(bag_path),
                    "ended_at": None,
                    "bytes": _live_log_bag_size(bag_path),
                    "reason": "recording",
                    "topics": [],
                    "live": True,
                    "deletable": False,
                    "downloadable": False,
                },
            )
        )
    return entries


def _list_log_bag_matches(
    robot_filter: Optional[str] = None,
    limit_per_robot: Optional[int] = None,
) -> dict:
    wanted = str(robot_filter or "").strip()
    robots = []
    if not LOG_BAG_DIR.is_dir():
        return {"robots": robots, "timestamp": time.time()}
    if wanted:
        robot_names = [wanted]
    else:
        robot_names = sorted(
            {path.parent.parent.name for path in LOG_BAG_DIR.glob("*/backup/match.json")}
            | {
                path.name
                for path in LOG_BAG_DIR.iterdir()
                if path.is_dir() and any(path.glob("*_terminal_bag"))
            }
        )
    for robot_name in robot_names:
        match_path = LOG_BAG_DIR / robot_name / "backup" / "match.json"
        data = {}
        index_error = ""
        if match_path.is_file():
            try:
                with open(match_path, encoding="utf-8") as f:
                    data = json.load(f)
                if not isinstance(data, dict):
                    raise ValueError("match.json must contain a JSON object")
            except Exception as exc:  # noqa: BLE001
                index_error = str(exc)
                data = {}
        raw_entries = _live_log_bag_entries(robot_name)
        raw_bags = data.get("bags")
        if isinstance(raw_bags, dict):
            for bag_path, meta in raw_bags.items():
                try:
                    exists = _safe_log_bag_path(bag_path).is_dir()
                except ValueError:
                    exists = False
                if isinstance(meta, dict) and exists:
                    raw_entries.append((str(bag_path), meta))
        raw_records = data.get("records")
        if isinstance(raw_records, list):
            for item in raw_records:
                try:
                    exists = (
                        _safe_log_bag_path(item.get("bag")).is_dir()
                        if isinstance(item, dict) and item.get("bag")
                        else False
                    )
                except ValueError:
                    exists = False
                if isinstance(item, dict) and item.get("bag") and exists:
                    raw_entries.append((str(item.get("bag")), item))
        raw_entries.sort(
            key=lambda entry: str(
                entry[1].get("ended_at") or entry[1].get("started_at") or ""
            ),
            reverse=True,
        )
        if limit_per_robot is not None:
            raw_entries = raw_entries[:max(0, int(limit_per_robot))]
        bags = [
            _normalize_log_bag_entry(robot_name, bag_path, meta)
            for bag_path, meta in raw_entries
        ]
        robots.append(
            {
                "robot_name": robot_name,
                "match_path": _log_bag_display_path(match_path),
                "updated_at": data.get("updated_at"),
                "no_log": not bags,
                **({"error": index_error} if index_error else {}),
                "bags": bags,
            }
        )
    return {"robots": robots, "timestamp": time.time()}


def _zip_log_bag_arcname(path: Path, *, root: Optional[Path] = None) -> str:
    if root is not None:
        return f"{root.name}/{path.relative_to(root).as_posix()}"
    return path.name


def _zip_log_bag_files(raw_files: list) -> Tuple[bytes, str]:
    if not isinstance(raw_files, list) or not raw_files:
        raise ValueError("files must be a non-empty array")
    paths = []
    seen = set()
    for raw in raw_files:
        p = _safe_log_bag_path(str(raw))
        if not p.exists():
            raise ValueError(f"file does not exist: {raw}")
        key = str(p)
        if key not in seen:
            paths.append(p)
            seen.add(key)
    buf = BytesIO()
    with zipfile.ZipFile(buf, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for p in paths:
            if p.is_dir():
                for child in sorted(x for x in p.rglob("*") if x.is_file()):
                    zf.write(child, _zip_log_bag_arcname(child, root=p))
            else:
                zf.write(p, _zip_log_bag_arcname(p))
    return buf.getvalue(), f"openDelivery_logs_{int(time.time())}.zip"


def _extract_log_bag_selection(bag_values: List[str]) -> dict:
    """Keep a multi-bag replay usable when retention removes one selected bag."""
    replays = []
    skipped = []
    for value in bag_values:
        bag_path = _safe_log_bag_path(value)
        relative = bag_path.relative_to(LOG_BAG_DIR.resolve())
        robot_name = relative.parts[0] if relative.parts else ""
        display = _log_bag_display_path(bag_path)
        try:
            if not bag_path.exists():
                raise FileNotFoundError(f"bag 已被清理或不存在: {display}")
            replay = bag_replay.extract_replay(bag_path, robot_name=robot_name)
        except (FileNotFoundError, bag_replay.BagReplayError, OSError) as exc:
            if len(bag_values) == 1:
                if isinstance(exc, OSError) and not isinstance(exc, FileNotFoundError):
                    raise bag_replay.BagReplayError(f"读取 bag 失败: {exc}") from exc
                raise
            skipped.append({"bag": display, "error": str(exc)})
            continue
        replay["bag"] = display
        replays.append(replay)

    if not replays:
        summary = "; ".join(
            f"{Path(row['bag']).name}: {row['error']}" for row in skipped[:3]
        )
        if skipped and all("bag 已被清理或不存在" in row["error"] for row in skipped):
            raise FileNotFoundError(f"所选 bag 均已被清理或不存在: {summary}")
        raise bag_replay.BagReplayError(f"所选 bag 均不可回放: {summary}")

    out = bag_replay.merge_replays(replays)
    out["skipped_bags"] = skipped
    if skipped:
        out["warnings"] = (
            out["warnings"] + [
                f"跳过 {Path(row['bag']).name}: {row['error']}" for row in skipped
            ]
        )[:48]
    return out


class ApiHandler(diagnostic_logging.RequestLoggingMixin, BaseHTTPRequestHandler):
    def _send_json(self, payload, status=200, *, content_length=True):
        self.record_response_error(payload, status)
        raw = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        use_gzip = len(raw) >= 16 * 1024 and "gzip" in self.headers.get("Accept-Encoding", "").lower()
        if use_gzip:
            raw = gzip.compress(raw, compresslevel=5)
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        if urlparse(self.path).path.startswith(("/api/assistant/", "/api/robot/")):
            self.send_header("Cache-Control", "no-store")
        if use_gzip:
            self.send_header("Content-Encoding", "gzip")
            self.send_header("Vary", "Accept-Encoding")
        if content_length:
            self.send_header("Content-Length", str(len(raw)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.end_headers()
        try:
            self.wfile.write(raw)
        except BrokenPipeError:
            # Client disconnected (browser aborted request). Ignore to avoid log spam.
            return

    def _send_bytes(self, payload: bytes, content_type: str, headers=None):
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")
        if headers:
            for name, value in headers.items():
                self.send_header(str(name), str(value))
        self.end_headers()
        try:
            self.wfile.write(payload)
        except (BrokenPipeError, ConnectionResetError):
            return

    def _not_found(self, message):
        self._send_json({"error": message}, status=404)

    def _send_zip(self, payload: bytes, filename: str):
        self.send_response(200)
        self.send_header("Content-Type", "application/zip")
        self.send_header("Content-Length", str(len(payload)))
        self.send_header(
            "Content-Disposition",
            f'attachment; filename="{filename}"',
        )
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        try:
            self.wfile.write(payload)
        except BrokenPipeError:
            return

    def _read_json_body(self):
        length_s = self.headers.get("Content-Length")
        try:
            length = int(length_s) if length_s else 0
        except ValueError:
            self._send_json({"error": "invalid Content-Length"}, 400)
            return None
        body = self.rfile.read(length) if length > 0 else b"{}"
        try:
            data = json.loads(body.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            self._send_json({"error": "invalid JSON body"}, 400)
            return None
        if not isinstance(data, dict):
            self._send_json({"error": "body must be a JSON object"}, 400)
            return None
        diagnostic_logging.update_context(**{key: diagnostic_logging.safe_text(data[key], 128)
            for key in ("robot_id", "node_id", "floor_id", "task_id", "action", "command")
            if isinstance(data.get(key), str)})
        return data

    def do_OPTIONS(self):
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.end_headers()

    def do_POST(self):
        path = urlparse(self.path).path
        if assistant_sessions.handle_request(self, path, "POST"):
            return
        if path == "/api/robot/settings":
            data = self._read_json_body()
            if data is None:
                return
            try:
                self._send_json(_save_robot_settings(data))
            except ValueError as err:
                self._send_json({"error": str(err)}, 400)
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
            return

        if path == "/api/robot/relocalization/record":
            data = self._read_json_body()
            if data is None:
                return
            robot_id = str(data.get("robot_id") or "").strip()
            if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}", robot_id):
                self._send_json({"error": "invalid robot_id"}, 400)
                return
            record_id = str(data.get("record_id") or "").strip()
            if not record_id:
                record_id = f"relocalization_{int(time.time() * 1000)}_{uuid.uuid4().hex[:6]}"
            if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}", record_id):
                self._send_json({"error": "invalid record_id"}, 400)
                return
            name = str(data.get("name") or "").strip()
            if not name:
                name = time.strftime("重定位点 %Y-%m-%d %H:%M:%S")
            if len(name) > 80:
                self._send_json({"error": "name must be at most 80 chars"}, 400)
                return
            try:
                import ros_command_queue as rcq
                result = rcq.enqueue_command_and_wait(
                    {
                        "type": "record_relocalization",
                        "robot_id": robot_id,
                        "record_id": record_id,
                    },
                    timeout=10.0,
                )
                map_name = str(result.get("map_name") or "").strip()
                pose = result.get("pose") or {}
                point = map_assets.add_relocalization_point(
                    MAP_DIR, map_name, record_id, name,
                    float(pose["x"]), float(pose["y"]), float(pose.get("yaw", 0.0)),
                )
            except (ValueError, KeyError, TypeError) as err:
                self._send_json({"error": str(err)}, 400)
                return
            except (RuntimeError, TimeoutError, queue.Full) as err:
                self._send_json({"error": str(err)}, 503)
                return
            except FileNotFoundError as err:
                self._send_json({"error": str(err)}, 404)
                return
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
                return
            self._send_json({
                "ok": True,
                "robot_id": robot_id,
                "map_name": map_name,
                "record_id": record_id,
                "storage_path": result.get("storage_path"),
                "point": point,
            })
            return
        m_assets = re.match(r"^/api/maps/([^/]+)/assets/(points|raster|semantic)$", path)
        if m_assets:
            floor = unquote(m_assets.group(1)).strip()
            kind = m_assets.group(2)
            data = self._read_json_body()
            if data is None:
                return
            try:
                if kind == "points":
                    points = map_assets.save_points(MAP_DIR, floor, data.get("points"))
                    out = {"ok": True, "floor": floor, "points": points}
                elif kind == "raster":
                    out = map_assets.save_raster(MAP_DIR, floor, data.get("pgm_data"))
                else:
                    out = map_assets.save_semantic(MAP_DIR, floor, data.get("png_data"))
            except FileNotFoundError as err:
                self._send_json({"error": str(err)}, 404)
                return
            except (ValueError, json.JSONDecodeError) as err:
                self._send_json({"error": str(err)}, 400)
                return
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
                return
            self._send_json(out)
            return
        if path == "/api/log_bag/download":
            data = self._read_json_body()
            if data is None:
                return
            try:
                payload, filename = _zip_log_bag_files(data.get("files") or [])
            except ValueError as err:
                self._send_json({"error": str(err)}, 400)
                return
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
                return
            self._send_zip(payload, filename)
            return

        if path == "/api/log_bag/delete":
            data = self._read_json_body()
            if data is None:
                return
            try:
                with _LOG_BAG_DELETE_LOCK:
                    result = _delete_log_bags(data.get("bags"))
            except ValueError as err:
                self._send_json({"error": str(err)}, 400)
                return
            except FileNotFoundError as err:
                self._send_json({"error": str(err)}, 404)
                return
            except OSError as err:
                self._send_json({"error": str(err)}, 500)
                return
            self._send_json(result)
            return

        if path == "/api/log_bag/replay":
            data = self._read_json_body()
            if data is None:
                return
            try:
                requested = data.get("bags")
                if requested is None:
                    requested = [data.get("bag")]
                if not isinstance(requested, list):
                    raise ValueError("bags must be an array")
                bag_values = []
                for value in requested:
                    text = str(value or "").strip()
                    if text and text not in bag_values:
                        bag_values.append(text)
                if not bag_values:
                    raise ValueError("at least one bag is required")
                if len(bag_values) > MAX_LOG_BAG_REPLAY_SELECTION:
                    raise ValueError(
                        f"at most {MAX_LOG_BAG_REPLAY_SELECTION} bags can be replayed together"
                    )

                out = _extract_log_bag_selection(bag_values)
                out["available_maps"] = list_floors()
            except FileNotFoundError as err:
                self._send_json({"error": str(err)}, 404)
                return
            except (ValueError, bag_replay.BagReplayError) as err:
                self._send_json({"error": str(err)}, 400)
                return
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
                return
            self._send_json(out)
            return

        if path == "/api/ros/lifecycle/startup":
            length_s = self.headers.get("Content-Length")
            try:
                length = int(length_s) if length_s else 0
            except ValueError:
                self._send_json({"error": "invalid Content-Length"}, 400)
                return
            body = self.rfile.read(length) if length > 0 else b"{}"
            try:
                data = json.loads(body.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                self._send_json({"error": "invalid JSON body"}, 400)
                return
            if not isinstance(data, dict):
                self._send_json({"error": "body must be a JSON object"}, 400)
                return
            robot_id = str(data.get("robot_id") or "").strip()
            sim_mode = str(data.get("sim_mode") or "sim").strip() or "sim"
            if not robot_id:
                self._send_json({"error": "robot_id is required"}, 400)
                return
            boot_age = SIM_PRESENCE.starting_age_sec(robot_id)
            SIM_PRESENCE.mark_starting(robot_id)
            try:
                out = ROBOT_LIFECYCLE.startup_selected_robot(
                    robot_id,
                    sim_mode=sim_mode,
                    is_online=_robot_live_online,
                    boot_grace_sec=SIM_BOOT_GRACE_SEC,
                    starting_age_sec=boot_age,
                )
            except ValueError as err:
                SIM_PRESENCE.mark_start_failed(robot_id)
                self._send_json({"error": str(err)}, 400)
                return
            except Exception as err:  # noqa: BLE001
                SIM_PRESENCE.mark_start_failed(robot_id)
                self._send_json({"error": str(err)}, 500)
                return
            _schedule_startup_heartbeat_recovery(robot_id)
            self._send_json({"ok": True, **out})
            return

        if path == "/api/ros/lifecycle/startup-cancel":
            length_s = self.headers.get("Content-Length")
            try:
                length = int(length_s) if length_s else 0
            except ValueError:
                self._send_json({"error": "invalid Content-Length"}, 400)
                return
            body = self.rfile.read(length) if length > 0 else b"{}"
            try:
                data = json.loads(body.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                self._send_json({"error": "invalid JSON body"}, 400)
                return
            if not isinstance(data, dict):
                self._send_json({"error": "body must be a JSON object"}, 400)
                return
            robot_id = str(data.get("robot_id") or "").strip()
            if not robot_id:
                self._send_json({"error": "robot_id is required"}, 400)
                return
            SIM_PRESENCE.mark_start_failed(robot_id)
            self._send_json({"ok": True, "robot_id": robot_id})
            return

        if path == "/api/ros/lifecycle/shutdown":
            length_s = self.headers.get("Content-Length")
            try:
                length = int(length_s) if length_s else 0
            except ValueError:
                self._send_json({"error": "invalid Content-Length"}, 400)
                return
            body = self.rfile.read(length) if length > 0 else b"{}"
            try:
                data = json.loads(body.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                self._send_json({"error": "invalid JSON body"}, 400)
                return
            if not isinstance(data, dict):
                self._send_json({"error": "body must be a JSON object"}, 400)
                return
            robot_id = str(data.get("robot_id") or "").strip()
            if not robot_id:
                self._send_json({"error": "robot_id is required"}, 400)
                return
            SIM_PRESENCE.mark_shutdown_busy(robot_id, True)
            try:
                out = ROBOT_LIFECYCLE.shutdown_selected_robot(robot_id)
            except ValueError as err:
                SIM_PRESENCE.mark_shutdown_busy(robot_id, False)
                self._send_json({"error": str(err)}, 400)
                return
            except Exception as err:  # noqa: BLE001
                SIM_PRESENCE.mark_shutdown_busy(robot_id, False)
                self._send_json({"error": str(err)}, 500)
                return
            SIM_PRESENCE.mark_shutdown_done(robot_id)
            self._send_json({"ok": True, **out})
            return

        if path == "/api/ros/lifecycle/transition":
            length_s = self.headers.get("Content-Length")
            try:
                length = int(length_s) if length_s else 0
            except ValueError:
                self._send_json({"error": "invalid Content-Length"}, 400)
                return
            body = self.rfile.read(length) if length > 0 else b"{}"
            try:
                data = json.loads(body.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                self._send_json({"error": "invalid JSON body"}, 400)
                return
            if not isinstance(data, dict):
                self._send_json({"error": "body must be a JSON object"}, 400)
                return
            robot_id = str(data.get("robot_id") or "").strip()
            component = str(data.get("component") or "").strip()
            transition = str(data.get("transition") or "").strip().lower()
            if not robot_id or not component or not transition:
                self._send_json(
                    {"error": "robot_id, component, transition are required"},
                    400,
                )
                return
            try:
                out = ROBOT_LIFECYCLE.transition(robot_id, component, transition)
            except ValueError as err:
                self._send_json({"error": str(err)}, 400)
                return
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
                return
            self._send_json({"ok": True, **out})
            return

        if path == "/api/ros/nodes/create":
            length_s = self.headers.get("Content-Length")
            try:
                length = int(length_s) if length_s else 0
            except ValueError:
                self._send_json({"error": "invalid Content-Length"}, 400)
                return
            body = self.rfile.read(length) if length > 0 else b"{}"
            try:
                data = json.loads(body.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                self._send_json({"error": "invalid JSON body"}, 400)
                return
            if not isinstance(data, dict):
                self._send_json({"error": "body must be a JSON object"}, 400)
                return

            node_type = str(data.get("type") or "").strip().lower()

            try:
                if node_type == "fake_pub":
                    robot_name = str(data.get("robot_name") or "").strip()
                    initial_floor = str(
                        data.get("initial_floor") or data.get("current_map") or ""
                    ).strip()
                    if not robot_name or not initial_floor:
                        self._send_json(
                            {"error": "robot_name and initial_floor are required"},
                            400,
                        )
                        return
                    payload = ROS_NODE_MANAGER.create_fake_pub_node_and_start(
                        robot_name, initial_floor
                    )
                elif node_type == "slam_bringup_mapping":
                    slam_rn = str(data.get("robot_name") or "sim_robot").strip()
                    payload = ROS_NODE_MANAGER.create_slam_mapping_node_and_start(slam_rn)
                else:
                    self._send_json(
                        {
                            "error": "unsupported node type (supported: fake_pub, slam_bringup_mapping)"
                        },
                        400,
                    )
                    return
            except ValueError as err:
                self._send_json({"error": str(err)}, 400)
                return
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
                return

            self._send_json({"ok": True, **payload})
            return

        if path == "/api/ros/nodes/control":
            length_s = self.headers.get("Content-Length")
            try:
                length = int(length_s) if length_s else 0
            except ValueError:
                self._send_json({"error": "invalid Content-Length"}, 400)
                return
            body = self.rfile.read(length) if length > 0 else b"{}"
            try:
                data = json.loads(body.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                self._send_json({"error": "invalid JSON body"}, 400)
                return
            if not isinstance(data, dict):
                self._send_json({"error": "body must be a JSON object"}, 400)
                return
            node_id = str(data.get("node_id") or "").strip()
            action = str(data.get("action") or "").strip().lower()
            if not node_id:
                self._send_json({"error": "node_id is required"}, 400)
                return
            if action not in ("start", "pause", "restart", "stop"):
                self._send_json({"error": "action must be start|pause|restart"}, 400)
                return
            try:
                status = ROS_NODE_MANAGER.control(node_id, action)
            except ValueError as err:
                self._send_json({"error": str(err)}, 400)
                return
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
                return
            self._send_json({"ok": True, "node_id": node_id, "action": action, "status": status})
            return

        if path == "/api/ros/nodes/discovered/kill":
            length_s = self.headers.get("Content-Length")
            try:
                length = int(length_s) if length_s else 0
            except ValueError:
                self._send_json({"error": "invalid Content-Length"}, 400)
                return
            body = self.rfile.read(length) if length > 0 else b"{}"
            try:
                data = json.loads(body.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                self._send_json({"error": "invalid JSON body"}, 400)
                return
            if not isinstance(data, dict):
                self._send_json({"error": "body must be a JSON object"}, 400)
                return
            node_name = str(data.get("node_name") or "").strip()
            if not node_name:
                self._send_json({"error": "node_name is required"}, 400)
                return
            try:
                # Known node in backend process: stop ROS TF thread instead of killing backend.
                if node_name == "/open_delivery_web_tf_bridge":
                    thread_status = POSE_PROVIDER.stop_ros_threads()
                    out = {
                        "node_name": node_name,
                        "handled_by": "ros_threads_control",
                        "threads_status": thread_status,
                    }
                # Common fake publisher node in this workspace.
                elif node_name == "/fake_robots_tf":
                    proc = ROS_NODE_MANAGER._run_shell("pkill -f 'python3 fake_pub.py' || true")
                    out = {
                        "node_name": node_name,
                        "handled_by": "pkill_fake_pub",
                        "returncode": proc.returncode,
                    }
                else:
                    out = ROS_NODE_MANAGER.kill_discovered_node(node_name)
            except ValueError as err:
                self._send_json({"error": str(err)}, 400)
                return
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
                return
            self._send_json({"ok": True, **out, "status": ROS_NODE_MANAGER.status()})
            return

        if path == "/api/ros/threads/control":
            length_s = self.headers.get("Content-Length")
            try:
                length = int(length_s) if length_s else 0
            except ValueError:
                self._send_json({"error": "invalid Content-Length"}, 400)
                return
            body = self.rfile.read(length) if length > 0 else b"{}"
            try:
                data = json.loads(body.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                self._send_json({"error": "invalid JSON body"}, 400)
                return
            if not isinstance(data, dict):
                self._send_json({"error": "body must be a JSON object"}, 400)
                return
            action = str(data.get("action") or "").strip().lower()
            if action not in ("start", "stop", "restart"):
                self._send_json({"error": "action must be start|stop|restart"}, 400)
                return
            if action == "start":
                status = POSE_PROVIDER.start_ros_threads()
            elif action == "stop":
                status = POSE_PROVIDER.stop_ros_threads()
            else:
                status = POSE_PROVIDER.restart_ros_threads()
            self._send_json({"ok": True, "action": action, "status": status})
            return

        if path == "/api/ros/debug/nodes/lifecycle_set":
            length_s = self.headers.get("Content-Length")
            try:
                length = int(length_s) if length_s else 0
            except ValueError:
                self._send_json({"error": "invalid Content-Length"}, 400)
                return
            body = self.rfile.read(length) if length > 0 else b"{}"
            try:
                data = json.loads(body.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                self._send_json({"error": "invalid JSON body"}, 400)
                return
            if not isinstance(data, dict):
                self._send_json({"error": "body must be a JSON object"}, 400)
                return
            node_name = str(data.get("node_name") or "").strip()
            transition = str(data.get("transition") or "").strip().lower()
            if not node_name or not node_name.startswith("/"):
                self._send_json({"error": "node_name (starts with /) is required"}, 400)
                return
            try:
                out = _lifecycle_set_quick(ROOT_DIR, node_name, transition, timeout_s=2.5)
            except ValueError as err:
                self._send_json({"error": str(err)}, 400)
                return
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
                return
            self._send_json({"ok": True, **out})
            return

        if path == "/api/mapping/save":
            length_s = self.headers.get("Content-Length")
            try:
                length = int(length_s) if length_s else 0
            except ValueError:
                self._send_json({"error": "invalid Content-Length"}, 400)
                return
            body = self.rfile.read(length) if length > 0 else b"{}"
            try:
                data = json.loads(body.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                self._send_json({"error": "invalid JSON body"}, 400)
                return
            if not isinstance(data, dict):
                self._send_json({"error": "body must be a JSON object"}, 400)
                return
            raw_name = data.get("map_name")
            if raw_name is None or not str(raw_name).strip():
                self._send_json({"error": "map_name is required"}, 400)
                return
            try:
                safe_name = _sanitize_map_name(str(raw_name))
            except ValueError as err:
                self._send_json({"error": str(err)}, 400)
                return
            robot_id = str(data.get("robot_id") or "").strip()
            if robot_id and not re.match(r"^[a-zA-Z0-9][a-zA-Z0-9_-]{0,63}$", robot_id):
                self._send_json({"error": "robot_id must match safe namespace id"}, 400)
                return
            map_topic = ""
            raw_topic = data.get("map_topic")
            if raw_topic is not None and str(raw_topic).strip():
                try:
                    map_topic = _sanitize_map_topic(str(raw_topic))
                except ValueError as err:
                    self._send_json({"error": str(err)}, 400)
                    return
            elif robot_id:
                map_topic = f"/{robot_id}/mapping"
            map_topic_args = f"-t {shlex.quote(map_topic)} " if map_topic else ""
            out_dir = (MAP_DIR / safe_name).resolve()
            prefix = (out_dir / safe_name).resolve()
            try:
                out_dir.mkdir(parents=True, exist_ok=True)
            except OSError as err:
                self._send_json({"error": f"cannot create map dir: {err}"}, 500)
                return
            root = str(ROOT_DIR.resolve())
            out_dir_q = shlex.quote(str(out_dir))
            prefix_q = shlex.quote(str(prefix))
            ros_distro = (os.environ.get("ROS_DISTRO") or "foxy").strip()
            install_setup = Path(root) / "install" / "setup.bash"
            install_src = f'source "{install_setup}"' if install_setup.is_file() else "true"
            bash_cmd = (
                f'set -eo pipefail; '
                f'source "/opt/ros/{ros_distro}/setup.bash"; '
                f'cd {shlex.quote(root)} && {install_src}; '
                f'cd {out_dir_q} && '
                f'ros2 run nav2_map_server map_saver_cli {map_topic_args}-f {prefix_q}'
            )
            try:
                proc = subprocess.run(
                    ["bash", "-lc", bash_cmd],
                    capture_output=True,
                    text=True,
                    timeout=120,
                    env=os.environ.copy(),
                )
            except subprocess.TimeoutExpired:
                self._send_json({"error": "map_saver timed out (120s)"}, 504)
                return
            if proc.returncode != 0:
                err = (proc.stderr or proc.stdout or "").strip() or "map_saver failed"
                self._send_json({"error": err, "code": proc.returncode}, 500)
                return
            yaml_path = Path(f"{prefix}.yaml")
            pgm_path = Path(f"{prefix}.pgm")
            if not yaml_path.is_file() or not pgm_path.is_file():
                self._send_json(
                    {
                        "error": "map_saver finished but .yaml/.pgm not found",
                        "stderr": (proc.stderr or "")[:2000],
                    },
                    500,
                )
                return
            try:
                _normalize_saved_map_yaml_image(yaml_path)
            except OSError as err:
                self._send_json({"error": f"cannot normalize map yaml: {err}"}, 500)
                return
            pose_graph_path = None
            if robot_id:
                pose_graph_base = str(prefix)
                serialize_request = shlex.quote(
                    "{filename: " + json.dumps(pose_graph_base) + "}"
                )
                serialize_cmd = (
                    f'set -eo pipefail; '
                    f'source "/opt/ros/{ros_distro}/setup.bash"; '
                    f'cd {shlex.quote(root)} && {install_src}; '
                    f'timeout 45s ros2 service call /{robot_id}/slam/serialize_map '
                    f'slam_toolbox/srv/SerializePoseGraph {serialize_request}'
                )
                try:
                    serialize_proc = subprocess.run(
                        ["bash", "-lc", serialize_cmd],
                        capture_output=True,
                        text=True,
                        timeout=55,
                        env=os.environ.copy(),
                    )
                except subprocess.TimeoutExpired:
                    self._send_json(
                        {
                            "error": "pose graph serialization timed out",
                            "yaml": str(yaml_path.resolve()),
                            "pgm": str(pgm_path.resolve()),
                        },
                        504,
                    )
                    return
                pose_graph = Path(f"{prefix}.posegraph")
                pose_data = Path(f"{prefix}.data")
                if (
                    serialize_proc.returncode != 0
                    or not pose_graph.is_file()
                    or not pose_data.is_file()
                ):
                    err = (
                        serialize_proc.stderr
                        or serialize_proc.stdout
                        or "slam_toolbox serialize_map failed"
                    ).strip()
                    self._send_json(
                        {
                            "error": err,
                            "code": serialize_proc.returncode,
                            "yaml": str(yaml_path.resolve()),
                            "pgm": str(pgm_path.resolve()),
                        },
                        500,
                    )
                    return
                pose_graph_path = str(pose_graph.resolve())
                pose_graph_data = str(pose_data.resolve())
            else:
                pose_graph_data = None
            self._send_json(
                {
                    "ok": True,
                    "map_name": safe_name,
                    "map_dir": str(out_dir),
                    "yaml": str(yaml_path.resolve()),
                    "pgm": str(pgm_path.resolve()),
                    "pose_graph": pose_graph_path,
                    "pose_graph_data": pose_graph_data,
                    "map_topic": map_topic or "/map",
                }
            )
            return

        if path == "/api/gazebo/set_model_state":
            length_s = self.headers.get("Content-Length")
            try:
                length = int(length_s) if length_s else 0
            except ValueError:
                self._send_json({"error": "invalid Content-Length"}, 400)
                return
            body = self.rfile.read(length) if length > 0 else b"{}"
            try:
                data = json.loads(body.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                self._send_json({"error": "invalid JSON body"}, 400)
                return
            if not isinstance(data, dict):
                self._send_json({"error": "body must be a JSON object"}, 400)
                return
            model_name = str(data.get("model_name") or "").strip()
            reference_frame = str(data.get("reference_frame") or "world").strip() or "world"
            if not model_name:
                self._send_json({"error": "model_name is required"}, 400)
                return
            try:
                x = float(data.get("x"))
                y = float(data.get("y"))
                yaw = float(data.get("yaw", 0.0))
                z = float(data.get("z", 0.05))
            except (TypeError, ValueError):
                self._send_json({"error": "x, y, yaw, z must be numeric"}, 400)
                return
            orientation = None
            ori = data.get("orientation")
            if isinstance(ori, dict):
                try:
                    orientation = (
                        float(ori["x"]),
                        float(ori["y"]),
                        float(ori["z"]),
                        float(ori["w"]),
                    )
                except (KeyError, TypeError, ValueError):
                    self._send_json(
                        {"error": "orientation, if set, must be object with numeric x,y,z,w"},
                        400,
                    )
                    return
            try:
                out = try_publish_topdown_camera_pose(
                    model_name, x, y, z, reference_frame, orientation
                )
                if out is None:
                    out = call_gazebo_set_model_state(
                        ROOT_DIR,
                        model_name,
                        x,
                        y,
                        z,
                        yaw,
                        reference_frame,
                        orientation=orientation,
                    )
            except subprocess.TimeoutExpired:
                self._send_json({"error": "set_model_state timeout"}, 504)
                return
            except RuntimeError as err:
                self._send_json({"error": str(err)}, 500)
                return
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
                return
            body_out = {
                "ok": True,
                "model_name": model_name,
                "x": x,
                "y": y,
                "z": z,
                "yaw": yaw,
                "reference_frame": reference_frame,
                "raw": out.get("output", ""),
            }
            if orientation is not None:
                body_out["orientation"] = {
                    "x": orientation[0],
                    "y": orientation[1],
                    "z": orientation[2],
                    "w": orientation[3],
                }
            self._send_json(body_out)
            return

        if path == "/api/robot/motion/teleop":
            data = self._read_json_body()
            if data is None:
                return
            try:
                import robot_motion_api as rma

                out = rma.set_teleop_velocity(
                    str(data.get("robot_id") or ""),
                    data.get("linear", 0),
                    data.get("angular", 0),
                    active=bool(data.get("active")),
                    confirmed=bool(data.get("confirmed")),
                    session_id=str(data.get("session_id") or ""),
                    sequence=int(data.get("sequence", 0)),
                )
            except (ValueError, TypeError) as err:
                self._send_json({"error": str(err)}, 400)
                return
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
                return
            self._send_json(out)
            return

        if path == "/api/robot/motion/velocity":
            data = self._read_json_body()
            if data is None:
                return
            try:
                import robot_motion_api as rma

                out = rma.publish_cmd_vel_timed(
                    str(data.get("robot_id") or ""),
                    data.get("linear", 0),
                    data.get("angular", 0),
                    data.get("seconds", 1),
                    confirmed=bool(data.get("confirmed")),
                )
            except ValueError as err:
                self._send_json({"error": str(err)}, 400)
                return
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
                return
            self._send_json(out)
            return

        if path == "/api/robot/motion/goto":
            data = self._read_json_body()
            if data is None:
                return
            try:
                import ros_command_queue as rcq

                command = _navigation_task_command(data)
                rcq.enqueue_command(command)
                out = {
                    "ok": True,
                    "accepted": True,
                    "robot_id": command["robot_id"],
                    "task_id": command["task_id"],
                }
            except (ValueError, TypeError) as err:
                self._send_json({"error": str(err)}, 400)
                return
            except (RuntimeError, queue.Full) as err:
                self._send_json({"error": str(err)}, 503)
                return
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
                return
            self._send_json(out)
            return

        if path == "/api/robot/waypoints/record":
            data = self._read_json_body()
            if data is None:
                return
            try:
                import robot_motion_api as rma

                out = rma.record_waypoint(
                    str(data.get("robot_id") or ""),
                    str(data.get("name") or ""),
                    data.get("x"),
                    data.get("y"),
                    data.get("yaw", 0),
                )
            except ValueError as err:
                self._send_json({"error": str(err)}, 400)
                return
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
                return
            self._send_json(out)
            return

        if path == "/api/robot/waypoints/goto":
            data = self._read_json_body()
            if data is None:
                return
            try:
                import robot_motion_api as rma

                out = rma.goto_waypoint(
                    str(data.get("robot_id") or ""),
                    str(data.get("name") or ""),
                )
            except ValueError as err:
                self._send_json({"error": str(err)}, 400)
                return
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
                return
            self._send_json(out)
            return

        if path == "/api/ros/read-only":
            data = self._read_json_body()
            if data is None:
                return
            cmd = str(data.get("cmd") or "").strip()
            if not cmd:
                self._send_json({"error": "cmd is required"}, 400)
                return
            try:
                import robot_motion_api as rma

                out = rma.ros2_read_only(cmd, timeout=float(data.get("timeout", 15)))
            except ValueError as err:
                self._send_json({"error": str(err)}, 400)
                return
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
                return
            self._send_json(out)
            return

        if path != "/api/robot/command":
            self._not_found("endpoint not found")
            return

        length_s = self.headers.get("Content-Length")
        try:
            length = int(length_s) if length_s else 0
        except ValueError:
            self._send_json({"error": "invalid Content-Length"}, 400)
            return
        body = self.rfile.read(length) if length > 0 else b"{}"
        try:
            data = json.loads(body.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            self._send_json({"error": "invalid JSON body"}, 400)
            return

        if not isinstance(data, dict):
            self._send_json({"error": "body must be a JSON object"}, 400)
            return

        ctype = str(data.get("type") or "").strip()
        robot_id = str(data.get("robot_id") or "").strip()
        if not robot_id:
            self._send_json({"error": "robot_id is required"}, 400)
            return

        map_name = data.get("map_name")
        if map_name is not None:
            map_name = str(map_name).strip()
        x = data.get("x")
        y = data.get("y")
        yaw = data.get("yaw")

        if ctype == "task_command":
            try:
                cmd = _task_control_command(data)
            except ValueError as err:
                self._send_json({"error": str(err)}, 400)
                return
        elif ctype == "localize_nav_command":
            set_initial_pose = bool(data.get("set_initial_pose"))
            if not map_name and not set_initial_pose:
                self._send_json(
                    {"error": "map_name and/or set_initial_pose is required"},
                    400,
                )
                return
            xf = yf = yawf = 0.0
            if set_initial_pose:
                try:
                    xf = float(x)
                    yf = float(y)
                    yawf = float(yaw if yaw is not None else 0.0)
                except (TypeError, ValueError):
                    self._send_json(
                        {"error": "x, y and yaw (number, rad) are required when set_initial_pose is true"},
                        400,
                    )
                    return
            cmd = {
                "type": "localize_nav_command",
                "robot_id": robot_id,
                "map_name": map_name or "",
                "set_initial_pose": set_initial_pose,
                "x": xf,
                "y": yf,
                "yaw": yawf,
            }
        else:
            mode = str(data.get("mode") or "").strip()
            if mode not in ("map_only", "pose_only", "both"):
                self._send_json(
                    {
                        "error": "use type localize_nav_command (see LocalizeNavCommand.msg) "
                        "or legacy mode map_only / pose_only / both"
                    },
                    400,
                )
                return

            if mode in ("map_only", "both"):
                if not map_name:
                    self._send_json({"error": "map_name is required for this mode"}, 400)
                    return
            if mode in ("pose_only", "both"):
                try:
                    xf = float(x)
                    yf = float(y)
                    yawf = float(yaw if yaw is not None else 0.0)
                except (TypeError, ValueError):
                    self._send_json(
                        {"error": "x, y and yaw (number, rad) are required for pose"},
                        400,
                    )
                    return
            else:
                xf = yf = yawf = 0.0

            cmd = {"mode": mode, "robot_id": robot_id}
            if mode in ("map_only", "both"):
                cmd["map_name"] = map_name
            if mode in ("pose_only", "both"):
                cmd["x"] = xf
                cmd["y"] = yf
                cmd["yaw"] = yawf

        try:
            import ros_command_queue as rcq
        except ImportError:
            self._send_json({"error": "ros_command_queue not available"}, 500)
            return

        try:
            rcq.enqueue_command(cmd)
        except RuntimeError as exc:
            self._send_json({"error": str(exc)}, 503)
        except queue.Full:
            self._send_json({"error": "command queue full"}, 503)
        else:
            self._send_json({"ok": True})

    def do_GET(self):
        path = urlparse(self.path).path
        if assistant_sessions.handle_request(self, path, "GET"):
            return
        if path == "/api/log_bag/text":
            try:
                q = parse_qs(urlparse(self.path).query)
                result = log_files.read_log(ROOT_DIR, (q.get("path") or [""])[0])
                self._send_json(result)
            except FileNotFoundError as err:
                self._send_json({"error": str(err)}, 404)
            except ValueError as err:
                self._send_json({"error": str(err)}, 400)
            except OSError:
                self._send_json({"error": "cannot read recording log"}, 500)
            return
        if path == "/api/robot/settings":
            q = parse_qs(urlparse(self.path).query)
            robot_id = (q.get("robot_id") or [""])[0].strip()
            try:
                self._send_json(_robot_settings_payload(robot_id))
            except ValueError as err:
                self._send_json({"error": str(err)}, 400)
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
            return

        m_assistant_job = re.match(r"^/api/assistant/jobs/([a-f0-9]{32})$", path)
        if m_assistant_job:
            user = assistant_sessions.authenticated_user(self.headers, self.client_address[0])
            job = openclaw_chat.get_action_job(m_assistant_job.group(1), user=user)
            if job is None:
                self._send_json({"error": "assistant job not found"}, 404)
            else:
                self._send_json(job)
            return
        m_assets = re.match(r"^/api/maps/([^/]+)/assets$", path)
        if m_assets:
            floor = unquote(m_assets.group(1)).strip()
            try:
                self._send_json(map_assets.load_assets(MAP_DIR, floor))
            except FileNotFoundError as err:
                self._send_json({"error": str(err)}, 404)
            except (ValueError, json.JSONDecodeError) as err:
                self._send_json({"error": str(err)}, 400)
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
            return
        if path == "/api/web/bootstrap":
            try:
                self._send_json(
                    {
                        "floors": list_floors_for_api(),
                        "robot_status_cache": _build_presence_rows(),
                        "pose": POSE_PROVIDER.get_pose(),
                        "log_bag": _list_log_bag_matches(),
                        "timestamp": time.time(),
                    }
                )
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
            return

        if path == "/api/log_bag/matches":
            try:
                q = parse_qs(urlparse(self.path).query)
                robot_name = (q.get("robot_name") or [""])[0].strip()
                self._send_json(_list_log_bag_matches(robot_name or None))
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
            return

        if path == "/api/ros/lifecycle/status":
            q = parse_qs(urlparse(self.path).query)
            robot_id = (q.get("robot_id") or [""])[0].strip()
            try:
                out = ROBOT_LIFECYCLE.status(robot_id or None)
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
                return
            self._send_json(out)
            return

        if path == "/api/ros/debug/nodes":
            try:
                out = ROS_DEBUG_NODES_TABLE.snapshot()
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
                return
            self._send_json(out)
            return

        if path == "/api/ros/nodes/status":
            self._send_json(ROS_NODE_MANAGER.status())
            return

        if path == "/api/ros/threads/status":
            self._send_json(POSE_PROVIDER.get_ros_threads_status())
            return

        if path == "/api/locations":
            loc_path = Path(__file__).resolve().parent / "locations.json"
            try:
                raw = json.loads(loc_path.read_text(encoding="utf-8"))
                locations = [
                    {"id": k, "label": str(v.get("label") or k),
                     "x": float(v.get("x", 0.0)), "y": float(v.get("y", 0.0)),
                     "yaw": float(v.get("yaw", 0.0))}
                    for k, v in raw.items()
                    if isinstance(v, dict)
                ]
            except Exception:
                locations = []
            self._send_json({"locations": locations})
            return

        if path == "/api/floors":
            self._send_json({"floors": list_floors_for_api()})
            return

        if path == "/api/mapping/live":
            try:
                from ros_map_store import get_snapshot
            except ImportError:
                self._send_json({"available": False, "reason": "ros_map_store missing"}, 200)
                return
            q = parse_qs(urlparse(self.path).query)
            robot_id = (q.get("robot_id") or [None])[0]
            robot_id = (robot_id or "").strip()
            if not robot_id:
                self._send_json(
                    {"available": False, "reason": "robot_id query required"},
                    200,
                )
                return
            snap = get_snapshot(robot_id)
            if not snap:
                self._send_json(
                    {
                        "available": False,
                        "reason": (
                            f"no data on /{robot_id}/mapping yet "
                            "(publish OccupancyGrid there; ROS TF bridge must run)"
                        ),
                    },
                    200,
                )
                return
            pix = snap["pixels"]
            self._send_json(
                {
                    "available": True,
                    "robot_id": snap.get("robot_id") or robot_id,
                    "width": snap["width"],
                    "height": snap["height"],
                    "resolution": snap["resolution"],
                    "origin": snap["origin"],
                    "origin_yaw": snap["origin_yaw"],
                    "stamp_sec": snap["stamp_sec"],
                    "stamp_nanosec": snap["stamp_nanosec"],
                    "frame_id": snap["frame_id"],
                    "encoding": "base64",
                    "data_b64": base64.b64encode(pix).decode("ascii"),
                },
                content_length=False,
            )
            return

        if path.startswith("/api/maps/"):
            floor = unquote(path[len("/api/maps/") :]).strip()
            if not floor:
                self._not_found("floor is required")
                return
            try:
                pgm, yaml_text = read_floor_map(floor)
            except FileNotFoundError:
                self._not_found(f"floor not found: {floor}")
                return
            except ValueError as err:
                self._send_json({"error": f"invalid map format: {err}"}, status=500)
                return
            self._send_json({"floor": floor, "pgm": pgm, "yaml": yaml_text})
            return

        if path == "/api/robot/pose":
            self._send_json(POSE_PROVIDER.get_pose())
            return

        if path == "/api/gazebo/topdown/state":
            snap = get_gazebo_models()
            if not snap:
                self._send_json(
                    {"available": False, "reason": "no /gazebo/model_states data yet"},
                    200,
                )
                return
            self._send_json(snap, 200)
            return

        if path == "/api/gazebo/top_camera/status":
            self._send_json(get_topdown_image_status(), 200)
            return

        if path == "/api/gazebo/top_camera.jpg":
            snap = get_topdown_jpeg()
            if not snap:
                self._send_json(
                    {"available": False, "reason": "no topdown JPEG frame yet"},
                    404,
                )
                return
            jpeg, meta = snap
            headers = {
                "X-Frame-Seq": meta.get("frame_seq", ""),
                "X-Frame-Age-Sec": meta.get("age_received_sec", ""),
            }
            self._send_bytes(jpeg, "image/jpeg", headers)
            return

        if path == "/api/gazebo/top_camera":
            frame = get_topdown_image()
            if not frame:
                self._send_json(
                    {"available": False, "reason": "no topdown camera frame yet"},
                    200,
                )
                return
            rgb = frame.pop("rgb_bytes", b"")
            frame.pop("jpeg_bytes", None)
            if not rgb:
                self._send_json(
                    {"available": False, "reason": "no raw RGB frame yet"}, 200
                )
                return
            frame["encoding"] = "rgb8"
            frame["data_b64"] = base64.b64encode(rgb).decode("ascii")
            self._send_json(augment_topdown_for_api(frame), 200)
            return

        m_detail = re.match(r"^/api/robot/([^/]+)/(detail|task)$", path)
        if m_detail:
            rid = unquote(m_detail.group(1))
            try:
                self._send_json(_robot_task_payload(rid) if m_detail.group(2) == "task" else _robot_detail_payload(rid))
            except ValueError as err:
                self._send_json({"error": str(err)}, 400)
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
            return

        m_scan = re.match(r"^/api/robot/([^/]+)/scan_2d$", path)
        if m_scan:
            rid = unquote(m_scan.group(1))
            data = get_scan(rid)
            if not data:
                self._send_json(
                    {"available": False, "reason": "no scan data", "robot_id": rid}, 200
                )
            else:
                clean = {k: v for k, v in data.items() if not str(k).startswith("_")}
                self._send_json(clean)
            return

        m_path = re.match(r"^/api/robot/([^/]+)/planned_path$", path)
        if m_path:
            rid = unquote(m_path.group(1))
            data = get_planned_path(rid)
            if not data:
                self._send_json(
                    {"available": False, "reason": "no path data", "robot_id": rid}, 200
                )
            else:
                clean = {k: v for k, v in data.items() if not str(k).startswith("_")}
                self._send_json(clean)
            return

        if path == "/api/robot/status":
            snap = POSE_PROVIDER.get_pose()
            primary = POSE_PROVIDER.get_primary_robot()
            if primary:
                self._send_json(
                    {
                        "online": True,
                        "timestamp": snap["timestamp"],
                        "localization": primary.get("localization"),
                        "task_status": primary.get("task_status"),
                        "task_progress": primary.get("task_progress", -1.0),
                        "active_floor": primary.get("active_floor"),
                        "robot_id": primary.get("id"),
                        "robot_name": primary.get("name"),
                        "source": snap.get("source"),
                    }
                )
            else:
                self._send_json(
                    {
                        "online": False,
                        "timestamp": snap["timestamp"],
                        "source": snap.get("source"),
                    }
                )
            return

        if path == "/api/robot/status/cache":
            self._send_json(_build_presence_rows())
            return

        if path == "/api/robot/waypoints":
            q = parse_qs(urlparse(self.path).query)
            robot_id = (q.get("robot_id") or [""])[0].strip()
            if not robot_id:
                self._send_json({"error": "robot_id query required"}, 400)
                return
            try:
                import robot_motion_api as rma

                self._send_json(rma.list_waypoints(robot_id))
            except Exception as err:  # noqa: BLE001
                self._send_json({"error": str(err)}, 500)
            return

        if path == "/api/robot/scan/stream":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream; charset=utf-8")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            try:
                while True:
                    now = time.time()
                    scans = {}
                    for rid, data in get_scans().items():
                        received_at = float(data.pop("_cached_at", 0.0) or 0.0)
                        age_sec = max(0.0, now - received_at) if received_at else None
                        if age_sec is None or age_sec > 1.0:
                            scans[rid] = {
                                "available": False,
                                "reason": "stale scan",
                                "received_at": received_at,
                                "age_sec": age_sec,
                            }
                            continue
                        data["available"] = True
                        data["received_at"] = received_at
                        data["age_sec"] = round(age_sec, 3)
                        scans[rid] = data
                    payload = json.dumps(
                        {"timestamp": now, "scans": scans}, ensure_ascii=False
                    )
                    self.wfile.write(f"data: {payload}\n\n".encode("utf-8"))
                    self.wfile.flush()
                    time.sleep(0.1)
            except (BrokenPipeError, ConnectionResetError):
                return

        if path == "/api/robot/pose/stream":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream; charset=utf-8")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            try:
                while True:
                    payload = json.dumps(POSE_PROVIDER.get_pose(), ensure_ascii=False)
                    self.wfile.write(f"data: {payload}\n\n".encode("utf-8"))
                    self.wfile.flush()
                    time.sleep(0.1)
            except (BrokenPipeError, ConnectionResetError):
                return

        self._not_found("endpoint not found")

    def log_message(self, format, *args):
        # keep terminal output concise
        return


def main():
    diagnostic_logging.configure(_BACKEND_DIR / "logs")
    host = os.environ.get("MAP_API_HOST", "0.0.0.0")
    port = int(os.environ.get("MAP_API_PORT", "8001"))
    server = ThreadingHTTPServer((host, port), ApiHandler)
    assistant_jobs.start_worker(server.server_port)
    def _shutdown_signal(_signum, _frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, _shutdown_signal)
    signal.signal(signal.SIGINT, _shutdown_signal)
    diagnostic_logging.event(LOGGER, logging.INFO, "server.started", host=host, port=port,
                             pid=os.getpid(), log_dir=str(_BACKEND_DIR / "logs"))
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        diagnostic_logging.event(LOGGER, logging.INFO, "server.stopping", pid=os.getpid())
        try:
            import robot_motion_api as rma
            rma.stop_all_teleop()
        finally:
            server.server_close()


if __name__ == "__main__":
    main()
