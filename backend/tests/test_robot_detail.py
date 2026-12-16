import os
import sys
import unittest
from pathlib import Path
from unittest import mock


BACKEND_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BACKEND_DIR))
os.environ.setdefault("ROBOT_POSE_MODE", "mock")

import server  # noqa: E402
import robot_motion_api  # noqa: E402


class RobotDetailPayloadTest(unittest.TestCase):
    def test_task_poll_does_not_load_full_details(self):
        with mock.patch("ros_robot_status_store.get_last_status", return_value={"current_map": "test_103"}), \
                mock.patch.object(server.ros_task_store, "get_status", return_value={"task_id": "nav1"}), \
                mock.patch.object(server, "_list_log_bag_matches") as logs, \
                mock.patch.object(server, "_robot_process_metrics") as processes:
            data = server._robot_task_payload("robot2")
            self.assertEqual(data["status"]["floor"], "test_103")
            self.assertEqual(data["task"]["task_id"], "nav1")
            logs.assert_not_called()
            processes.assert_not_called()
            with self.assertRaises(ValueError):
                server._robot_task_payload("../unknown")

    def test_rejects_invalid_robot_id(self):
        with self.assertRaises(ValueError):
            server._robot_detail_payload("../robot2")

    def test_lifecycle_probe_kills_process_group_on_timeout(self):
        fake = mock.Mock(pid=4321)
        fake.communicate.side_effect = [server.subprocess.TimeoutExpired("probe", 0.1), ("", "")]
        with mock.patch.object(server.subprocess, "Popen", return_value=fake), \
                mock.patch.object(server.os, "killpg") as killpg:
            result = server._lifecycle_get_quick(server.ROOT_DIR, "/robot2/heartbeat", 0.1)
        self.assertEqual(result["state"], "timeout")
        killpg.assert_called_once_with(4321, server.signal.SIGKILL)

    def test_filters_nodes_to_selected_robot(self):
        table = {
            "nodes": [
                {"name": "/robot2/bt_navigator", "running": True},
                {"name": "/robot20/planner_server", "running": True},
                {"name": "/robot3/controller_server", "running": True},
            ]
        }
        presence = {"items": [{"id": "robot2", "online": True}]}
        with mock.patch.object(server, "_build_presence_rows", return_value=presence), \
                mock.patch.object(server.ROS_DEBUG_NODES_TABLE, "snapshot", return_value=table), \
                mock.patch.object(server, "_robot_process_metrics", return_value=[]), \
                mock.patch.object(server, "_list_log_bag_matches", return_value={"robots": []}), \
                mock.patch.object(server.ros_task_store, "get_status", return_value={
                    "task_id": "web_nav_1", "task_status": "Navigating"
                }):
            payload = server._robot_detail_payload("robot2")
        self.assertEqual([n["name"] for n in payload["nodes"]], ["/robot2/bt_navigator"])
        self.assertTrue(payload["status"]["online"])
        self.assertEqual(payload["task"]["task_id"], "web_nav_1")

    def test_web_goal_is_converted_to_root_navigation_task(self):
        command = server._navigation_task_command({
            "robot_id": "robot2", "x": 1.2, "y": -3.4, "yaw": 0.5, "floor_id": "floor1"
        })
        self.assertEqual(command["type"], "navigation_task")
        self.assertEqual(command["robot_id"], "robot2")
        self.assertEqual(command["floor_id"], "floor1")
        self.assertTrue(command["task_id"].startswith("web_nav_"))

    def test_web_goal_rejects_non_finite_pose(self):
        with self.assertRaisesRegex(ValueError, "finite"):
            server._navigation_task_command({
                "robot_id": "robot2", "x": float("nan"), "y": 0, "yaw": 0
            })

    def test_task_control_command_is_strictly_validated(self):
        command = server._task_control_command({
            "robot_id": "robot2", "task_id": "web_nav_1", "command": "Resume"
        })
        self.assertEqual(command, {
            "type": "task_command",
            "robot_id": "robot2",
            "task_id": "web_nav_1",
            "command": "resume",
        })
        with self.assertRaisesRegex(ValueError, "command must be"):
            server._task_control_command({
                "robot_id": "robot2", "task_id": "web_nav_1", "command": "retry"
            })

    def test_offline_robot_settings_are_saved_for_restart(self):
        store = mock.Mock()
        saved = {
            "robot_id": "robot2",
            "settings": dict(server.robot_settings.DEFAULT_SETTINGS),
            "source": "saved",
            "updated_at": "now",
            "last_apply": None,
        }
        store.get.return_value = saved
        with mock.patch.object(server, "ROBOT_SETTINGS", store), \
                mock.patch.object(server, "_robot_live_online", return_value=False), \
                mock.patch.object(server, "_robot_navigation_nodes_ready", return_value=False):
            result = server._save_robot_settings({
                "robot_id": "robot2",
                "settings": {
                    "max_linear_speed": 0.2,
                    "max_angular_speed": 0.6,
                    "inflation_radius": 0.55,
                },
            })
        self.assertEqual(result["runtime"]["state"], "pending_restart")
        store.save.assert_called_once()
        store.record_apply.assert_called_once()


class MultiRobotNavigationTest(unittest.TestCase):
    def test_each_robot_uses_its_own_lifecycle_and_action_namespace(self):
        with mock.patch.object(
            robot_motion_api, "_ros_run", return_value={"ok": True, "output": "Goal accepted"}
        ) as run:
            robot_motion_api.send_navigate_to_pose("robot2", 1.0, 2.0)
            robot2_command = run.call_args.args[0]
            robot_motion_api.send_navigate_to_pose("robot110", 3.0, 4.0)
            robot110_command = run.call_args.args[0]

        self.assertIn("/robot2/navigation/bt_navigator/get_state", robot2_command)
        self.assertIn("/robot2/navigation/navigate_to_pose", robot2_command)
        self.assertNotIn("/robot110/", robot2_command)
        self.assertIn("/robot110/navigation/bt_navigator/get_state", robot110_command)
        self.assertIn("/robot110/navigation/navigate_to_pose", robot110_command)
        self.assertNotIn("/robot2/", robot110_command)

    def test_action_client_is_destroyed_before_node(self):
        with mock.patch.object(
            robot_motion_api, "_ros_run", return_value={"ok": True, "output": "Goal accepted"}
        ) as run:
            robot_motion_api.send_navigate_to_pose("robot2", 1.0, 2.0)
        command = run.call_args.args[0]
        self.assertLess(command.index("client.destroy()"), command.index("node.destroy_node()"))

    def test_ros_traceback_is_reduced_to_navigation_reason(self):
        traceback = (
            "Traceback (most recent call last):\n"
            "  File \"<string>\", line 25, in <module>\n"
            "RuntimeError: navigation stack for robot110 is not active: unconfigured\n"
            "Exception ignored in: <function ActionClient.__del__>\n"
            "rclpy.handle.InvalidHandle: Tried to use a handle that has been destroyed."
        )
        with mock.patch.object(robot_motion_api, "_ros_run", side_effect=RuntimeError(traceback)):
            with self.assertRaisesRegex(
                RuntimeError,
                r"^navigation stack for robot110 is not active: unconfigured$",
            ):
                robot_motion_api.send_navigate_to_pose("robot110", 1.0, 2.0)


if __name__ == "__main__":
    unittest.main()
