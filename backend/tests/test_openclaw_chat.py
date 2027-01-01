import json
import os
import sys
import unittest
from pathlib import Path
from unittest import mock

BACKEND = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BACKEND))
import openclaw_chat  # noqa: E402


@mock.patch.dict("os.environ", {"OPEN_DELIVERY_PLANNER": "legacy"})
class OpenClawChatTest(unittest.TestCase):
    def test_rejects_invalid_input(self):
        with self.assertRaises(ValueError):
            openclaw_chat.run_chat("", "opendelivery-valid", {})
        with self.assertRaises(ValueError):
            openclaw_chat.run_chat("hello", "bad id", {})

    @mock.patch.object(openclaw_chat, "_load_map_point_catalog", return_value=[
        {"floor_id": "test_101", "id": "pickup_front", "name": "前台取货点", "type": "custom"},
    ])
    @mock.patch.object(openclaw_chat.shutil, "which", return_value="/usr/bin/openclaw")
    @mock.patch.object(openclaw_chat.subprocess, "run")
    def test_invokes_cli_without_shell_and_extracts_reply(self, run, _which, _catalog):
        run.return_value = mock.Mock(
            returncode=0,
            stdout=json.dumps({"result": {"payloads": [{"text": "robot1 在线"}]}}),
            stderr="",
        )
        result = openclaw_chat.run_chat("检查 robot1", "opendelivery-12345678", {"view": "monitor"})
        self.assertEqual(result["reply"], "robot1 在线")
        command = run.call_args.args[0]
        self.assertEqual(command[:2], ["/usr/bin/openclaw", "agent"])
        self.assertIn("main", command)
        self.assertNotIn("--session-id", command)
        self.assertNotIn("--model", command)
        self.assertEqual(command[command.index("--thinking") + 1], "low")
        self.assertNotIn("shell", run.call_args.kwargs)
        self.assertIn("startup_sim", command[-1])
        self.assertIn("开始任务", command[-1])
        self.assertIn("The backend validates and executes actions", command[-1])
        self.assertIn("前台取货点", command[-1])

    @mock.patch.object(openclaw_chat, "_load_robot_context", return_value={"available": False})
    @mock.patch.object(openclaw_chat, "_load_map_point_catalog")
    @mock.patch.object(openclaw_chat.shutil, "which", return_value="/usr/bin/openclaw")
    @mock.patch.object(openclaw_chat.subprocess, "run")
    def test_large_map_catalog_remains_complete_and_browser_facts_are_filtered(self, run, which, catalog, robots):
        points = [{"floor_id": "test_101", "id": "point_" + str(i), "name": "候选点位" * 20, "type": "custom"}
                  for i in range(100)]
        catalog.return_value = points
        run.return_value = mock.Mock(returncode=0, stdout='{"reply":"ok","decision":"chat","actions":[]}', stderr="")
        openclaw_chat.run_chat("Explain the map without executing.", "opendelivery-12345678", {
            "robot_id": "robot1", "view": "monitor", "floor": "test_101",
            "page_url": "https://example.com/private?token=secret", "online_robots": ["untrusted-online"],
        })
        prompt = run.call_args.args[0][-1]
        raw_catalog = prompt.split("Map points: ", 1)[1].split("\nBrowser: ", 1)[0]
        self.assertEqual(json.loads(raw_catalog), points)
        self.assertIn("robot1", prompt)
        self.assertNotIn("token=secret", prompt)
        self.assertNotIn("untrusted-online", prompt)

    @mock.patch.object(openclaw_chat.shutil, "which", return_value="/usr/bin/openclaw")
    @mock.patch.object(openclaw_chat.subprocess, "run")
    def test_surfaces_gateway_failure(self, run, _which):
        run.return_value = mock.Mock(returncode=1, stdout="", stderr="gateway unavailable")
        with self.assertRaisesRegex(RuntimeError, "gateway unavailable"):
            openclaw_chat.run_chat("hello", "opendelivery-12345678", {})

    @mock.patch.object(openclaw_chat, "urlopen")
    def test_executes_ai_startup_through_allowlisted_api(self, urlopen):
        startup = mock.MagicMock()
        startup.__enter__.return_value.read.return_value = b'{"ok": true}'
        status = mock.MagicMock()
        status.__enter__.return_value.read.return_value = b'[{"robot_id":"robot1","online":true,"robot_status":"ready"}]'
        urlopen.side_effect = [startup, status]
        result = openclaw_chat._execute_action(
            {"name": "startup_sim", "arguments": {"robot_id": "robot1"}},
            8001,
        )
        self.assertTrue(result["ok"])
        request = urlopen.call_args_list[0].args[0]
        self.assertEqual(request.full_url, "http://127.0.0.1:8001/api/ros/lifecycle/startup")
        self.assertEqual(result["summary"], "robot1 仿真已上线，状态 ready")

    @mock.patch.object(openclaw_chat.time, "sleep")
    @mock.patch.object(openclaw_chat, "urlopen")
    def test_wait_for_online_accepts_production_items_envelope(self, urlopen, sleep):
        status = mock.MagicMock()
        status.__enter__.return_value.read.return_value = (
            b'{"items":[{"id":"robot1","online":true,"live_robot_status":"ready"}]}'
        )
        urlopen.return_value = status

        result = openclaw_chat._wait_for_robot_online("robot1", 8001, timeout_s=0.1)

        self.assertEqual(result, "ready")
        sleep.assert_not_called()

    @mock.patch.object(openclaw_chat.time, "sleep")
    @mock.patch.object(openclaw_chat, "_read_json")
    @mock.patch.object(openclaw_chat, "urlopen")
    def test_sim_start_waits_for_navigation_subscriber(self, urlopen, read, sleep):
        urlopen.return_value.__enter__.return_value.read.return_value = (
            b'{"items":[{"id":"robot1","online":true,"live_robot_status":"ready","live_is_simulation":true}]}'
        )
        nodes = [{"name": "/robot1/navigation/" + name, "running": True}
                 for name in ("controller_server", "planner_server", "bt_navigator", "task_executor")]
        ready = {"discovered_nodes": nodes}
        read.side_effect = [{"discovered_nodes": nodes[:-1]}, ready, TimeoutError(), ready, ready]
        self.assertEqual(openclaw_chat._wait_for_robot_online("robot1", 8001, timeout_s=1), "ready")
        self.assertEqual(sleep.call_count, 4)

    @mock.patch.object(openclaw_chat, "urlopen")
    def test_stop_terminates_current_task(self, urlopen):
        detail = mock.MagicMock()
        detail.__enter__.return_value.read.return_value = b'{"task":{"task_id":"task_123"}}'
        stopped = mock.MagicMock()
        stopped.__enter__.return_value.read.return_value = b'{"ok":true}'
        urlopen.side_effect = [detail, stopped]
        result = openclaw_chat._execute_action(
            {"name": "stop_task", "arguments": {"robot_id": "robot1"}},
            8001,
        )
        self.assertEqual(result["summary"], "robot1 任务已停止")
        body = json.loads(urlopen.call_args_list[1].args[0].data)
        self.assertEqual(body, {
            "type": "task_command", "robot_id": "robot1",
            "task_id": "task_123", "command": "terminate",
        })

    def test_stop_cannot_target_replacement_navigation(self):
        with mock.patch.object(openclaw_chat, "_robot_task", return_value={"task_id":"navB"}), \
                mock.patch.object(openclaw_chat, "urlopen") as post, self.assertRaises(RuntimeError):
            openclaw_chat._execute_action({"name":"stop_task",
                "arguments":{"robot_id":"robot1","expected_task_id":"navA"}}, 1)
        post.assert_not_called()

    def test_stop_waits_for_terminal_status_of_selected_id(self):
        receipt = mock.MagicMock()
        receipt.__enter__.return_value.read.return_value = b'{"ok":true}'
        task = {"task_id":"navA", "task_status":"Navigating"}
        with mock.patch.object(openclaw_chat, "_robot_task", side_effect=[task,task,dict(task,task_status="Terminated")]) as read, \
                mock.patch.object(openclaw_chat, "urlopen", return_value=receipt) as post, \
                mock.patch.object(openclaw_chat.time, "sleep"):
            result = openclaw_chat._execute_action({"name":"stop_task",
                "arguments":{"robot_id":"robot1","expected_task_id":"navA"}}, 1)
        self.assertTrue(result["ok"])
        self.assertEqual(read.call_count, 3)
        post.assert_called_once()

    @mock.patch.object(openclaw_chat, "urlopen")
    def test_model_selected_exact_map_point_is_dispatched(self, urlopen):
        assets = mock.MagicMock()
        assets.__enter__.return_value.read.return_value = json.dumps({
            "points": [{"id": "pickup_front", "name": "前台取货点", "type": "custom", "x": 2, "y": 6, "yaw": 0}],
        }).encode()
        dispatched = mock.MagicMock()
        dispatched.__enter__.return_value.read.return_value = b'{"ok":true,"accepted":true,"task_id":"task_1"}'
        urlopen.side_effect = [assets, dispatched]
        result = openclaw_chat._execute_action(
            {"name": "navigate_to_point", "arguments": {"robot_id": "robot1", "floor_id": "test_101", "point": "前台取货点"}},
            8001,
        )
        self.assertTrue(result["ok"])
        self.assertEqual(result["task_id"], "task_1")
        body = json.loads(urlopen.call_args_list[1].args[0].data)
        self.assertEqual((body["x"], body["y"], body["floor_id"]), (2, 6, "test_101"))

    @mock.patch.object(openclaw_chat, "_wait_for_navigation_terminal")
    @mock.patch.object(openclaw_chat, "urlopen")
    def test_pickup_and_return_captures_start_pose(self, urlopen, wait):
        def response(payload):
            item = mock.MagicMock()
            item.__enter__.return_value.read.return_value = json.dumps(payload).encode()
            return item
        urlopen.side_effect = [
            response({"points": [{"name": "前台取货点", "type": "custom", "x": 2, "y": 6, "yaw": 0}]}),
            response({"robots": [{"id": "robot1", "active_floor": "test_102", "pose": {"x": 3, "y": 4, "yaw": 1}}]}),
            response({"ok": True, "accepted": True, "task_id": "pickup_1"}),
            response({"ok": True, "accepted": True, "task_id": "return_1"}),
        ]
        result = openclaw_chat._execute_action(
            {"name": "pickup_and_return", "arguments": {"robot_id": "robot1", "floor_id": "test_101", "point": "前台取货点"}},
            8001,
        )
        self.assertTrue(result["ok"])
        outbound = json.loads(urlopen.call_args_list[2].args[0].data)
        returning = json.loads(urlopen.call_args_list[3].args[0].data)
        self.assertEqual(outbound["floor_id"], "test_101")
        self.assertEqual(returning, {"robot_id": "robot1", "x": 3.0, "y": 4.0, "yaw": 1.0, "floor_id": "test_102"})
        self.assertEqual([call.args[1] for call in wait.call_args_list], ["pickup_1", "return_1"])

    @mock.patch.object(openclaw_chat, "_wait_for_navigation_terminal")
    @mock.patch.object(openclaw_chat, "_execute_action")
    def test_job_waits_for_each_navigation_before_next_action(self, execute, wait):
        execute.side_effect = [
            {"name": "navigate_to_point", "ok": True, "summary": "已下发", "task_id": "task_1"},
            {"name": "navigate_to_point", "ok": True, "summary": "已下发", "task_id": "task_2"},
        ]
        actions = [
            {"name": "navigate_to_point", "arguments": {"robot_id": "robot1"}},
            {"name": "navigate_to_point", "arguments": {"robot_id": "robot1"}},
        ]
        with openclaw_chat._JOBS_LOCK:
            openclaw_chat._JOBS["a" * 32] = {"status": "queued", "results": []}
        openclaw_chat._run_action_job("a" * 32, actions, 8001)
        self.assertEqual([call.args[1] for call in wait.call_args_list], ["task_1", "task_2"])
        self.assertEqual(openclaw_chat.get_action_job("a" * 32)["status"], "completed")

    @mock.patch.object(openclaw_chat.Path, "is_file", return_value=True)
    @mock.patch.object(openclaw_chat.shutil, "which", return_value=None)
    @mock.patch.object(openclaw_chat.subprocess, "run")
    def test_falls_back_to_user_npm_bin(self, run, _which, _is_file):
        run.return_value = mock.Mock(returncode=0, stdout='{"reply":"ok"}', stderr="")
        with mock.patch.dict(os.environ, {"OPENCLAW_BIN": ""}, clear=False):
            result = openclaw_chat.run_chat("hello", "opendelivery-12345678", {})
        self.assertEqual(result["reply"], "ok")
        self.assertTrue(run.call_args.args[0][0].endswith("/.npm-global/bin/openclaw"))


if __name__ == "__main__":
    unittest.main()
