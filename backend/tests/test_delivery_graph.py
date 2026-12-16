"""Run with the graph interpreter. No OpenClaw, live sessions, or ROS required."""

import sys
import tempfile
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import assistant_jobs as jobs
import openclaw_chat as chat
try:
    import delivery_graph as graph
except ModuleNotFoundError as error:
    if error.name != "langgraph":
        raise
    graph = None

META = dict(robot_id="robot1", language="zh", status_text=chat.ZH, decision="execute")
ACTION = {"name": "navigate_to_point", "arguments": {"robot_id": "robot1", "point": "pickup", "floor_id": "F1"}}
ONLINE = dict(id="robot1", online=True, status="ready", task_status="idle")
TARGET = dict(x=1, y=2, yaw=0)
SCOPE = jobs.scope_for(None, "test-guest")


class QueueTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.store = jobs.JobStore(Path(tmp.name) / "jobs.sqlite")
        patch = mock.patch.object(jobs, "STORE", self.store)
        patch.start()
        self.addCleanup(patch.stop)

    def add(self, actions=None, at=None, token=None, scope=SCOPE):
        return self.store.enqueue(scope, token, None, actions or [ACTION], META, "accepted", at)[0]

    def test_racing_submissions_and_retry_after_completion(self):
        with ThreadPoolExecutor(6) as pool:
            ids = list(pool.map(lambda i: self.add(token=str(i))["job_id"], range(12)))
        self.assertEqual(len(set(ids)), 1)
        job = self.store.claim(ids[0])
        self.store.save(job, "done", "completed")
        self.assertEqual(self.add(token="0")["job_id"], ids[0])
        self.assertNotEqual(self.add(token="12")["job_id"], ids[0])

    def test_pending_task_cancel_is_scoped_and_survives_reopen(self):
        job = self.add(at=int(time.time()) + 600)
        self.assertEqual(self.store.due(), [])
        self.assertFalse(self.store.list_jobs("other"))
        self.assertEqual(self.store.list_jobs(SCOPE)[0]["route"], ["pickup"])
        with self.assertRaises(ValueError):
            self.store.cancel("other", job["job_id"], "robot1")
        self.store.cancel(SCOPE, job["job_id"], "robot1")
        reopened = jobs.JobStore(self.store.path)
        self.assertIsNone(reopened.claim(job["job_id"]))
        self.assertEqual(reopened.get(job["job_id"])["status"], "cancelled")

    def test_reschedule_updates_due_and_dedup_key_without_replacing_job(self):
        now = int(time.time())
        first = self.add(at=now+500)
        changed = self.store.reschedule(SCOPE, first["job_id"], "robot1", 0, now+700)
        self.assertEqual(changed["event_seq"], 1)
        self.assertEqual(changed["actions"], first["actions"])
        self.assertEqual(self.add(at=now+700)["job_id"], first["job_id"])
        with mock.patch.object(jobs.time, "time", return_value=now+600):
            self.assertEqual(self.store.due(), [])
            self.assertIsNone(self.store.claim(first["job_id"]))
        with mock.patch.object(jobs.time, "time", return_value=now+710):
            self.assertEqual(self.store.due()[0][0], first["job_id"])
            self.assertEqual(self.store.claim(first["job_id"])["status"], "running")
        with self.assertRaises(ValueError):
            self.store.cancel(SCOPE, first["job_id"], "robot1", 1)

    def test_stale_or_conflicting_changes_are_atomic(self):
        now = int(time.time())
        job_id = self.add(at=now+200)["job_id"]
        self.add(at=now+300)
        for new in (now-10, now+300):
            with self.assertRaises(ValueError):
                self.store.reschedule(SCOPE, job_id, "robot1", 0, new)
        self.store.reschedule(SCOPE, job_id, "robot1", 0, now+400)
        with self.assertRaises(ValueError):
            self.store.cancel(SCOPE, job_id, "robot1", 0)
        self.assertEqual(self.store.get(job_id)["run_at"], now+400)
        self.assertEqual(self.store.list_jobs(SCOPE, offset=1)[0]["job_id"], job_id)

    def test_reschedule_tool_is_staged_and_bound_to_read_version(self):
        now = int(time.time())
        job_id = self.add(at=now+250)["job_id"]
        turn = chat.DeliveryTurn(1)
        turn.scope = SCOPE
        turn.call("od_read", dict(resource="jobs"))
        args = dict(operation="reschedule", language="zh", robot_id="robot1",
                    job_id=job_id, run_at=jobs.local_time(now+360))
        turn.call("od_submit", args)
        self.assertEqual(turn.plan["decision"], "reschedule")
        self.assertEqual(self.store.get(job_id)["run_at"], now+250)
        self.store.reschedule(SCOPE, job_id, "robot1", 0, now+450)
        with self.assertRaises(ValueError):
            turn.stage(args)

    def test_scoped_job_visibility(self):
        job, _ = self.store.enqueue("private", None, ("user-a", "session-a"), [ACTION], META, "accepted")
        self.assertIsNone(chat.get_action_job(job["job_id"], user="user-b"))
        visible = chat.get_action_job(job["job_id"], user="user-a")
        self.assertNotIn("checkpoint", visible)
        self.assertNotIn("scope", visible)

    def test_native_schedule_and_cancel_staging(self):
        run_at = int(time.time()) + 600
        args = dict(robot_id="robot1", operation="create_delivery", language="zh",
                    run_at=jobs.local_time(run_at), stops=[dict(point="pickup", floor_id="F1")])
        turn = chat.DeliveryTurn(1)
        turn.scope = SCOPE
        with mock.patch.object(chat, "_load_robot_context", return_value=dict(available=True, robots=[ONLINE])), \
                mock.patch.object(chat, "_resolve_map_point", return_value=TARGET):
            turn.call("od_submit", args)
        self.assertEqual(turn.plan["run_at"], run_at)
        pending = self.add(turn.plan["actions"], run_at)
        cancel = chat.DeliveryTurn(1)
        cancel.scope = SCOPE
        cancel.call("od_submit", dict(robot_id="robot1", operation="cancel_scheduled",
                                      language="zh", job_id=pending["job_id"]))
        self.assertEqual(self.store.get(pending["job_id"])["status"], "scheduled")
        self.assertEqual(cancel.plan["decision"], "cancel")
        for invalid in ("2024-01-01T01:00:00+08:00", "2099-10-01T12:00", "every day"):
            with self.assertRaises(ValueError):
                jobs.parse_schedule(invalid)


@unittest.skipUnless(graph, "requires isolated LangGraph runtime")
class GraphTests(unittest.TestCase):
    add = QueueTests.add

    def setUp(self):
        QueueTests.setUp(self)
        self.graph = graph.build_graph(self.store, 1)
        self.post = self.patch("_post_navigation", side_effect=lambda *a, **kw: {"task_id": kw["task_id"]})
        self.wait = self.patch("_wait_for_navigation_terminal", return_value="Finished")
        self.snapshot = self.patch("_load_robot_context", return_value={"available": True, "robots": [ONLINE]})
        self.patch("_resolve_map_point", return_value=TARGET)

    def patch(self, method, **kwargs):
        patcher = mock.patch.object(chat, method, **kwargs)
        self.addCleanup(patcher.stop)
        return patcher.start()

    def run_job(self, job):
        graph.execute(self.store, self.graph, job["job_id"])
        return self.store.get(job["job_id"])

    def test_two_stops_commit_in_order(self):
        items = []
        self.post.side_effect = lambda *a, **kw: items.append("send") or {"task_id": kw["task_id"]}
        self.wait.side_effect = lambda *a, **kw: items.append("arrive")
        job = self.run_job(self.add([ACTION, ACTION]))
        self.assertEqual(job["status"], "completed")
        self.assertEqual(items, ["send", "arrive"] * 2)
        self.assertEqual(len({r["task_id"] for r in job["results"]}), 2)
        self.assertEqual(job["events"][-1]["kind"], "terminal")

    def test_crash_after_send_recovers_existing_id_without_resend(self):
        class Crash(BaseException):
            pass
        job = self.add([ACTION, ACTION])
        self.wait.side_effect = Crash()
        with self.assertRaises(Crash):
            self.run_job(job)
        first = self.post.call_args.kwargs["task_id"]
        self.store = jobs.JobStore(self.store.path)
        self.graph = graph.build_graph(self.store, 1)
        self.wait.side_effect = None
        done = self.run_job(job)
        self.assertEqual(done["status"], "completed")
        self.assertEqual(self.post.call_count, 2)
        self.assertEqual(self.wait.call_args_list[1].args[1], first)

    def test_round_trip_persists_start_pose(self):
        origin = dict(x=7, y=8, yaw=1, floor_id="F2")
        pose = self.patch("_current_robot_pose", return_value=origin)
        job = self.run_job(self.add([dict(ACTION, name="pickup_and_return")]))
        self.assertEqual(job["status"], "completed")
        self.assertEqual(self.post.call_args.args[1], origin)
        self.assertEqual(self.post.call_count, 2)
        pose.assert_called_once()

    def test_failure_stops_route(self):
        self.wait.side_effect = RuntimeError("terminated")
        job = self.run_job(self.add([ACTION, ACTION]))
        self.assertEqual(job["status"], "failed")
        self.post.assert_called_once()

    def test_receipt_lost_observes_original_id_without_resending(self):
        self.post.side_effect = TimeoutError("lost response")
        job = self.run_job(self.add())
        self.assertEqual(job["status"], "completed")
        self.post.assert_called_once()
        self.assertEqual(self.wait.call_args.args[1], self.post.call_args.kwargs["task_id"])
        self.assertIn(chat.ZH["reconciling"], [row["message"] for row in job["events"]])

    def test_rejected_submission_does_not_wait_or_dispatch_next_leg(self):
        self.post.side_effect = lambda *a, **kw: {"task_id": kw["task_id"], "accepted": False}
        job = self.run_job(self.add([ACTION, ACTION]))
        self.assertEqual(job["status"], "failed")
        self.post.assert_called_once()
        self.wait.assert_not_called()

    def test_repeated_poll_does_not_write_unchanged_progress(self):
        def polling(*args, **kwargs):
            for _ in range(20):
                chat._emit_progress("same status")
        self.wait.side_effect = polling
        with mock.patch.object(self.store, "save", wraps=self.store.save) as save:
            job = self.run_job(self.add())
        self.assertEqual(job["status"], "completed")
        self.assertEqual(sum(c.args[1:2] == ("same status",) for c in save.call_args_list), 1)

    def test_restart_after_stop_only_observes_pinned_task(self):
        stop = dict(name="stop_task", arguments=dict(robot_id="robot1", expected_task_id="navA"))
        job = self.add([stop])
        job["checkpoint"].update(phase="observe", deadline=time.time()+30)
        self.store.save(job)
        execute = self.patch("_execute_action")
        wait = self.patch("_wait_for_stop")
        self.assertEqual(self.run_job(job)["status"], "completed")
        self.assertEqual(wait.call_args.args[1], "navA")
        execute.assert_not_called()

    def test_late_or_busy_never_moves(self):
        self.assertEqual(self.run_job(self.add(at=time.time()-360))["status"], "failed")
        self.snapshot.return_value["robots"] = [dict(ONLINE, task_status="delivery")]
        self.assertEqual(self.run_job(self.add())["status"], "failed")
        self.post.assert_not_called()

    def test_startup_already_online_is_not_posted_again(self):
        wait = self.patch("_wait_for_robot_online", return_value="ready")
        execute = self.patch("_execute_action")
        start = dict(name="startup_sim", arguments={"robot_id": "robot1"})
        self.assertEqual(self.run_job(self.add([start, ACTION]))["status"], "completed")
        execute.assert_not_called()
        wait.assert_called_once()


if __name__ == "__main__":
    unittest.main()
