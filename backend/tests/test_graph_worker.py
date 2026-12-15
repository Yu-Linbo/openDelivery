"""Local end-to-end test. Launch the graph process against a fake navigation API."""

import json
import os
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

BACKEND = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BACKEND))
from assistant_jobs import JobStore
from assistant_language import EN

PYTHON = Path(os.environ.get("OPEN_DELIVERY_GRAPH_PYTHON") or BACKEND.parent / ".graph-runtime/venv/bin/python")


@unittest.skipUnless(PYTHON.exists(), "install isolated graph runtime")
class WorkerTest(unittest.TestCase):
    def test_due_and_restart_during_first_navigation(self):
        dispatched = []
        first_sent = threading.Event()
        arrived = threading.Event()

        class RobotAPI(BaseHTTPRequestHandler):
            def send(self, payload):
                self.send_response(200)
                self.end_headers()
                self.wfile.write(json.dumps(payload).encode())

            def do_GET(self):
                if self.path.endswith("/status/cache"):
                    self.send({"items": [{"id": "robot1", "online": True, "live_robot_status": "ready"}]})
                elif self.path.endswith("/assets"):
                    self.send({"points": [dict(id="front", x=1, y=2, yaw=0), dict(id="office", x=3, y=4, yaw=0)]})
                elif self.path.endswith("/detail"):
                    self.send({"task": dict(task_id=dispatched[-1]["task_id"],
                                            task_status="Finished" if arrived.is_set() else "Navigating")})
                else:
                    self.send_error(404)

            def do_POST(self):
                if self.path != "/api/robot/motion/goto":
                    self.send_error(404)
                    return
                dispatched.append(json.loads(self.rfile.read(int(self.headers["Content-Length"]))))
                self.send({"task_id": dispatched[-1]["task_id"]})
                first_sent.set()

            def log_message(self, *args):
                pass

        with tempfile.TemporaryDirectory() as tmp, ThreadingHTTPServer(("127.0.0.1", 0), RobotAPI) as api:
            threading.Thread(target=api.serve_forever, daemon=True).start()
            db = JobStore(Path(tmp) / "isolated.sqlite")
            args = [str(PYTHON), "-E", str(BACKEND / "delivery_graph.py"), str(db.path), str(api.server_port)]
            actions = [dict(name="navigate_to_point", arguments=dict(robot_id="robot1", floor_id="floor1", point=p))
                       for p in ["front", "office"]]
            due = time.time() + 1.5
            job, _ = db.enqueue("scope", "a", None, actions, dict(robot_id="robot1", status_text=EN), "test", due)
            jid = job["job_id"]
            try:
                with subprocess.Popen(args, stdin=subprocess.PIPE) as proc:
                    self.assertTrue(first_sent.wait(10))
                    self.assertGreaterEqual(time.time(), due)
                    proc.stdin.close()
                    proc.wait(timeout=5)
                self.assertEqual(db.get(jid)["checkpoint"]["phase"], "observe")
                arrived.set()
                with subprocess.Popen(args, stdin=subprocess.PIPE) as proc:
                    for _ in range(100):
                        if db.get(jid)["status"] == "completed":
                            break
                        time.sleep(.1)
                    proc.stdin.close()
                    proc.wait(timeout=5)
                self.assertEqual(db.get(jid)["status"], "completed")
                self.assertEqual([a["x"] for a in dispatched], [1, 3])
                self.assertEqual(len(set(a["task_id"] for a in dispatched)), 2)
            finally:
                api.shutdown()


if __name__ == "__main__":
    unittest.main()
