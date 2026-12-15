"""Durable OpenDelivery job queue shared by the web process and graph worker."""

import hashlib
import json
import logging
import os
import sqlite3
import subprocess
import threading
import time
import uuid
from contextlib import contextmanager
from datetime import datetime, timedelta, timezone
from pathlib import Path

HERE = Path(__file__).resolve().parent
CHINA = timezone(timedelta(hours=8))
LOGGER = logging.getLogger("opendelivery.jobs")
STORE = None


def local_time(timestamp):
    return datetime.fromtimestamp(timestamp, CHINA).isoformat(timespec="seconds")


def parse_schedule(value):
    if value is None:
        return None
    if not isinstance(value, str):
        raise ValueError("expected ISO 8601 time")
    moment = datetime.fromisoformat(value.replace("Z", "+00:00"))
    if moment.tzinfo is None or moment.timestamp() <= time.time():
        raise ValueError("specify a future time with UTC offset")
    return int(moment.timestamp())


def scope_for(conversation, session_id):
    return json.dumps([conversation[0] if conversation else None, session_id])


def public(job):
    return {k: v for k, v in job.items() if k not in (
        "conversation", "scope", "actions", "checkpoint", "allow_create", "reply", "trace_id")}


class JobStore:
    def __init__(self, path):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.touch(mode=0o600, exist_ok=True)
        with self.connect() as db:
            db.executescript("""
                CREATE TABLE IF NOT EXISTS jobs(
                    id TEXT PRIMARY KEY, scope TEXT NOT NULL, fingerprint TEXT NOT NULL,
                    status TEXT NOT NULL, due REAL NOT NULL, payload TEXT NOT NULL);
                CREATE INDEX IF NOT EXISTS due_jobs ON jobs(status, due);
                CREATE INDEX IF NOT EXISTS scoped_jobs ON jobs(scope, fingerprint);
                CREATE TABLE IF NOT EXISTS requests(
                    scope TEXT NOT NULL, token TEXT NOT NULL, job_id TEXT NOT NULL,
                    PRIMARY KEY(scope, token));
            """)

    @contextmanager
    def connect(self, write=False):
        db = sqlite3.connect(self.path, timeout=10)
        try:
            with db:
                if write:
                    db.execute("BEGIN IMMEDIATE")
                yield db
        finally:
            db.close()

    def get(self, job_id):
        with self.connect() as db:
            row = db.execute("SELECT payload FROM jobs WHERE id=?", (job_id,)).fetchone()
            return json.loads(row[0]) if row else None

    def find_request(self, scope, token):
        with self.connect() as db:
            row = db.execute("SELECT payload FROM requests r JOIN jobs j ON j.id=r.job_id "
                             "WHERE r.scope=? AND token=?", (scope, token)).fetchone()
            return json.loads(row[0]) if row else None

    def enqueue(self, scope, token, conversation, actions, metadata, reply, run_at=None, allow_create=False):
        now = time.time()
        # An offline robot may have come online between two identical submissions.
        route = actions[1:] if len(actions) > 1 and actions[0]["name"] == "startup_sim" else actions
        fingerprint = hashlib.sha256(json.dumps([route, run_at], sort_keys=True).encode()).hexdigest()
        with self.connect(True) as db:
            if token:
                row = db.execute("SELECT payload FROM requests r JOIN jobs j ON j.id=r.job_id "
                                 "WHERE r.scope=? AND token=?", (scope, token)).fetchone()
                if row:
                    return json.loads(row[0]), False
            row = db.execute("SELECT payload FROM jobs WHERE scope=? AND fingerprint=? "
                             "AND status IN ('scheduled','queued','running')", (scope, fingerprint)).fetchone()
            if row:
                job = json.loads(row[0])
            else:
                job = dict(metadata, job_id=uuid.uuid4().hex, scope=scope, conversation=conversation,
                           actions=actions, allow_create=allow_create, reply=reply,
                           status="scheduled" if run_at else "queued", run_at=run_at,
                           results=[], events=[], event_seq=0, created_at=now, updated_at=now,
                           checkpoint={"phase": "ready", "index": 0})
                db.execute("INSERT INTO jobs VALUES (?,?,?,?,?,?)",
                           (job["job_id"], scope, fingerprint, job["status"], run_at or now, json.dumps(job)))
            if token:
                db.execute("INSERT INTO requests VALUES (?,?,?)", (scope, token, job["job_id"]))
            return job, not row

    def list_jobs(self, scope):
        with self.connect() as db:
            rows = db.execute("SELECT payload FROM jobs WHERE scope=? ORDER BY "
                              "status IN ('scheduled','queued','running') DESC, rowid DESC LIMIT 20", (scope,))
            result = []
            for (payload,) in rows:
                job = json.loads(payload)
                result.append(dict(job_id=job["job_id"], status=job["status"], robot_id=job["robot_id"],
                                   run_at=local_time(job["run_at"]) if job["run_at"] else None,
                                   route=[a["arguments"].get("point", a["name"]) for a in job["actions"]],
                                   steps_done=sum(1 for r in job["results"] if r.get("ok")),
                                   progress=job["events"][-1]["message"] if job["events"] else None))
            return result

    def due(self):
        with self.connect() as db:
            return [json.loads(row[0]) for row in db.execute(
                "SELECT payload FROM jobs WHERE status IN ('queued','scheduled','running') AND due<=? "
                "ORDER BY status='running' DESC,due", (time.time(),))]

    def cancel(self, scope, job_id, robot):
        with self.connect(True) as db:
            row = db.execute("SELECT payload FROM jobs WHERE id=? AND scope=? AND status IN ('queued','scheduled')",
                             (job_id, scope)).fetchone()
            if not row or json.loads(row[0])["robot_id"] != robot:
                raise ValueError("No matching pending task; check jobs again")
            job = json.loads(row[0])
            job.update(status="cancelled", updated_at=time.time(), terminal_text=job["status_text"]["cancelled"])
            job["event_seq"] += 1
            job["events"].append(dict(seq=job["event_seq"], message=job["terminal_text"],
                                      created_at=job["updated_at"], kind="terminal"))
            self._save(db, job)
            return job

    @staticmethod
    def _save(db, job):
        db.execute("UPDATE jobs SET status=?, payload=? WHERE id=?",
                   (job["status"], json.dumps(job), job["job_id"]))

    def claim(self, job_id):
        with self.connect(True) as db:
            row = db.execute("SELECT payload FROM jobs WHERE id=? AND status IN ('queued','scheduled','running') "
                             "AND due<=?", (job_id, time.time())).fetchone()
            if not row:
                return None
            job = json.loads(row[0])
            job["status"] = "running"
            self._save(db, job)
            return job

    def save(self, job, message=None, terminal=None):
        job["updated_at"] = time.time()
        events = job["events"]
        if terminal:
            job.update(status=terminal, terminal_text=message)
        elif message and events and events[-1]["message"] == message:
            message = None
        if message:
            job["event_seq"] += 1
            events.append(dict(seq=job["event_seq"], message=message, created_at=job["updated_at"],
                               kind="terminal" if terminal else "progress"))
            job["events"] = events[-200:]
        with self.connect(True) as db:
            self._save(db, job)
        if message and job["conversation"]:
            try:
                from assistant_sessions import STORE as sessions
                sessions.append(*job["conversation"], "assistant", message)
            except Exception:
                LOGGER.exception("Cannot append job event %s", job["job_id"])


def start_worker(port):
    """Run the graph with its own interpreter, outside the ROS Python environment."""
    global STORE
    python = Path(os.environ.get("OPEN_DELIVERY_GRAPH_PYTHON") or HERE.parent / ".graph-runtime/venv/bin/python")
    if not python.is_file():
        LOGGER.warning("No graph runtime. Only immediate in-memory tasks are available.")
        return
    store = JobStore(os.environ.get("OPEN_DELIVERY_JOBS_DB") or HERE / "data/assistant_jobs.sqlite")
    STORE = store

    def supervise():
        while True:
            try:
                with subprocess.Popen([str(python), "-E", str(HERE / "delivery_graph.py"), str(store.path), str(port)],
                                      stdin=subprocess.PIPE) as proc:
                    LOGGER.info("LangGraph worker pid=%s", proc.pid)
                    proc.wait()
            except OSError:
                LOGGER.exception("Could not start delivery worker")
            time.sleep(3)

    threading.Thread(target=supervise, daemon=True, name="delivery-graph-supervisor").start()
