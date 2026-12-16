"""LangGraph worker. One SQLite checkpoint per dispatch boundary, no model calls."""

import fcntl
import json
from http.client import HTTPException
from urllib.error import HTTPError
import logging
import os
import sys
import threading
import time
from typing import Annotated

from langgraph.graph import END, START, StateGraph

import diagnostic_logging as diagnostics
import openclaw_chat as chat
from assistant_jobs import JobStore

LOGGER = logging.getLogger("opendelivery.graph")


def action_for(job):
    return job["actions"][job["checkpoint"]["index"]]


def build_graph(store, port):
    def prepare(job):
        cp = job["checkpoint"]
        action = action_for(job)
        args, name = action["arguments"], action["name"]
        texts = job["status_text"]
        robot = args["robot_id"]
        if time.time() - (cp.get("ready_at") or job["run_at"] or job["created_at"]) > 300:
            raise RuntimeError(texts["expired"])
        if name == "stop_task" and not args.get("expected_task_id"):
            raise RuntimeError(texts["uncertain"])
        if name in ("navigate_to_point", "pickup_and_return", "startup_sim"):
            snapshot = chat._load_robot_context(port)
            if not snapshot.get("available"):
                raise RuntimeError(texts["unavailable"])
            row = next((r for r in snapshot["robots"] if r["id"] == robot), None)
            if not row and not (name == "startup_sim" and job["allow_create"]):
                raise RuntimeError(texts["unavailable"])
            if name != "startup_sim" and not chat.robot_ready(row):
                raise RuntimeError(texts["unavailable"])
            if name == "startup_sim" and row and row["online"]:
                if job["allow_create"]:
                    raise RuntimeError(texts["unavailable"])
                cp.update(phase="observe", deadline=time.time() + 120)
                store.save(job)
                return job
        if name in ("navigate_to_point", "pickup_and_return"):
            if name == "pickup_and_return" and "origin" not in cp:
                cp["origin"] = chat._current_robot_pose(robot, port, texts=texts)
            if cp.get("returning"):
                cp["target"] = cp["origin"]
            else:
                point = chat._resolve_map_point(args["floor_id"], args["point"], port, texts=texts)
                cp["target"] = dict(point, floor_id=args["floor_id"])
            cp["task_id"] = "od_{}_{}_{}".format(job["job_id"], cp["index"], int(cp.get("returning", False)))
        step = texts["step"].format(index=cp["index"] + 1, total=len(job["actions"]),
                                    action=texts["action_" + name], robot_id=robot)
        if name == "pickup_and_return":
            step = texts["pickup_return" if cp.get("returning") else "pickup_outbound"].format(robot_id=robot)
        store.save(job, step)
        cp["phase"] = "send"
        return job

    def dispatch(job):
        cp, action = job["checkpoint"], action_for(job)
        name = action["name"]
        # Persist the intent BEFORE the POST. A restart may only observe this
        # operation, even if the HTTP acknowledgement was lost.
        cp.update(phase="observe", deadline=time.time() + (900 if "task_id" in cp else 125))
        store.save(job)
        if "task_id" in cp:
            try:
                receipt = chat._post_navigation(job["robot_id"], cp["target"], port, task_id=cp["task_id"])
            except HTTPError:
                # A rejected request has an explicit HTTP response.
                raise
            except (OSError, HTTPException, json.JSONDecodeError, UnicodeDecodeError):
                # Transport loss can occur after the API has queued the goal.
                # Observe the original ID, never issue a second POST.
                LOGGER.warning("Lost acknowledgement for %s", cp["task_id"])
                store.save(job, job["status_text"].get("reconciling", chat.EN["reconciling"]))
            else:
                if not isinstance(receipt, dict) or receipt.get("task_id") != cp["task_id"]:
                    raise RuntimeError(job["status_text"]["uncertain"])
                if receipt.get("accepted") is False or receipt.get("ok") is False:
                    raise RuntimeError(job["status_text"]["unavailable"])
        else:
            cp["result"] = chat._execute_action({**action, "_texts": job["status_text"]}, port)
            cp["phase"] = "commit"
            store.save(job)
        return job

    def observe(job):
        cp, action = job["checkpoint"], action_for(job)
        texts, robot = job["status_text"], job["robot_id"]
        name = action["name"]
        remaining = cp["deadline"] - time.time()
        if remaining <= 0:
            raise RuntimeError(texts["uncertain"])
        if "task_id" in cp:
            chat._wait_for_navigation_terminal(robot, cp["task_id"], port, timeout_s=remaining, texts=texts)
            if name == "pickup_and_return" and not cp.get("returning"):
                job["checkpoint"] = dict(index=cp["index"], phase="ready", returning=True,
                                         origin=cp["origin"], ready_at=time.time())
                store.save(job)
                return job
            summary = (texts["roundtrip"].format(point=action["arguments"]["point"])
                       if name == "pickup_and_return" else texts["arrived"])
            cp["result"] = dict(name=name, task_id=cp["task_id"], ok=True, summary=summary)
        elif name == "stop_task" and action["arguments"].get("expected_task_id"):
            chat._wait_for_stop(robot, action["arguments"]["expected_task_id"], port, cp["deadline"], texts)
            cp["result"] = dict(name=name, ok=True, summary=robot + " " + texts["stopped"])
        elif name == "startup_sim":
            status = chat._wait_for_robot_online(robot, port, timeout_s=remaining, texts=texts)
            cp["result"] = dict(name=name, ok=True, summary=texts["startup"].format(robot_id=robot, status=status))
        else:
            raise RuntimeError(texts["uncertain"])
        cp["phase"] = "commit"
        return job

    def commit(job):
        result = job["checkpoint"]["result"]
        if not result.get("ok"):
            raise RuntimeError(result.get("error") or job["status_text"]["uncertain"])
        job["results"].append(result)
        count = len(job["results"])
        job["checkpoint"] = dict(index=count, phase="done" if count == len(job["actions"]) else "ready",
                                 ready_at=time.time())
        store.save(job, result["summary"])
        return job

    def finish(job):
        store.save(job, job["status_text"]["plan_completed"].format(count=len(job["results"])), "completed")
        return job

    graph = StateGraph(Annotated[dict, lambda previous, current: current])
    nodes = {"ready": prepare, "send": dispatch, "observe": observe, "commit": commit, "done": finish}
    for key, node in nodes.items():
        graph.add_node(key, node)
    routes = {START: ["ready", "observe", "commit", "done"], "ready": ["send", "observe"],
              "send": ["observe", "commit"], "observe": ["ready", "commit"], "commit": ["ready", "done"]}
    for key, targets in routes.items():
        graph.add_conditional_edges(key, lambda job: job["checkpoint"]["phase"], targets)
    graph.add_edge("done", END)
    return graph.compile()


def execute(store, graph, job_id):
    job = store.claim(job_id)
    if not job:
        return
    with diagnostics.context(job_id=job_id, stage="graph", robot_id=job["robot_id"]):
        def report(message):
            if not job["events"] or job["events"][-1]["message"] != message:
                store.save(job, message)

        token = chat._JOB_PROGRESS.set(report)
        try:
            LOGGER.info("Starting job %s at %s", job_id, job["checkpoint"]["phase"])
            graph.invoke(job, {"recursion_limit": 64})
        except Exception as error:
            LOGGER.exception("Delivery job %s stopped", job_id)
            current = store.get(job_id)
            if current["status"] == "running":
                current["results"].append({"ok": False, "error": str(error)})
                store.save(current, current["status_text"]["failed"] + str(error), "failed")
        finally:
            chat._JOB_PROGRESS.reset(token)


def serve(path, port):
    # The parent owns the write end. Exit on EOF even during a long ROS wait.
    def monitor_parent():
        sys.stdin.buffer.read()
        os._exit(0)

    threading.Thread(target=monitor_parent, daemon=True).start()
    with open(path + ".lock", "a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        store = JobStore(path)
        graph = build_graph(store, port)
        threads = {}
        while True:
            threads = {key: thread for key, thread in threads.items() if thread.is_alive()}
            for job_id, robot_id, operation in store.due():
                # Serialize routes per robot, but allow a user to stop a running task.
                key = (robot_id, operation == "stop_task")
                if key in threads:
                    continue
                thread = threading.Thread(target=execute, args=(store, graph, job_id), daemon=True)
                threads[key] = thread
                thread.start()
            time.sleep(1)


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO)
    serve(sys.argv[1], int(sys.argv[2]))
