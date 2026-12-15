"""Local, request-scoped transport for the OpenClaw OpenDelivery plugin."""

import contextlib
import contextvars
import json
import os
import socketserver
import threading


@contextlib.contextmanager
def serve_turn(turn, session, dispatch):
    """Serialize calls, join the worker before inspecting any staged plan."""
    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            self.connection.settimeout(5)
            try:
                line = self.rfile.readline(32769)
                if len(line) > 32768 or not line.endswith(b"\n"):
                    raise ValueError("invalid tool request")
                request = json.loads(line)
                if not isinstance(request, dict) or request.get("session") != session:
                    raise ValueError("wrong OpenDelivery session")
                result = dispatch(request.get("name"), request.get("args"))
            except ValueError as error:
                result = {"error": str(error)}
            except (OSError, RuntimeError):
                result = {"error": "OpenDelivery data unavailable"}
            self.wfile.write(json.dumps(result, ensure_ascii=False).encode())

    directory = "/tmp/od-" + turn
    os.mkdir(directory, 0o700)
    try:
        with socketserver.UnixStreamServer(directory + "/tool.sock", Handler) as server:
            context = contextvars.copy_context()
            thread = threading.Thread(target=context.run, args=(server.serve_forever, 0.05),
                                      daemon=True, name="od-tools")
            thread.start()
            try:
                yield
            finally:
                server.shutdown()
                thread.join()
    finally:
        with contextlib.suppress(FileNotFoundError):
            os.unlink(directory + "/tool.sock")
        os.rmdir(directory)
