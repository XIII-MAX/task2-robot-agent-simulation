import json
import os
import socket
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path


class JsonlLog:
    def __init__(self, path):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.lock = threading.Lock()

    def write(self, **record):
        record.setdefault("wall_time", time.time())
        line = json.dumps(record, ensure_ascii=False, separators=(",", ":"))
        with self.lock:
            with self.path.open("a", encoding="utf-8") as f:
                f.write(line + "\n")


def read_json(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def write_json(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    with tmp.open("w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
    os.replace(tmp, path)


class NetworkClient:
    def __init__(self, name, log_path, tick_source=None, partition_source=None):
        self.name = name
        self.log = JsonlLog(log_path)
        self.tick_source = tick_source or (lambda: None)
        self.partition_source = partition_source or (lambda: False)

    def request(self, method, port, path, payload=None, timeout=5.0):
        tick = self.tick_source()
        blocked = self.partition_source()
        started = time.perf_counter()
        if blocked and port != 18000:
            self.log.write(source=self.name, destination_port=port, method=method,
                           path=path, tick=tick, status="partition_blocked")
            raise ConnectionError("application-proxy partition")
        try:
            body = None if payload is None else json.dumps(payload, ensure_ascii=False).encode()
            req = urllib.request.Request(
                f"http://127.0.0.1:{port}{path}", data=body, method=method,
                headers={"Content-Type": "application/json"})
            with urllib.request.urlopen(req, timeout=timeout) as response:
                data = json.loads(response.read().decode())
                status = response.status
            self.log.write(source=self.name, destination_port=port, method=method,
                           path=path, tick=tick, status=status,
                           latency_ms=round((time.perf_counter() - started) * 1000, 3))
            return data
        except Exception as exc:
            self.log.write(source=self.name, destination_port=port, method=method,
                           path=path, tick=tick, status="error", error=str(exc),
                           latency_ms=round((time.perf_counter() - started) * 1000, 3))
            raise


def start_http_server(port, app):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            self.dispatch()

        def do_POST(self):
            self.dispatch()

        def dispatch(self):
            try:
                length = int(self.headers.get("Content-Length", 0))
                payload = json.loads(self.rfile.read(length).decode()) if length else None
                status, result = app.handle(self.command, self.path, payload)
                body = json.dumps(result, ensure_ascii=False).encode()
                self.send_response(status)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            except Exception as exc:
                app.log.write(event="http_error", error=str(exc), path=self.path)
                body = json.dumps({"error": str(exc)}, ensure_ascii=False).encode()
                self.send_response(500)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

        def log_message(self, *args):
            return

    server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
    server.daemon_threads = True
    return server


def wait_health(port, timeout=15):
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/health", timeout=0.5) as response:
                if response.status == 200:
                    return True
        except Exception:
            time.sleep(0.05)
    return False


def free_ports(count, start=18100):
    ports = []
    candidate = start
    while len(ports) < count:
        with socket.socket() as sock:
            try:
                sock.bind(("127.0.0.1", candidate))
                ports.append(candidate)
            except OSError:
                pass
        candidate += 1
    return ports
