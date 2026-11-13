#!/usr/bin/env python3
import argparse
import base64
import json
import os
import socket
import struct
import subprocess
import tempfile
import threading
import time
import urllib.request
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path


ROOT = Path(__file__).resolve().parent


class WebSocket:
    def __init__(self, url):
        assert url.startswith("ws://")
        host_port, path = url[5:].split("/", 1)
        host, port = host_port.split(":")
        self.socket = socket.create_connection((host, int(port)), timeout=120)
        key = base64.b64encode(os.urandom(16)).decode()
        request = (
            f"GET /{path} HTTP/1.1\r\nHost: {host_port}\r\nUpgrade: websocket\r\n"
            f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n"
        )
        self.socket.sendall(request.encode())
        response = b""
        while b"\r\n\r\n" not in response:
            response += self.socket.recv(4096)
        assert b" 101 " in response.split(b"\r\n", 1)[0], response
        self.next_id = 1

    def recv_exact(self, size):
        data = b""
        while len(data) < size:
            chunk = self.socket.recv(size - len(data))
            if not chunk:
                raise ConnectionError("Chrome debugging socket closed")
            data += chunk
        return data

    def send(self, method, params=None):
        request_id = self.next_id
        self.next_id += 1
        payload = json.dumps({"id": request_id, "method": method, "params": params or {}}).encode()
        mask = os.urandom(4)
        size = len(payload)
        header = bytearray([0x81])
        if size < 126:
            header.append(0x80 | size)
        elif size < 65536:
            header.append(0x80 | 126)
            header.extend(struct.pack("!H", size))
        else:
            header.append(0x80 | 127)
            header.extend(struct.pack("!Q", size))
        header.extend(mask)
        masked = bytes(value ^ mask[index % 4] for index, value in enumerate(payload))
        self.socket.sendall(header + masked)
        return request_id

    def receive(self):
        first, second = self.recv_exact(2)
        opcode = first & 0x0F
        size = second & 0x7F
        if size == 126:
            size = struct.unpack("!H", self.recv_exact(2))[0]
        elif size == 127:
            size = struct.unpack("!Q", self.recv_exact(8))[0]
        mask = self.recv_exact(4) if second & 0x80 else None
        payload = self.recv_exact(size)
        if mask:
            payload = bytes(value ^ mask[index % 4] for index, value in enumerate(payload))
        if opcode == 9:
            return self.receive()
        if opcode == 8:
            raise ConnectionError("Chrome debugging socket closed")
        return json.loads(payload)

    def call(self, method, params=None):
        request_id = self.send(method, params)
        while True:
            message = self.receive()
            if message.get("id") == request_id:
                if "error" in message:
                    raise RuntimeError(message["error"])
                return message.get("result", {})

    def evaluate(self, expression):
        result = self.call("Runtime.evaluate", {"expression": expression, "returnByValue": True})
        return result.get("result", {}).get("value")

    def close(self):
        self.socket.close()


def wait_for_debugger(port):
    for _ in range(100):
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/json", timeout=1) as response:
                targets = json.load(response)
            for target in targets:
                if target.get("type") == "page":
                    return target["webSocketDebuggerUrl"]
        except Exception:
            time.sleep(0.1)
    raise TimeoutError("Chrome debugging endpoint did not start")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=30370030)
    parser.add_argument("--time", type=float, default=8.0)
    parser.add_argument("--width", type=int, default=1500)
    parser.add_argument("--height", type=int, default=1200)
    parser.add_argument("--timeout", type=float, default=120.0)
    parser.add_argument("--check-playback", action="store_true")
    args = parser.parse_args()

    handler = lambda *items, **kwargs: SimpleHTTPRequestHandler(*items, directory=str(ROOT), **kwargs)
    server = ThreadingHTTPServer(("127.0.0.1", 0), handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    http_port = server.server_address[1]
    debug_port = 9222
    profile = tempfile.TemporaryDirectory(prefix="3dgs-chrome-")
    url = f"http://127.0.0.1:{http_port}/3DGS-Agent%E6%BC%94%E7%A4%BA.html?autoplay=0&seed={args.seed}&t={args.time}"
    chrome = subprocess.Popen([
        "/opt/google/chrome/google-chrome", "--headless", "--no-sandbox", "--disable-dev-shm-usage",
        "--enable-unsafe-swiftshader", "--hide-scrollbars", f"--window-size={args.width},{args.height}",
        f"--remote-debugging-port={debug_port}", f"--user-data-dir={profile.name}", url,
    ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        ws = WebSocket(wait_for_debugger(debug_port))
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline:
            if ws.evaluate("document.body && document.body.dataset.ready === 'true'"):
                break
            loading = ws.evaluate("document.querySelector('#loading span')?.textContent || ''")
            if loading.startswith("加载失败"):
                raise RuntimeError(loading)
            time.sleep(1)
        else:
            raise TimeoutError("3DGS scene did not become ready")
        ws.evaluate("document.fonts.ready.then(() => true)")
        time.sleep(2)
        playback_checked = False
        if args.check_playback:
            before = ws.evaluate("document.getElementById('reactive-stats').textContent")
            ws.evaluate("document.getElementById('play').click()")
            time.sleep(2)
            after = ws.evaluate("document.getElementById('reactive-stats').textContent")
            ws.evaluate("document.getElementById('play').click()")
            if before == after:
                raise RuntimeError(f"Playback did not advance: {before}")
            playback_checked = True
        result = ws.call("Page.captureScreenshot", {"format": "png", "captureBeyondViewport": False})
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_bytes(base64.b64decode(result["data"]))
        print(json.dumps({
            "output": str(args.output),
            "ready": ws.evaluate("document.body.dataset.ready"),
            "title": ws.evaluate("document.title"),
            "time": ws.evaluate("document.getElementById('time').textContent"),
            "bytes": args.output.stat().st_size,
        }, ensure_ascii=False))
        ws.close()
    finally:
        chrome.terminate()
        chrome.wait(timeout=10)
        profile.cleanup()
        server.shutdown()


if __name__ == "__main__":
    main()
