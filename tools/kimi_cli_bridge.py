from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import concurrent.futures
import json
import os
import subprocess
import uuid

KIMI_CLI = os.environ.get("KIMI_CLI", str(Path.home() / ".kimi-code/bin/kimi"))
pool = concurrent.futures.ThreadPoolExecutor(max_workers=3)


class Handler(BaseHTTPRequestHandler):
    def do_POST(self):
        try:
            body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", "0"))))
            prompt = "\n".join(m.get("role", "user") + "：" + m.get("content", "") for m in body.get("messages", []))
            prompt += "\n这是纯文本协议调用。不要使用工具，不要修改文件，只返回请求中要求的JSON。"
            future = pool.submit(subprocess.run, [KIMI_CLI, "-p", prompt, "--output-format", "text"],
                                 capture_output=True, text=True, timeout=150, cwd=os.getcwd())
            result = future.result(timeout=155)
            if result.returncode:
                raise RuntimeError(result.stderr[-500:])
            content = result.stdout.strip()
            response = {"id": "kimi-cli-" + uuid.uuid4().hex, "model": "local-kimi-code-cli",
                        "choices": [{"message": {"role": "assistant", "content": content}}], "usage": {}}
            data = json.dumps(response).encode()
            self.send_response(200)
        except Exception as exc:
            data = json.dumps({"error": {"message": str(exc)}}).encode()
            self.send_response(500)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, *args):
        pass


if __name__ == "__main__":
    ThreadingHTTPServer(("127.0.0.1", 18777), Handler).serve_forever()
