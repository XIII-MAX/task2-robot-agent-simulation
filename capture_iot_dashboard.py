import argparse
import io
import json
import subprocess
import time
import urllib.request
from pathlib import Path

from PIL import Image
from capture_3dgs_demo import WebSocket, wait_for_debugger

ROOT = Path(__file__).resolve().parent


def state():
    for attempt in range(5):
        try:
            with urllib.request.urlopen("http://127.0.0.1:18600/api/state", timeout=10) as response:
                return json.loads(response.read().decode())
        except Exception:
            if attempt == 4:
                raise
            time.sleep(.3)


def main(output, max_seconds):
    output.parent.mkdir(parents=True, exist_ok=True)
    ffmpeg = ROOT / "external/python_deps/imageio_ffmpeg/binaries/ffmpeg-linux-x86_64-v9.0.2"
    process = subprocess.Popen([str(ffmpeg), "-y", "-f", "rawvideo", "-vcodec", "rawvideo", "-pix_fmt", "rgb24",
        "-s", "1920x1080", "-r", "2", "-i", "-", "-an", "-vcodec", "libx264", "-preset", "fast", "-crf", "19",
        "-pix_fmt", "yuv420p", "-r", "10", "-movflags", "+faststart", str(output)], stdin=subprocess.PIPE,
        stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    profile = Path("/tmp/iot-dashboard-profile")
    chrome = subprocess.Popen(["/opt/google/chrome/google-chrome", "--headless", "--no-sandbox",
        "--disable-dev-shm-usage", "--enable-unsafe-swiftshader", "--hide-scrollbars", "--window-size=1920,1080",
        "--remote-debugging-port=9445", f"--user-data-dir={profile}", "http://127.0.0.1:18600"],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    count = 0
    started = time.time()
    try:
        ws = WebSocket(wait_for_debugger(9445))
        ws.call("Page.enable")
        ws.call("Runtime.enable")
        time.sleep(2)
        ws.evaluate("document.getElementById('query').value='查找当前可执行低空搜索的设备';document.querySelector('button').click()")
        time.sleep(1)
        ws.evaluate("document.getElementById('dispatchBtn').click()")
        while time.time()-started < max_seconds:
            data = ws.call("Page.captureScreenshot", {"format": "jpeg", "quality": 88})["data"]
            import base64
            image = Image.open(io.BytesIO(base64.b64decode(data))).convert("RGB")
            process.stdin.write(image.tobytes())
            count += 1
            if count == 20:
                image.save(str(output.with_suffix(".png")))
            if count % 10 == 0:
                current = state()
                if current["tasks"] and all(t["status"] == "completed" for t in current["tasks"]):
                    if count >= 40:
                        break
            time.sleep(.5)
        current = state()
        completed = bool(current["tasks"]) and all(t["status"] == "completed" for t in current["tasks"])
        data = ws.call("Page.captureScreenshot", {"format": "png"})["data"]
        output.with_suffix(".png").write_bytes(base64.b64decode(data))
        query_text = ws.evaluate("document.getElementById('results').textContent")
        ws.close()
    finally:
        chrome.terminate()
        chrome.wait(timeout=10)
        process.stdin.close()
    code = process.wait()
    if code:
        raise RuntimeError(process.stderr.read().decode()[-3000:])
    probe = subprocess.run([str(ffmpeg), "-v", "error", "-i", str(output), "-f", "null", "-"], capture_output=True, text=True)
    if probe.returncode or probe.stderr:
        raise RuntimeError(probe.stderr)
    manifest = {"video": str(output), "frames": count, "fps": 2, "completed": completed,
                "duration_seconds": count/2, "query_result": query_text,
                "source": "real_browser_interaction_live_agents_and_sensors"}
    output.with_suffix(".json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2))
    print(json.dumps(manifest, ensure_ascii=False, indent=2))
    if not completed:
        raise RuntimeError("recorded mission did not complete")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    parser.add_argument("--max-seconds", type=int, default=210)
    args = parser.parse_args()
    main(args.output, args.max_seconds)
