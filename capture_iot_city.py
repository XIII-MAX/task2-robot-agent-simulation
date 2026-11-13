import argparse
import json
import math
import subprocess
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"


def font(size):
    return ImageFont.truetype(FONT, size)


def fit(image, size):
    return image.resize(size, Image.Resampling.LANCZOS).convert("RGB")


def main(run_dir, output, include_live=False, overview_mode=False):
    run = Path(run_dir)
    summary = json.loads((run / "summary.json").read_text())
    snapshots = [json.loads(line) for line in (run / "snapshots.jsonl").read_text().splitlines()]
    manifest = json.loads((run / "simulation_manifest.json").read_text())
    if include_live and (run / "live_snapshots.jsonl").exists():
        snapshots = [json.loads(line) for line in (run / "live_snapshots.jsonl").read_text().splitlines()]
        summary["ticks"] = max(s["environment"]["tick"] for s in snapshots)
    else:
        snapshots = [s for s in snapshots if s["environment"]["tick"] <= summary["ticks"]]
    discovery_path = run / "discovery_query.json"
    discovery = json.loads(discovery_path.read_text()) if discovery_path.exists() else {"results": []}
    discovery_tick = min((r["tick"] for r in discovery["results"]), default=10**9)
    evidence_path = next((Path(r["camera_evidence"]["image_path"]) for r in discovery["results"] if "camera_evidence" in r), None)
    output.parent.mkdir(parents=True, exist_ok=True)
    ffmpeg = ROOT / "external/python_deps/imageio_ffmpeg/binaries/ffmpeg-linux-x86_64-v9.0.2"
    process = subprocess.Popen([str(ffmpeg), "-y", "-f", "rawvideo", "-vcodec", "rawvideo", "-pix_fmt", "rgb24",
        "-s", "1920x1080", "-r", "10", "-i", "-", "-an", "-vcodec", "libx264", "-preset", "medium",
        "-crf", "18", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(output)], stdin=subprocess.PIPE)
    count = 0
    preview_saved = False

    def emit(image, repeats=1, preview=False):
        nonlocal count, preview_saved
        data = image.tobytes()
        for _ in range(repeats):
            process.stdin.write(data)
            count += 1
        if preview and not preview_saved:
            image.save(str(Path(output).with_suffix(".png")))
            preview_saved = True

    def project(point, z=0):
        scale = manifest["coordinate_transform"]["scale"]
        cx, cy = manifest["coordinate_transform"]["center"]
        dx = (point[0]-100)*scale+66
        dy = (point[1]-100)*scale+66
        dz = z-75
        yaw, pitch = math.radians(45), math.radians(-48)
        forward = (math.cos(yaw)*math.cos(pitch), math.sin(yaw)*math.cos(pitch), math.sin(pitch))
        right = (-math.sin(yaw), math.cos(yaw), 0)
        up = (-math.sin(pitch)*math.cos(yaw), -math.sin(pitch)*math.sin(yaw), math.cos(pitch))
        depth = dx*forward[0]+dy*forward[1]+dz*forward[2]
        if depth <= .1:
            return None
        return (640+640*(dx*right[0]+dy*right[1])/depth,
                360-640*(dx*up[0]+dy*up[1]+dz*up[2])/depth)

    def drone_icon(draw, center, label, color="#55e7ff"):
        x, y = center
        for dx, dy in [(-48,-25),(48,-25),(-48,25),(48,25)]:
            draw.line((x,y,x+dx,y+dy), fill=color, width=7)
            draw.ellipse((x+dx-15,y+dy-8,x+dx+15,y+dy+8), outline=color, width=4)
        draw.rounded_rectangle((x-37,y-14,x+37,y+14), radius=10, fill="#153f59", outline=color, width=4)
        draw.text((x-25,y-12), label, font=font(20), fill="#e8fbff")

    def overview_scene(snapshot, image_path):
        image = Image.open(image_path).convert("RGB").resize((1240,698), Image.Resampling.LANCZOS)
        draw = ImageDraw.Draw(image)
        def screen(point, z=0):
            pixel = project(point, z)
            return None if pixel is None else (pixel[0]*1240/1280, pixel[1]*698/720)
        for agent_id in [a["id"] for a in snapshot["environment"]["agents"]]:
            points = []
            for past in history[-14:]:
                past_agent = next(a for a in past["environment"]["agents"] if a["id"] == agent_id)
                point = screen([past_agent["x"], past_agent["y"]], 45 if agent_id.startswith("U") else 0)
                if point and 0 <= point[0] < 1240 and 0 <= point[1] < 698:
                    points.append(point)
            if len(points) > 1:
                draw.line(points, fill="#ffe16a" if agent_id.startswith("U") else "#50e6ff", width=4)
        for agent in snapshot["environment"]["agents"]:
            point = screen([agent["x"], agent["y"]], 45 if agent["id"].startswith("U") else 0)
            if not point:
                continue
            if agent["id"].startswith("U"):
                ground_point = screen([agent["x"], agent["y"]], 0)
                x = min(1170, max(70, point[0]))
                y = min(620, max(70, point[1]))
                if ground_point and (point[1] < 45 or point[1] > 650):
                    draw.line((x,y,ground_point[0],ground_point[1]), fill="#ffe16a", width=2)
                drone_icon(draw, (x,y), agent["id"], "#ffe16a")
                draw.text((x+60,y+12), "45m", font=font(18), fill="#ffe16a", stroke_width=2, stroke_fill="#07111f")
            else:
                x,y = point
                draw.rounded_rectangle((x-19,y-11,x+19,y+11), radius=4, fill="#50e6ff", outline="#07111f", width=2)
                draw.text((x+23,y-14), agent["id"], font=font(25), fill="#50e6ff", stroke_width=2, stroke_fill="#07111f")
        for obj in snapshot["environment"]["objects"]:
            point = screen([obj["x"], obj["y"]], 0)
            if point:
                x,y = point
                draw.ellipse((x-18,y-18,x+18,y+18), outline="#ff6060", width=5)
                draw.text((x+23,y-14), obj["id"], font=font(24), fill="#ff7070", stroke_width=2, stroke_fill="#07111f")
        draw.rectangle((0,0,1240,43), fill="#07111fdd")
        draw.text((18,7), "全局俯视 · 120米单街区 · 真实场景与设备状态", font=font(23), fill="#d8f4ff")
        draw.text((18,658), "青色：地面车辆　黄色：空中节点　红色：待援人员　无人机外观为状态可视化", font=font(20), fill="#e1f3ff", stroke_width=2, stroke_fill="#07111f")
        return image

    def director_scene(snapshot, image_path):
        image = Image.open(image_path).convert("RGB").resize((1240,698), Image.Resampling.LANCZOS)
        draw = ImageDraw.Draw(image)
        candidates = [(a,s) for a,s in snapshot["agents"].items() if s.get("current_task")]
        ground = next(((a,s) for a,s in candidates if a.startswith("G")), None)
        focus_id, focus_state = ground or (candidates[0] if candidates else ("G2", snapshot["agents"]["G2"]))
        task = focus_state.get("current_task")
        action = task["action"] if task else "completed"
        draw.rectangle((0,0,1240,43), fill="#07111fdd")
        draw.text((18,7), f"近景跟随 · {focus_id} 正在执行 {action} · 真实传感器帧", font=font(23), fill="#d8f4ff")
        if focus_id.startswith("U"):
            drone_icon(draw, (620,350), focus_id)
            draw.text((505,405), "无人机外观为状态可视化", font=font(21), fill="#e8fbff", stroke_width=2, stroke_fill="#07111f")
        return image

    def dynamic_scene(snapshot, image_path):
        tick = snapshot["environment"]["tick"]
        source = Image.open(image_path).convert("RGB")
        candidates = [(a, s) for a, s in snapshot["agents"].items() if s.get("current_task")]
        ground = next(((a, s) for a, s in candidates if a.startswith("G")), None)
        focus_id, focus_state = ground or (candidates[0] if candidates else ("U1", snapshot["agents"]["U1"]))
        task = focus_state.get("current_task") or next((t for t in snapshot["agents"][summary["coordinator"]]["task_records"] if t["action"] == "rescue"), None)
        if not candidates and task and task.get("completion_agent"):
            focus_id = task["completion_agent"]
            focus_state = snapshot["agents"][focus_id]
        agent = next(a for a in snapshot["environment"]["agents"] if a["id"] == focus_id)
        if focus_id.startswith("G") or not task:
            center = project([agent["x"], agent["y"]], 0)
            crop_w, crop_h = 520, 330
        else:
            center = project(task["target"], 0)
            crop_w, crop_h = 760, 430
        center = center or (640, 360)
        left = max(0, min(1280-crop_w, int(center[0]-crop_w/2)))
        top = max(0, min(720-crop_h, int(center[1]-crop_h/2)))
        image = source.crop((left, top, left+crop_w, top+crop_h)).resize((1240, 698), Image.Resampling.LANCZOS)
        draw = ImageDraw.Draw(image)
        def screen(point, z=0):
            pixel = project(point, z)
            if pixel is None:
                return None
            return ((pixel[0]-left)*1240/crop_w, (pixel[1]-top)*698/crop_h)
        focused_positions = [s for s in history[-16:] if s["environment"]["agents"]]
        points = []
        for past in focused_positions:
            past_agent = next(a for a in past["environment"]["agents"] if a["id"] == focus_id)
            point = screen([past_agent["x"], past_agent["y"]], 45 if focus_id.startswith("U") else 0)
            if point and 0 <= point[0] < 1240 and 0 <= point[1] < 698:
                points.append(point)
        if len(points) > 1:
            draw.line(points, fill="#50e6ff", width=5)
        for other in snapshot["environment"]["agents"]:
            p = screen([other["x"], other["y"]], 45 if other["id"].startswith("U") else 0)
            if not p or not (12 <= p[0] < 1228 and 20 <= p[1] < 678):
                continue
            color = "#ffe16a" if other["id"].startswith("U") else "#50e6ff"
            draw.ellipse((p[0]-10, p[1]-10, p[0]+10, p[1]+10), fill=color, outline="#07111f", width=3)
            draw.text((p[0]+14, p[1]-14), other["id"], font=font(23), fill=color, stroke_width=2, stroke_fill="#07111f")
        if tick >= discovery_tick:
            for obj in snapshot["environment"]["objects"]:
                p = screen([obj["x"], obj["y"]], 0)
                if p and 20 <= p[0] < 1220 and 20 <= p[1] < 678:
                    draw.ellipse((p[0]-18, p[1]-18, p[0]+18, p[1]+18), outline="#ff6060", width=5)
                    draw.text((p[0]+23, p[1]-15), obj["id"], font=font(24), fill="#ff7070", stroke_width=2, stroke_fill="#07111f")
        action = task["action"] if task else "idle"
        draw.rectangle((0, 0, 1240, 43), fill="#07111fdd")
        draw.text((18, 7), f"数字跟随放大 · {focus_id} 正在执行 {action} · 真实传感器帧", font=font(23), fill="#d8f4ff")
        return image

    def render(snapshot=None, intro=False, final=False):
        tick = snapshot["environment"]["tick"] if snapshot else 0
        if final:
            phase = "闭环完成：人员已救援，结果已回流"
        elif intro:
            phase = "小场景协同搜救：从一次实时查询开始"
        elif tick < discovery_tick:
            phase = "分区搜索：开局没有全局人员答案"
        elif any(t["action"] == "rescue" and t["status"] == "completed" for t in snapshot["agents"][summary["coordinator"]]["task_records"]):
            phase = "地面救援完成：查询任务状态"
        elif any(t["action"] == "rescue" for t in snapshot["agents"][summary["coordinator"]]["task_records"]):
            phase = "地面接手：核验并执行救援"
        else:
            phase = "空中发现：局部观测与相机证据回流"
        canvas = Image.new("RGB", (1920, 1080), "#07111f")
        draw = ImageDraw.Draw(canvas)
        draw.text((38, 25), "智联网协同搜索与任务编排", font=font(42), fill="#eef7ff")
        draw.text((40, 84), "单街区 120 米 · 2 个地面 Agent + 2 个空中 Agent · 1 名待援人员", font=font(24), fill="#93b4cf")
        image_path = run / "city_overview.png" if intro else run / "frames" / f"city_{tick:04d}.png"
        director_path = run / "director_frames" / f"director_{tick:04d}.png"
        if not intro and not director_path.exists() and list((run / "director_frames").glob("director_*.png")):
            director_path = min((run / "director_frames").glob("director_*.png"), key=lambda p: abs(int(p.stem.split("_")[-1])-tick))
        if not image_path.exists():
            candidates = sorted((run / "frames").glob("city_*.png"))
            image_path = min(candidates, key=lambda p: abs(int(p.stem.split("_")[-1]) - tick))
        scene = fit(Image.open(image_path), (1240, 698)) if intro else overview_scene(snapshot, image_path) if overview_mode else director_scene(snapshot, director_path) if director_path.exists() else dynamic_scene(snapshot, image_path)
        canvas.paste(scene, (35, 137))
        if intro:
            draw.rectangle((35, 137, 1240, 178), fill="#07111fdd")
            draw.text((53, 145), "真实渲染场景（设备编号为仿真调试标记）", font=font(20), fill="#c9e9ff")
        draw.rectangle((35, 850, 1275, 1015), fill="#0d2437")
        draw.text((58, 875), phase, font=font(31), fill="#67e1bd")
        draw.text((58, 928), f"仿真节拍 {tick}　|　开局查询 4/4 设备应答、0 个已知人员线索", font=font(22), fill="#b6cee1")
        draw.text((58, 968), "查询经协调 Agent 分发；设备只上报本地感知和状态", font=font(21), fill="#8faec8")
        draw.rounded_rectangle((1305, 137, 1885, 1015), radius=14, fill="#0d1e30", outline="#31536e", width=2)
        draw.text((1330, 160), "当前协同状态", font=font(29), fill="#eef7ff")
        if snapshot:
            records = snapshot["agents"][summary["coordinator"]]["task_records"]
            done = sum(t["status"] == "completed" for t in records)
            draw.text((1330, 207), f"任务进度  {done}/{len(records)}", font=font(27), fill="#74dcff")
            labels = {"search": "分区搜索", "verify": "目标核验", "rescue": "地面救援"}
            for index, task in enumerate(records):
                y = 260 + index * 54
                color = "#5bdfb0" if task["status"] == "completed" else "#f4c36a" if task["status"] != "pending" else "#7992aa"
                draw.ellipse((1332, y+7, 1345, y+20), fill=color)
                draw.text((1357, y), labels[task["action"]] + " · " + task["id"], font=font(20), fill=color)
            y = 260 + len(records) * 54 + 16
            draw.text((1330, y), "设备实时位置与角色", font=font(23), fill="#b8d5e9")
            for agent in snapshot["environment"]["agents"]:
                y += 43
                state = snapshot["agents"][agent["id"]]
                role = "总协调" if state["role_level"] == 3 else "区域负责" if state["role_level"] == 2 else "小组负责" if state["role_level"] == 1 else "执行设备"
                draw.text((1332, y), f"{agent['id']}  {role}  ({agent['x']:.0f}, {agent['y']:.0f})  {agent['energy']:.0f}%", font=font(19), fill="#9fc4dd")
        current_evidence_path = evidence_path
        air_candidates = list((run / "air_frames").glob("air_*.png"))
        ground_candidates = list((run / "ground_frames").glob("ground_*.png"))
        if not intro and (air_candidates or ground_candidates or (current_evidence_path and current_evidence_path.exists())):
            y = 700
            if air_candidates:
                air_path = min(air_candidates, key=lambda p: abs(int(p.stem.split("_")[-1])-tick))
                air_agent = "U2" if tick % 12 == 0 else "U1"
                draw.text((1330, y), air_agent+" 第一视角", font=font(21), fill="#74dcff")
                canvas.paste(fit(Image.open(air_path), (255,146)), (1330, y+40))
            if ground_candidates:
                ground_path = min(ground_candidates, key=lambda p: abs(int(p.stem.split("_")[-1])-tick))
                draw.text((1595, y), "G2 第一视角", font=font(21), fill="#74dcff")
                canvas.paste(fit(Image.open(ground_path), (255,146)), (1595, y+40))
            if not air_candidates and current_evidence_path and current_evidence_path.exists():
                draw.text((1330, y), "空中回传 RGB", font=font(21), fill="#74dcff")
                canvas.paste(fit(Image.open(current_evidence_path), (520,146)), (1330, y+40))
            draw.text((1330, y+205), "真实设备相机帧 · 空中与地面双视角", font=font(18), fill="#9db9cf")
        return canvas

    intro = render(intro=True)
    emit(intro, 30)
    history = []
    for snapshot in snapshots:
        history.append(snapshot)
        is_final = snapshot is snapshots[-1] and summary.get("completed")
        image = render(snapshot, final=is_final)
        emit(image, 3, preview=is_final)
    final = render(snapshots[-1], final=True)
    emit(final, 50, preview=True)
    process.stdin.close()
    code = process.wait()
    if code:
        raise RuntimeError(f"ffmpeg exited {code}")
    probe = subprocess.run([str(ffmpeg), "-v", "error", "-i", str(output), "-f", "null", "-"], capture_output=True, text=True)
    if probe.returncode or probe.stderr:
        raise RuntimeError(probe.stderr)
    manifest = {"video": str(output), "frames": count, "fps": 10, "duration_seconds": count/10,
                "scene_source": "actual_simulator_sensor_frames", "postprocessing": "overview_sensor_frames_agent_visualization_and_protocol_status",
                "summary": summary}
    Path(output).with_suffix(".json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2))
    print(json.dumps(manifest, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("run_dir")
    parser.add_argument("output", type=Path)
    parser.add_argument("--include-live", action="store_true")
    parser.add_argument("--overview", action="store_true")
    args = parser.parse_args()
    main(args.run_dir, args.output, args.include_live, args.overview)
