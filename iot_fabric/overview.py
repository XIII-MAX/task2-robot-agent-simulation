import math
from PIL import Image, ImageDraw, ImageFont

FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"


def font(size):
    return ImageFont.truetype(FONT, size)


def render_overview(manifest, snapshots, image_path):
    image = Image.open(image_path).convert("RGB").resize((1240, 698), Image.Resampling.LANCZOS)
    draw = ImageDraw.Draw(image)
    center = manifest["coordinate_transform"]["center"]
    scale = manifest["coordinate_transform"]["scale"]
    agents = {a["id"]: a for s in snapshots[-1]["agents"].values() for a in [s["agent"]]}

    def project(point, z=0):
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
        return ((640+640*(dx*right[0]+dy*right[1])/depth)*1240/1280,
                (360-640*(dx*up[0]+dy*up[1]+dz*up[2])/depth)*698/720)

    def drone(x, y, label):
        for dx, dy in [(-35,-20),(35,-20),(-35,20),(35,20)]:
            draw.line((x,y,x+dx,y+dy), fill="#ffe16a", width=5)
            draw.ellipse((x+dx-11,y+dy-6,x+dx+11,y+dy+6), outline="#ffe16a", width=3)
        draw.rounded_rectangle((x-28,y-11,x+28,y+11), radius=7, fill="#153f59", outline="#ffe16a", width=3)
        draw.text((x-19,y-10), label, font=font(17), fill="#ffffff")

    for agent_id, state in agents.items():
        points = []
        for snapshot in snapshots[-14:]:
            agent = next(a for a in snapshot["environment"]["agents"] if a["id"] == agent_id)
            point = project([agent["x"], agent["y"]], 45 if agent_id.startswith("U") else 0)
            if point and 0 <= point[0] < 1240 and 0 <= point[1] < 698:
                points.append(point)
        if len(points) > 1:
            draw.line(points, fill="#ffe16a" if agent_id.startswith("U") else "#50e6ff", width=4)
    for agent in snapshots[-1]["environment"]["agents"]:
        agent_id = agent["id"]
        point = project([agent["x"], agent["y"]], 45 if agent_id.startswith("U") else 0)
        if not point:
            continue
        state = agents[agent_id]
        task = state.get("current_task")
        action = task["action"] if task else "待命"
        if agent_id.startswith("U"):
            x = min(1170, max(55, point[0]))
            y = min(620, max(60, point[1]))
            ground = project([agent["x"], agent["y"]], 0)
            if ground and (point[1] < 45 or point[1] > 650):
                draw.line((x,y,ground[0],ground[1]), fill="#ffe16a", width=2)
            drone(x, y, agent_id)
            draw.text((x+43,y+12), "45m · "+action, font=font(17), fill="#ffe16a", stroke_width=2, stroke_fill="#07111f")
        else:
            x, y = point
            draw.rounded_rectangle((x-17,y-10,x+17,y+10), radius=4, fill="#50e6ff", outline="#07111f", width=2)
            draw.text((x+21,y-13), agent_id+" · "+action, font=font(20), fill="#50e6ff", stroke_width=2, stroke_fill="#07111f")
    for obj in snapshots[-1]["environment"]["objects"]:
        point = project([obj["x"], obj["y"]], 0)
        if point:
            x, y = point
            draw.ellipse((x-17,y-17,x+17,y+17), outline="#ff6060", width=4)
            draw.text((x+21,y-13), obj["id"], font=font(22), fill="#ff7070", stroke_width=2, stroke_fill="#07111f")
    draw.rectangle((0,0,1240,43), fill="#07111fdd")
    draw.text((18,7), "全局俯视 · 120米单街区 · 真实场景与设备状态", font=font(23), fill="#d8f4ff")
    draw.text((18,658), "青色：地面Agent　黄色：空中Agent　红色：待援人员　无人机外观为状态可视化", font=font(20), fill="#e1f3ff", stroke_width=2, stroke_fill="#07111f")
    return image
