import argparse
import math
import threading

from closed_loop_v2.common import JsonlLog, start_http_server


class PersistentWorldModel:
    def __init__(self, port, log_dir):
        self.port = port
        self.log = JsonlLog(f"{log_dir}/world_model.jsonl")
        self.prediction_log = JsonlLog(f"{log_dir}/predictions.jsonl")
        self.calibration_log = JsonlLog(f"{log_dir}/calibration.jsonl")
        self.lock = threading.RLock()
        self.state_version = 0
        self.model_version = 1
        self.agents = {}
        self.persons = {}
        self.obstacles = {}
        self.tasks = {}
        self.speed = {"ground": 7.0, "aerial": 12.0}
        self.calibration_count = {"ground": 0, "aerial": 0}
        self.prediction_errors = []
        self.simulation_count = 0

    def handle(self, method, path, payload):
        with self.lock:
            if path == "/health":
                return 200, {"ok": True, "service": "world_model", "model_version": self.model_version}
            if path == "/observation" and method == "POST":
                return 200, self.observe(payload)
            if path == "/feedback" and method == "POST":
                return 200, self.calibrate(payload)
            if path == "/task_event" and method == "POST":
                return 200, self.task_event(payload)
            if path == "/simulate" and method == "POST":
                return 200, self.simulate(payload)
            if path == "/snapshot" and method == "GET":
                return 200, self.snapshot()
            return 404, {"error": "not_found"}

    def observe(self, payload):
        agent = payload["agent"]
        self.agents[agent["id"]] = dict(agent)
        self.agents[agent["id"]]["last_observation_tick"] = payload["tick"]
        for person in payload.get("persons", []):
            known = self.persons.setdefault(person["id"], {})
            known.update(person)
            known["source_agent"] = agent["id"]
            known["observed_tick"] = payload["tick"]
            known["status"] = "observed"
        for obstacle in payload.get("obstacles", []):
            self.obstacles[obstacle["id"]] = dict(obstacle)
        self.state_version += 1
        self.log.write(event="observation", tick=payload["tick"], agent_id=agent["id"],
                       state_version=self.state_version,
                       observed_persons=[p["id"] for p in payload.get("persons", [])],
                       observed_obstacles=[o["id"] for o in payload.get("obstacles", [])])
        return {"state_version": self.state_version, "known_persons": len(self.persons)}

    def calibrate(self, payload):
        distance = float(payload.get("distance", 0))
        duration = float(payload.get("duration", 1))
        if distance <= 0.5 or duration <= 0 or not payload.get("active", True):
            return {"model_version": self.model_version, "calibrated": False}
        kind = payload["kind"]
        measured = distance / duration
        predicted = self.speed[kind]
        alpha = 0.06
        self.speed[kind] = max(2.0, min(24.0, (1-alpha)*predicted + alpha*measured))
        self.calibration_count[kind] += 1
        self.model_version += 1
        error = measured - predicted
        self.prediction_errors.append(abs(error))
        self.calibration_log.write(
            event="model_calibrated", tick=payload["tick"], agent_id=payload["agent_id"],
            kind=kind, measured_speed=measured, previous_speed=predicted,
            calibrated_speed=self.speed[kind], absolute_error=abs(error),
            model_version=self.model_version)
        return {"model_version": self.model_version, "calibrated": True,
                "speed": self.speed[kind]}

    def task_event(self, payload):
        task = payload.get("task")
        if task:
            self.tasks[task["id"]] = dict(task)
        person_id = payload.get("person_id")
        if person_id and person_id in self.persons:
            if payload.get("status") == "verified":
                self.persons[person_id]["verified"] = True
                self.persons[person_id]["status"] = "verified"
            if payload.get("status") == "rescued":
                self.persons[person_id]["rescued"] = True
                self.persons[person_id]["status"] = "rescued"
        self.log.write(event="task_event", tick=payload.get("tick"),
                       task_id=payload.get("task_id"), status=payload.get("status"),
                       person_id=person_id)
        return {"ok": True}

    def travel_estimate(self, agent, task):
        distance = math.hypot(agent["x"]-task["target"][0], agent["y"]-task["target"][1])
        speed = self.speed[agent["kind"]]
        eta = distance / max(speed, 0.1)
        obstacles = []
        if agent["kind"] == "ground":
            for obstacle in self.obstacles.values():
                if self.segment_hits_rect((agent["x"], agent["y"]), task["target"], obstacle):
                    eta += 18
                    obstacles.append(obstacle["id"])
        base_duration = {"search": 42, "verify": 2, "rescue": 4}[task["kind"]]
        eta += base_duration * (1 + 0.06 * task.get("waypoint_index", 0))
        samples = max(0, self.calibration_count[agent["kind"]])
        uncertainty = 1.0 / math.sqrt(1 + samples / 8)
        return eta, distance, obstacles, uncertainty

    @staticmethod
    def segment_hits_rect(start, end, rect):
        for i in range(21):
            t = i / 20
            x = start[0] + (end[0]-start[0])*t
            y = start[1] + (end[1]-start[1])*t
            if rect["x1"] <= x <= rect["x2"] and rect["y1"] <= y <= rect["y2"]:
                return True
        return False

    def simulate(self, payload):
        tasks = {t["id"]: t for t in payload["tasks"]}
        evaluations = []
        for candidate in payload["candidates"]:
            agent_finish = {agent_id: 0.0 for agent_id in self.agents}
            agent_cost = {agent_id: 0.0 for agent_id in self.agents}
            details = []
            risk = 0.0
            for task_id, agent_id in candidate["assignments"].items():
                if agent_id not in self.agents or task_id not in tasks:
                    risk += 1000
                    continue
                agent, task = self.agents[agent_id], tasks[task_id]
                eta, distance, obstacles, uncertainty = self.travel_estimate(agent, task)
                if not agent.get("active", True):
                    risk += 500
                if task["kind"] == "rescue" and agent["kind"] != "ground":
                    risk += 1000
                finish = eta
                agent_finish[agent_id] = max(agent_finish[agent_id], finish)
                agent_cost[agent_id] += eta
                risk += uncertainty * eta * 0.08 + len(obstacles) * 4
                details.append({"task_id": task_id, "agent_id": agent_id, "eta": eta,
                                "distance": distance, "predicted_obstacles": obstacles,
                                "uncertainty": uncertainty})
            makespan = max(agent_finish.values(), default=0)
            total = sum(agent_cost.values())
            score = makespan + 0.12 * total + risk
            evaluations.append({"candidate_id": candidate["id"], "score": score,
                                "makespan": makespan, "total_travel_cost": total,
                                "risk": risk, "assignments": candidate["assignments"],
                                "details": details})
        evaluations.sort(key=lambda x: x["score"])
        self.simulation_count += 1
        record = {"event": "counterfactual_simulation", "tick": payload["tick"],
                  "simulation_id": self.simulation_count, "state_version": self.state_version,
                  "model_version": self.model_version, "speed": dict(self.speed),
                  "candidate_count": len(evaluations), "evaluations": evaluations}
        self.prediction_log.write(**record)
        return {"simulation_id": self.simulation_count, "state_version": self.state_version,
                "model_version": self.model_version, "evaluations": evaluations}

    def snapshot(self):
        return {"state_version": self.state_version, "model_version": self.model_version,
                "agents": list(self.agents.values()), "persons": list(self.persons.values()),
                "obstacles": list(self.obstacles.values()), "tasks": list(self.tasks.values()),
                "speed": self.speed, "calibration_count": self.calibration_count,
                "simulation_count": self.simulation_count,
                "mean_absolute_speed_error": (sum(self.prediction_errors)/len(self.prediction_errors)
                                               if self.prediction_errors else None)}


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, required=True)
    parser.add_argument("--log-dir", required=True)
    args = parser.parse_args()
    app = PersistentWorldModel(args.port, args.log_dir)
    start_http_server(args.port, app).serve_forever()
