import argparse
import math
import threading

from closed_loop_v2.common import JsonlLog, start_http_server


class AssumedForecastModel:
    def __init__(self,port,scenario,log_dir):
        self.port = port
        self.scenario = scenario
        self.log = JsonlLog(f"{log_dir}/forecast.jsonl")
        self.prediction_log = JsonlLog(f"{log_dir}/predictions.jsonl")
        self.calibration_log = JsonlLog(f"{log_dir}/calibration.jsonl")
        self.lock = threading.RLock()
        self.state_version = 0
        self.model_version = 1
        self.model_id = "assumed_future_model_v1"
        self.model_type = "explicit_assumption_not_trained"
        self.agents = {}
        self.objects = {}
        self.obstacles = {}
        self.speed = {"ground":7.0,"aerial":12.0}
        self.samples = {"ground":0,"aerial":0}
        self.simulations = 0

    def handle(self,method,path,payload):
        with self.lock:
            if path == "/health":
                return 200,{"ok":True,"model_id":self.model_id,"model_version":self.model_version}
            if path == "/observation" and method == "POST":
                self.agents[payload["agent"]["id"]] = payload["agent"]
                for obj in payload.get("objects",[]):
                    self.objects[obj["id"]] = dict(obj)
                for obstacle in payload.get("obstacles",[]):
                    self.obstacles[obstacle["id"]] = obstacle
                self.state_version += 1
                self.log.write(event="observation",tick=payload["tick"],agent_id=payload["agent"]["id"],
                               objects=[o["id"] for o in payload.get("objects",[])])
                return 200,{"state_version":self.state_version}
            if path == "/feedback" and method == "POST":
                if payload.get("distance",0) <= .5:
                    return 200,{"calibrated":False,"model_version":self.model_version}
                kind = payload["kind"]
                measured = payload["distance"]/payload.get("duration",1)
                previous = self.speed[kind]
                self.speed[kind] = max(2,min(24,.94*previous+.06*measured))
                self.samples[kind] += 1
                self.model_version += 1
                self.calibration_log.write(event="model_calibrated",tick=payload["tick"],
                    agent_id=payload["agent_id"],kind=kind,previous_speed=previous,
                    measured_speed=measured,calibrated_speed=self.speed[kind],model_version=self.model_version)
                return 200,{"calibrated":True,"model_version":self.model_version}
            if path == "/simulate" and method == "POST":
                return 200,self.simulate(payload)
            if path == "/snapshot":
                return 200,{"state_version":self.state_version,"model_version":self.model_version,
                    "model_id":self.model_id,"model_type":self.model_type,"agents":list(self.agents.values()),
                    "objects":list(self.objects.values()),"obstacles":list(self.obstacles.values()),
                    "speed":self.speed,"samples":self.samples,"simulations":self.simulations}
            return 404,{"error":"not_found"}

    def estimate(self,agent,task):
        distance = math.hypot(agent["x"]-task["target"][0],agent["y"]-task["target"][1])
        eta = distance/self.speed[agent["kind"]]
        hazards = []
        if agent["kind"] == "ground":
            for obstacle in self.obstacles.values():
                for i in range(21):
                    t = i/20
                    x = agent["x"]+(task["target"][0]-agent["x"])*t
                    y = agent["y"]+(task["target"][1]-agent["y"])*t
                    if obstacle["x1"] <= x <= obstacle["x2"] and obstacle["y1"] <= y <= obstacle["y2"]:
                        eta += 18
                        hazards.append(obstacle["id"])
                        break
        eta += self.scenario["action_durations"][task["action"]]
        uncertainty = 1/math.sqrt(1+self.samples[agent["kind"]]/8)
        success_probability = max(.55,.995-.12*uncertainty-.04*len(hazards))
        return eta,distance,hazards,uncertainty,success_probability

    def simulate(self,payload):
        tasks = {t["id"]:t for t in payload["tasks"]}
        evaluations = []
        for candidate in payload["candidates"]:
            finishes = {}
            details = []
            risk = 0
            probability = 1
            for task_id,agent_id in candidate["assignments"].items():
                agent,task = self.agents[agent_id],tasks[task_id]
                eta,distance,hazards,uncertainty,success = self.estimate(agent,task)
                if task["action"] not in agent["capabilities"]:
                    risk += 1000
                    success = 0
                finishes[agent_id] = max(finishes.get(agent_id,0),eta)
                risk += uncertainty*eta*.08+len(hazards)*4
                probability *= success
                details.append({"task_id":task_id,"agent_id":agent_id,"eta":eta,"distance":distance,
                                "hazards":hazards,"uncertainty":uncertainty,"success_probability":success})
            makespan = max(finishes.values(),default=0)
            total = sum(finishes.values())
            score = makespan+.12*total+risk+20*(1-probability)
            evaluations.append({"candidate_id":candidate["id"],"score":score,"makespan":makespan,
                "risk":risk,"success_probability":probability,"assignments":candidate["assignments"],"details":details})
        evaluations.sort(key=lambda e:e["score"])
        self.simulations += 1
        self.prediction_log.write(event="counterfactual_simulation",tick=payload["tick"],
            simulation_id=self.simulations,model_id=self.model_id,model_type=self.model_type,
            model_version=self.model_version,state_version=self.state_version,
            candidate_count=len(evaluations),evaluations=evaluations)
        return {"simulation_id":self.simulations,"model_id":self.model_id,"model_version":self.model_version,
                "evaluations":evaluations}


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port",type=int,required=True)
    parser.add_argument("--scenario",required=True)
    parser.add_argument("--log-dir",required=True)
    args = parser.parse_args()
    from closed_loop_v3.scenarios import load_scenario
    app = AssumedForecastModel(args.port,load_scenario(args.scenario),args.log_dir)
    start_http_server(args.port,app).serve_forever()
