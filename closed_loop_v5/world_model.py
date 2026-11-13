import math


class LayerWorldModel:
    def __init__(self,owner,layer,scenario,log,policy):
        self.owner = owner
        self.layer = layer
        self.scenario = scenario
        self.log = log
        self.policy = policy
        self.model_id = "assumed_future_model_v1"
        self.model_type = "explicit_assumption_not_trained"
        self.model_version = 1
        self.state_version = 0
        self.speed = {"ground":7.0,"aerial":12.0}
        self.samples = {"ground":0,"aerial":0}
        self.simulations = 0
        self.known_obstacles = {}

    def observe(self,agent,objects,obstacles):
        self.state_version += 1
        self.agent = dict(agent)
        for obstacle in obstacles:
            self.known_obstacles[obstacle["id"]] = dict(obstacle)

    def calibrate(self,kind,distance,tick):
        if distance <= .5:
            return
        measured = distance
        previous = self.speed[kind]
        self.speed[kind] = max(2,min(24,.94*previous+.06*measured))
        self.samples[kind] += 1
        self.model_version += 1
        self.log.write(event="layer_model_calibrated",tick=tick,owner=self.owner,layer=self.layer,
                       kind=kind,previous_speed=previous,measured_speed=measured,
                       calibrated_speed=self.speed[kind],model_version=self.model_version)

    def estimate(self,agent,task):
        target = task.get("waypoints",[task["target"]])[-1] if task.get("waypoints") else task["target"]
        distance = math.hypot(agent["x"]-target[0],agent["y"]-target[1])
        eta = distance/self.speed[agent["kind"]]
        hazards = []
        if agent["kind"] == "ground":
            for obstacle in self.known_obstacles.values():
                for index in range(21):
                    ratio = index/20
                    x = agent["x"]+(target[0]-agent["x"])*ratio
                    y = agent["y"]+(target[1]-agent["y"])*ratio
                    if obstacle["x1"] <= x <= obstacle["x2"] and obstacle["y1"] <= y <= obstacle["y2"]:
                        eta += 18
                        hazards.append(obstacle["id"])
                        break
        eta += self.scenario["action_durations"][task["action"]]
        uncertainty = 1/math.sqrt(1+self.samples[agent["kind"]]/8)
        success = max(.55,.995-.12*uncertainty-.04*len(hazards))
        return {"eta":eta,"distance":distance,"hazards":hazards,"uncertainty":uncertainty,
                "success_probability":success}

    def simulate(self,tick,candidates,agents,tasks):
        evaluations = []
        task_map = {t["id"]:t for t in tasks}
        for candidate in candidates:
            details,risk,probability = [],0,1
            for task_id,member_ids in candidate["assignments"].items():
                task = task_map[task_id]
                estimates = []
                for agent_id in member_ids:
                    estimate = self.estimate(agents[agent_id],task)
                    estimates.append({"agent_id":agent_id,**estimate})
                    risk += estimate["uncertainty"]*estimate["eta"]*self.policy.get("risk_weight",.08)
                    risk += len(estimate["hazards"])*4
                    probability *= estimate["success_probability"]
                details.append({"task_id":task_id,"agent_ids":member_ids,
                                "eta":max(e["eta"] for e in estimates),"members":estimates})
                required_size = task.get("team_size",1) if self.layer in ("device","team") else 1
                if len(member_ids) != required_size:
                    risk += 10000
            makespan = max((d["eta"] for d in details),default=0)
            total = sum(d["eta"] for d in details)
            score = makespan*self.policy.get("makespan_weight",1)+total*self.policy.get("total_weight",.12)+risk+20*(1-probability)
            evaluations.append({"candidate_id":candidate["id"],"score":score,"makespan":makespan,
                "risk":risk,"success_probability":probability,"assignments":candidate["assignments"],"details":details})
        evaluations.sort(key=lambda e:e["score"])
        self.simulations += 1
        self.log.write(event="layer_counterfactual_simulation",tick=tick,owner=self.owner,layer=self.layer,
                       simulation_id=self.simulations,model_id=self.model_id,model_type=self.model_type,
                       model_version=self.model_version,state_version=self.state_version,
                       candidate_count=len(evaluations),evaluations=evaluations)
        return evaluations
