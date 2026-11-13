from closed_loop_v3.forecast import AssumedForecastModel


class DiverseForecastModel(AssumedForecastModel):
    def simulate(self,payload):
        tasks = {t["id"]:t for t in payload["tasks"]}
        evaluations = []
        for candidate in payload["candidates"]:
            finishes = {}
            details = []
            risk = 0
            probability = 1
            for task_id,agent_ids in candidate["assignments"].items():
                task = tasks[task_id]
                estimates = []
                for agent_id in agent_ids:
                    agent = self.agents[agent_id]
                    eta,distance,hazards,uncertainty,success = self.estimate(agent,task)
                    if task["action"] not in agent["capabilities"]:
                        risk += 1000
                        success = 0
                    estimates.append({"agent_id":agent_id,"eta":eta,"distance":distance,"hazards":hazards,
                                      "uncertainty":uncertainty,"success_probability":success})
                    finishes[agent_id] = max(finishes.get(agent_id,0),eta)
                    risk += uncertainty*eta*.08+len(hazards)*4
                    probability *= success
                eta = max(e["eta"] for e in estimates)
                details.append({"task_id":task_id,"agent_ids":agent_ids,"eta":eta,
                                "team_size":task.get("team_size",1),"members":estimates})
                if len(agent_ids) < task.get("team_size",1):
                    risk += 1000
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
    import argparse
    from closed_loop_v2.common import start_http_server
    from closed_loop_v4.scenarios import load_scenario
    parser = argparse.ArgumentParser()
    parser.add_argument("--port",type=int,required=True)
    parser.add_argument("--scenario",required=True)
    parser.add_argument("--log-dir",required=True)
    args = parser.parse_args()
    app = DiverseForecastModel(args.port,load_scenario(args.scenario),args.log_dir)
    start_http_server(args.port,app).serve_forever()
