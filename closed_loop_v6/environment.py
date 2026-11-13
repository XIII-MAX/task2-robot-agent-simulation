import argparse
import math
from closed_loop_v4.environment import GenericEnvironment
from closed_loop_v2.common import start_http_server
from closed_loop_v5.scenarios import load_scenario


class NeighborEnvironment(GenericEnvironment):
    def __init__(self,*args,**kwargs):
        config = load_scenario(kwargs.get("scenario_name",args[2] if len(args)>2 else None))
        super().__init__(*args,scenario_config=config,**kwargs)
        self.scenario = config
        for agent,(x,y) in zip(self.agents.values(),self.scenario["starts"]):
            agent["x"],agent["y"] = x,y

    def handle(self, method, path, payload):
        if path == "/capture" and method == "POST":
            return 200, {"available": False, "evidence_type": "unavailable_in_generic_backend"}
        return super().handle(method, path, payload)

    def sense(self, agent_id):
        result = super().sense(agent_id)
        agent = self.agents[agent_id]
        radius = self.scenario["communication_radius"][agent["kind"]]
        nearby = []
        for other in self.agents.values():
            if other["id"] == agent_id or not other["active"]:
                continue
            distance = math.hypot(agent["x"]-other["x"],agent["y"]-other["y"])
            if distance <= radius:
                item = self.public_agent(other)
                item["distance"] = round(distance,4)
                nearby.append(item)
        result["nearby_agents"] = nearby
        result["communication_radius"] = radius
        return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port",type=int,required=True)
    parser.add_argument("--seed",type=int,required=True)
    parser.add_argument("--scenario",required=True)
    parser.add_argument("--condition",default="nominal")
    parser.add_argument("--log-dir",required=True)
    parser.add_argument("--backend",default="generic")
    args = parser.parse_args()
    app = NeighborEnvironment(args.port,args.seed,args.scenario,args.condition,args.log_dir)
    start_http_server(args.port,app).serve_forever()
