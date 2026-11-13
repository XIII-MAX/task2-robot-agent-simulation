import copy
import json
from pathlib import Path
from closed_loop_v4.scenarios import SCENARIOS

DEFAULT_STARTS = [(70,70),(170,70),(270,70),(370,70),(570,70),(670,70),(770,70),(870,70)]
DEFAULT_STRATEGIES = ["nearest","type_fit","energy","balanced"]


def normalize(raw):
    scenario = copy.deepcopy(raw)
    if "actions" in scenario:
        specs = scenario["actions"]
        scenario["ground_actions"] = [name for name,spec in specs.items() if "ground" in spec["executors"]]
        scenario["aerial_actions"] = [name for name,spec in specs.items() if "aerial" in spec["executors"]]
        scenario["action_durations"] = {name:spec["duration"] for name,spec in specs.items()}
        scenario["team_sizes"] = {name:spec.get("team_size",1) for name,spec in specs.items() if spec.get("team_size",1)>1}
    else:
        specs = {name:{"duration":duration,"executors":[kind for kind,actions in
                    (("ground",scenario["ground_actions"]),("aerial",scenario["aerial_actions"])) if name in actions],
                    "preferred_kind":"aerial" if name in ("search","survey","inventory","inspect","verify") else "ground"}
                 for name,duration in scenario["action_durations"].items()}
        previous = None
        workflow = []
        initial_ids = {task["id"] for task in scenario.get("initial_tasks",[])}
        for action in scenario["chain"]:
            dependencies = ([previous] if previous else [])+scenario.get("extra_dependencies",{}).get(action,[])
            workflow.append({"id":action,"action":action,"depends_on":dependencies,
                             "terminal":action == scenario["chain"][-1]})
            previous = action
        scenario["object_workflow"] = workflow
        scenario["actions"] = specs
    scenario["action_specs"] = scenario["actions"]
    scenario.setdefault("initial_action",scenario["initial_tasks"][0]["action"])
    if "chain" not in scenario:
        ordered,workflow = [],{item["id"]:item for item in scenario["object_workflow"]}
        remaining = dict(workflow)
        while remaining:
            ready = [item for item in remaining.values() if all(dep not in remaining for dep in item.get("depends_on",[]))]
            if not ready: raise ValueError("object_workflow contains a dependency cycle")
            for item in sorted(ready,key=lambda item:item["id"]):
                ordered.append(item["action"]); remaining.pop(item["id"])
        scenario["chain"] = ordered
    scenario["object_terminal_actions"] = [item["action"] for item in scenario["object_workflow"] if item.get("terminal")]
    if not scenario["object_terminal_actions"]:
        scenario["object_terminal_actions"] = [scenario["object_workflow"][-1]["action"]]
    scenario.setdefault("allowed_strategies",DEFAULT_STRATEGIES)
    scenario.setdefault("target_overrides",{})
    scenario.setdefault("extra_dependencies",{})
    scenario.setdefault("starts",DEFAULT_STARTS)
    scenario.setdefault("buildings",[])
    scenario.setdefault("communication_radius",{"ground":350,"aerial":450})
    validate(scenario)
    return scenario


def validate(scenario):
    actions = set(scenario["ground_actions"]+scenario["aerial_actions"])
    workflow = scenario["object_workflow"]
    ids = {item["id"] for item in workflow}
    if len(ids) != len(workflow): raise ValueError("duplicate object workflow task id")
    for task in scenario["initial_tasks"]:
        if task["action"] not in actions: raise ValueError("undeclared initial action")
    for item in workflow:
        if item["action"] not in actions: raise ValueError("undeclared workflow action")
        if any(dep not in ids and dep not in {task["id"] for task in scenario["initial_tasks"]} for dep in item.get("depends_on",[])):
            raise ValueError("undeclared workflow dependency")
        default_size = scenario["action_specs"][item["action"]].get("team_size",1)
        if item.get("team_size",default_size) < 1: raise ValueError("invalid team size")
    if not workflow: raise ValueError("empty object workflow")


def load_scenario(name_or_path):
    if name_or_path in SCENARIOS:
        raw = copy.deepcopy(SCENARIOS[name_or_path])
        if raw["scenario_id"] == "city_rescue" and "initial_tasks" not in raw:
            initial = []
            for row in range(4):
                for col in range(2):
                    index = row*2+col
                    cx,cy = 250+500*col,125+250*row
                    initial.append({"id":f"S{index+1}","action":"search","target":[cx,cy],
                        "waypoints":[[cx-125,cy-65],[cx+125,cy-65],[cx-125,cy+65],[cx+125,cy+65]]})
            raw["initial_tasks"] = initial
    else:
        raw = json.loads(Path(name_or_path).read_text(encoding="utf-8"))
    if raw["scenario_id"] == "grid_relay":
        raw["starts"][4] = [500,45]; raw["starts"][5] = [800,45]
    return normalize(raw)
