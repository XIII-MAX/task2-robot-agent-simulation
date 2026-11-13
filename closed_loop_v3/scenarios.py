import copy
import json
from pathlib import Path


SCENARIOS = {
    "city_rescue": {
        "scenario_id": "city_rescue", "name": "城市协同搜救",
        "description": "在1000×1000米城市区域搜索人员，发现后核验并由地面机器人救援。",
        "goal": "搜索整个城市区域，核验并救援所有已发现人员。",
        "object_prefix": "P", "object_label": "人员", "object_count": 6,
        "initial_action": "search", "chain": ["verify", "rescue"],
        "ground_actions": ["search", "verify", "rescue"],
        "aerial_actions": ["search", "verify"],
        "action_durations": {"search": 1, "verify": 2, "rescue": 4},
        "allowed_strategies": ["nearest", "type_fit", "energy", "balanced"],
    },
    "warehouse_logistics": {
        "scenario_id": "warehouse_logistics", "name": "仓储协同转运",
        "description": "在仓储区域扫描库存，发现目标物资后完成抓取核验和地面配送。",
        "goal": "扫描仓储区域，抓取并配送所有已发现的目标物资。",
        "object_prefix": "C", "object_label": "物资", "object_count": 6,
        "initial_action": "search", "chain": ["pickup", "deliver"],
        "ground_actions": ["search", "pickup", "deliver"],
        "aerial_actions": ["search"],
        "action_durations": {"search": 1, "pickup": 3, "deliver": 4},
        "allowed_strategies": ["nearest", "type_fit", "energy", "balanced"],
    },
    "grid_patrol": {
        "scenario_id": "grid_patrol", "name": "设施协同巡检",
        "description": "在设施区域巡查异常，发现后复核并由地面机器人处置。",
        "goal": "巡查全部设施分区，复核并处置所有已发现异常。",
        "object_prefix": "F", "object_label": "异常点", "object_count": 6,
        "initial_action": "search", "chain": ["inspect", "repair"],
        "ground_actions": ["search", "inspect", "repair"],
        "aerial_actions": ["search", "inspect"],
        "action_durations": {"search": 1, "inspect": 2, "repair": 5},
        "allowed_strategies": ["nearest", "type_fit", "energy", "balanced"],
    },
}


def load_scenario(name_or_path):
    if name_or_path in SCENARIOS:
        scenario = copy.deepcopy(SCENARIOS[name_or_path])
    else:
        scenario = json.loads(Path(name_or_path).read_text(encoding="utf-8"))
    required = {"scenario_id", "name", "description", "goal", "object_prefix", "object_label",
                "object_count", "initial_action", "chain", "ground_actions", "aerial_actions",
                "action_durations", "allowed_strategies"}
    missing = required-set(scenario)
    if missing:
        raise ValueError(f"scenario fields missing: {sorted(missing)}")
    actions = set(scenario["ground_actions"]+scenario["aerial_actions"])
    if scenario["initial_action"] not in actions or not set(scenario["chain"]) <= actions:
        raise ValueError("task chain uses undeclared action")
    for action in actions:
        if action not in scenario["action_durations"]:
            raise ValueError(f"missing action duration: {action}")
    return scenario
