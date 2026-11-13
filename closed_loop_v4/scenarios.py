import copy

from closed_loop_v3.scenarios import SCENARIOS as BASE


CITY = copy.deepcopy(BASE["city_rescue"])
CITY.update({"area": [1000,1000], "grid_search": True})

WAREHOUSE = {
    "scenario_id":"warehouse_coop","name":"仓储双人协同搬运",
    "description":"在600×400米仓储区盘点三件重型物资，两名地面Agent共同举升并转运至交付区。",
    "goal":"盘点重型物资，组织两名地面Agent协同举升、转运并完成交付。",
    "object_prefix":"H","object_label":"重型物资","object_count":3,
    "object_positions":[[170,115],[320,285],[485,120]],
    "area":[600,400],"delivery_target":[545,340],
    "starts":[[55,55],[120,55],[190,55],[260,55],[350,55],[420,55],[490,55],[550,55]],
    "buildings":[
        {"id":"SHELF_A","x1":110,"y1":170,"x2":220,"y2":195},
        {"id":"SHELF_B","x1":275,"y1":70,"x2":390,"y2":95},
        {"id":"SHELF_C","x1":390,"y1":220,"x2":500,"y2":245}],
    "initial_action":"inventory","chain":["align","lift","transport","deliver"],
    "ground_actions":["inventory","align","lift","transport","deliver"],
    "aerial_actions":["inventory"],
    "action_durations":{"inventory":1,"align":1,"lift":3,"transport":2,"deliver":2},
    "team_sizes":{"lift":2,"transport":2},"target_overrides":{"transport":[545,340],"deliver":[545,340]},
    "allowed_strategies":["nearest","type_fit","energy","balanced"],
    "initial_tasks":[
        {"id":"INV_A","action":"inventory","target":[150,100],"waypoints":[[90,80],[230,80],[90,150],[230,150]]},
        {"id":"INV_B","action":"inventory","target":[320,260],"waypoints":[[250,240],[390,240],[250,330],[390,330]]},
        {"id":"INV_C","action":"inventory","target":[480,110],"waypoints":[[430,60],[535,60],[430,160],[535,160]]}
    ]
}

GRID = {
    "scenario_id":"grid_relay","name":"线性设施中继巡检",
    "description":"在1200×300米线性设施带上先建立空中中继，再完成异常复核与地面处置。",
    "goal":"巡查线性设施，建立空中通信中继，复核并处置全部异常。",
    "object_prefix":"F","object_label":"异常点","object_count":4,
    "object_positions":[[180,170],[460,95],[760,205],[1060,130]],
    "area":[1200,300],
    "starts":[[45,45],[120,45],[195,45],[270,45],[750,45],[825,45],[900,45],[975,45]],
    "buildings":[
        {"id":"STATION_A","x1":300,"y1":110,"x2":350,"y2":190},
        {"id":"STATION_B","x1":650,"y1":60,"x2":710,"y2":140},
        {"id":"STATION_C","x1":900,"y1":150,"x2":960,"y2":230}],
    "initial_action":"survey","chain":["inspect","repair"],
    "ground_actions":["survey","inspect","repair"],
    "aerial_actions":["survey","relay","inspect"],
    "action_durations":{"survey":1,"relay":3,"inspect":2,"repair":4},
    "team_sizes":{},"target_overrides":{},"extra_dependencies":{"repair":["RELAY"]},
    "allowed_strategies":["nearest","type_fit","energy","balanced"],
    "initial_tasks":[
        {"id":"SURVEY_A","action":"survey","target":[220,150],"waypoints":[[100,80],[250,220]]},
        {"id":"SURVEY_B","action":"survey","target":[600,150],"waypoints":[[480,80],[720,220]]},
        {"id":"SURVEY_C","action":"survey","target":[1000,150],"waypoints":[[880,80],[1120,220]]},
        {"id":"RELAY","action":"relay","target":[600,35],"waypoints":[]}
    ]
}
SCENARIOS = {"city_rescue":CITY,"warehouse_coop":WAREHOUSE,"grid_relay":GRID}


def load_scenario(name):
    return copy.deepcopy(SCENARIOS[name])
