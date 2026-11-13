DEFAULT_POLICY = {
    "version":"policy-v1",
    "source":"initial_bounded_policy",
    "device":{"risk_weight":.08,"makespan_weight":1.0,"total_weight":.12,"acceptance_threshold":.55},
    "team":{"risk_weight":.08,"makespan_weight":1.0,"total_weight":.12,"leader_degree_weight":2.0},
    "region":{"risk_weight":.08,"makespan_weight":1.0,"total_weight":.12},
    "global":{"risk_weight":.08,"makespan_weight":1.0,"total_weight":.12}
}
BOUNDS = {
    "risk_weight":(.02,.5),"makespan_weight":(.5,2.0),"total_weight":(.02,.5),
    "acceptance_threshold":(.45,.8),"leader_degree_weight":(0,6)
}


def validate_update(current,proposed):
    result = {layer:dict(values) for layer,values in current.items() if isinstance(values,dict)}
    result["version"] = proposed.get("version","policy-v2")
    result["source"] = "xingchen_meta_agent"
    changes = []
    for layer in ("device","team","region","global"):
        for key,bounds in BOUNDS.items():
            if key not in proposed.get(layer,{}):
                continue
            value = proposed[layer][key]
            if not isinstance(value,(int,float)) or not bounds[0] <= value <= bounds[1]:
                raise ValueError(f"unsafe meta update {layer}.{key}={value}")
            old = result[layer].get(key)
            result[layer][key] = value
            changes.append({"layer":layer,"parameter":key,"old":old,"new":value})
    return result,changes
