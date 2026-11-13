import re

QUERY_SCHEMA = "iot-search-query-v1"
EVIDENCE_SCHEMA = "iot-local-observation-v1"
TASK_SCHEMA = "world-model-orchestration/dag-v1"
CAPABILITY_ALIASES = {"搜索": "search", "低空搜索": "search", "空中搜索": "search", "巡查": "search", "巡检": "search", "核验": "verify", "复核": "verify", "确认": "verify", "救援": "rescue", "救助": "rescue", "搜救": "rescue"}

ALLOWED_QUERY_KEYS = {"query_id", "schema", "capability", "kind", "object_id", "object_label", "near", "radius", "limit"}


def validate_query(raw, query_id):
    if not isinstance(raw, dict) or not set(raw) <= ALLOWED_QUERY_KEYS:
        raise ValueError("unsupported search query fields")
    result = {"schema": QUERY_SCHEMA, "query_id": query_id}
    for key in ("capability", "kind", "object_id", "object_label"):
        value = raw.get(key)
        if value is not None:
            if not isinstance(value, str) or not re.fullmatch(r"[\w\-\u4e00-\u9fff]{1,64}", value):
                raise ValueError("invalid query field: " + key)
            result[key] = value
    if "near" in raw:
        near = raw["near"]
        if not isinstance(near, list) or len(near) != 2 or not all(isinstance(v, (int, float)) for v in near):
            raise ValueError("near must contain two coordinates")
        result["near"] = near
    result["radius"] = min(5000, max(1, float(raw.get("radius", 5000))))
    result["limit"] = min(100, max(1, int(raw.get("limit", 20))))
    return result


def match_observation(observation, query):
    if query.get("capability") and query["capability"] not in observation["capabilities"]:
        return False
    if query.get("kind") and query["kind"] != observation["kind"]:
        return False
    if query.get("object_id") or query.get("object_label"):
        objects = [o for o in observation["objects"] if
                   (not query.get("object_id") or o["id"] == query["object_id"]) and
                   (not query.get("object_label") or o["label"] == query["object_label"])]
        if not objects:
            return False
        observation["objects"] = objects
    if query.get("near"):
        distance = ((observation["position"][0] - query["near"][0]) ** 2 +
                    (observation["position"][1] - query["near"][1]) ** 2) ** .5
        if distance > query["radius"]:
            return False
        observation["distance_to_query"] = round(distance, 3)
    return True
