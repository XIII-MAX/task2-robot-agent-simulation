import argparse
import json
import os
import time
from pathlib import Path
import urllib.request

from closed_loop_v2.common import JsonlLog, start_http_server


class KimiTaskPlanner:
    def __init__(self,port,log_dir):
        self.port = port
        self.log = JsonlLog(f"{log_dir}/planner.jsonl")
        self.api_key = os.environ.get("KIMI_API_KEY")
        self.base_url = os.environ.get("KIMI_BASE_URL","https://api.kimi.com/coding/v1")
        self.model = os.environ.get("KIMI_MODEL","kimi-for-coding")
        self.plan_file = os.environ.get("KIMI_PLAN_FILE")
        self.local_plans = json.loads(Path(self.plan_file).read_text(encoding="utf-8")) if self.plan_file else {}

    def fallback(self,scenario,status,error=None):
        result = {"planner_mode":"deterministic_fallback","kimi_status":status,
                  "initial_action":scenario["initial_action"],"chain":scenario["chain"],
                  "candidate_strategies":scenario["allowed_strategies"],
                  "rationale":"使用场景配置中的确定性任务图；没有生成或模拟大模型回复。"}
        if error:
            result["error"] = error
        self.log.write(event="plan_generated",**result)
        return result

    def handle(self,method,path,payload):
        if path == "/health":
            return 200,{"ok":True,"credential_configured":bool(self.api_key),"model":self.model}
        if path != "/plan" or method != "POST":
            return 404,{"error":"not_found"}
        scenario = payload["scenario"]
        if scenario["scenario_id"] in self.local_plans:
            plan = dict(self.local_plans[scenario["scenario_id"]])
            self.log.write(event="plan_loaded_from_local_kimi_code",**plan)
            return 200,plan
        if not self.api_key:
            return 200,self.fallback(scenario,"credential_missing")
        try:
            return 200,self.live_plan(scenario,payload["goal"])
        except Exception as exc:
            return 200,self.fallback(scenario,"api_error",str(exc))

    def live_plan(self,scenario,goal):
        schema_hint = {"initial_action":scenario["initial_action"],"chain":scenario["chain"],
                       "candidate_strategies":scenario["allowed_strategies"],"rationale":"简短中文说明"}
        prompt = f"""你是多Agent任务编排器的规划模块。请根据自然语言目标和公开场景约束生成任务图与候选分配策略。
不得推测或编造隐藏目标的位置，不得绕过动作能力与依赖约束。
目标：{goal}
公开场景约束：{json.dumps(scenario,ensure_ascii=False)}
只输出一个JSON对象，不要Markdown，格式示例：{json.dumps(schema_hint,ensure_ascii=False)}
initial_action必须使用场景声明的动作；chain按依赖顺序排列；candidate_strategies只能从allowed_strategies选择。"""
        body = {"model":self.model,"messages":[
            {"role":"system","content":"你是受硬约束限制的任务规划器，只输出合法JSON。"},
            {"role":"user","content":prompt}]}
        started = time.perf_counter()
        request = urllib.request.Request(self.base_url.rstrip("/")+"/chat/completions",
            data=json.dumps(body,ensure_ascii=False).encode(),method="POST",
            headers={"Content-Type":"application/json","Authorization":f"Bearer {self.api_key}",
                     "User-Agent":"closed-loop-orchestration/3.0 research-prototype"})
        with urllib.request.urlopen(request,timeout=90) as response:
            api_result = json.loads(response.read().decode())
        content = api_result["choices"][0]["message"]["content"].strip()
        if content.startswith("```"):
            content = content.strip("`").removeprefix("json").strip()
        plan = json.loads(content)
        actions = set(scenario["ground_actions"]+scenario["aerial_actions"])
        if plan["initial_action"] not in actions or not set(plan["chain"]) <= actions:
            raise ValueError("Kimi plan contains undeclared action")
        if plan["chain"][-1] not in scenario["ground_actions"]:
            raise ValueError("final action must be ground capable")
        if not set(plan["candidate_strategies"]) <= set(scenario["allowed_strategies"]):
            raise ValueError("Kimi plan contains unsupported strategy")
        plan.update({"planner_mode":"kimi_live","kimi_status":"success","model":api_result.get("model",self.model),
                     "response_id":api_result.get("id"),"latency_ms":round((time.perf_counter()-started)*1000,2)})
        self.log.write(event="plan_generated",goal=goal,**plan)
        return plan


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port",type=int,required=True)
    parser.add_argument("--log-dir",required=True)
    args = parser.parse_args()
    app = KimiTaskPlanner(args.port,args.log_dir)
    start_http_server(args.port,app).serve_forever()
