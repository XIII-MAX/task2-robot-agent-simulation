import json
import os
import re
import time
import urllib.request


class XingchenAgentModel:
    def __init__(self,owner,log):
        self.owner,self.log = owner,log
        self.api_key = os.environ.get("XINGCHEN_API_KEY")
        self.base_url = os.environ.get("XINGCHEN_BASE_URL","https://ai.ctaigw.cn/v1")
        self.model = os.environ.get("XINGCHEN_MODEL","Kimi-K2.5")
        self.calls = self.successes = 0

    @staticmethod
    def content_json(content):
        text = content.strip()
        if text.startswith("```"):
            text = re.sub(r"^```(?:json)?\s*|\s*```$","",text,flags=re.S)
        try: return json.loads(text)
        except json.JSONDecodeError:
            match = re.search(r"\{.*\}",text,re.S)
            if not match: raise
            return json.loads(match.group())

    def decide(self,layer,instruction,context,tick=None):
        prompt = instruction+"\n上下文：\n"+json.dumps(context,ensure_ascii=False)+"\n只输出一个合法JSON对象，不要Markdown，说明控制在80字内。"
        last_error = None
        for attempt in range(1,3):
            self.calls += 1
            call_id = self.calls
            if not self.api_key: raise RuntimeError("XINGCHEN_API_KEY missing")
            body = {"model":self.model,"messages":[
                {"role":"system","content":"你是多Agent系统中的决策模块。必须遵守给定约束，只输出完整合法JSON。"},
                {"role":"user","content":prompt}],"temperature":0,"max_tokens":1600}
            started,content = time.perf_counter(),None
            try:
                request = urllib.request.Request(self.base_url.rstrip()+"/chat/completions",
                    data=json.dumps(body,ensure_ascii=False).encode(),method="POST",
                    headers={"Content-Type":"application/json","Authorization":f"Bearer {self.api_key}",
                             "User-Agent":"distributed-world-model-orchestration/5.0"})
                with urllib.request.urlopen(request,timeout=120) as response:
                    result = json.loads(response.read().decode())
                content = result["choices"][0]["message"]["content"]
                parsed = self.content_json(content)
                self.successes += 1
                self.log.write(event="llm_decision",owner=self.owner,layer=layer,call_id=call_id,attempt=attempt,
                    tick=tick,status="success",requested_model=self.model,model=result.get("model"),response_id=result.get("id"),
                    latency_ms=round((time.perf_counter()-started)*1000,2),usage=result.get("usage"),prompt=prompt,
                    raw_content=content,parsed=parsed)
                return parsed
            except Exception as exc:
                last_error = exc
                self.log.write(event="llm_decision",owner=self.owner,layer=layer,call_id=call_id,attempt=attempt,tick=tick,
                    status="error",error=str(exc),raw_content=content,latency_ms=round((time.perf_counter()-started)*1000,2))
        raise last_error
