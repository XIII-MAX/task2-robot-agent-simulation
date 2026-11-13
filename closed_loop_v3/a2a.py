import itertools
import json
import urllib.request
import uuid
from datetime import datetime, timezone

from closed_loop_v2.common import JsonlLog


def timestamp():
    return datetime.now(timezone.utc).isoformat().replace("+00:00","Z")


def message(text=None,data=None,task_id=None,role="ROLE_USER"):
    part = {"data":data,"mediaType":"application/json"} if data is not None else {"text":text or "","mediaType":"text/plain"}
    result = {"messageId":str(uuid.uuid4()),"role":role,"parts":[part]}
    if task_id:
        result["taskId"] = task_id
        result["contextId"] = "closed-loop-v3"
    return result


def task_record(task_id,state,history=None,artifacts=None):
    return {"id":task_id,"contextId":"closed-loop-v3",
            "status":{"state":state,"timestamp":timestamp()},
            "history":history or [],"artifacts":artifacts or []}


def agent_card(agent_id,port,capabilities):
    return {"name":f"执行Agent {agent_id}","description":"具备局部感知、任务协商与独立执行能力的闭环执行Agent",
        "supportedInterfaces":[{"url":f"http://127.0.0.1:{port}/rpc","protocolBinding":"JSONRPC","protocolVersion":"1.0"}],
        "version":"3.0.0","capabilities":{"streaming":False,"pushNotifications":False,"extendedAgentCard":False},
        "defaultInputModes":["application/json","text/plain"],"defaultOutputModes":["application/json"],
        "skills":[{"id":action,"name":action,"description":f"执行{action}动作并返回环境证据",
                   "tags":["closed-loop",action]} for action in capabilities]}


class A2AClient:
    def __init__(self,name,log_path,partition_source=None):
        self.name = name
        self.log = JsonlLog(log_path)
        self.ids = itertools.count(1)
        self.partition_source = partition_source or (lambda: False)

    def card(self,port):
        if self.partition_source():
            raise ConnectionError("application-proxy partition")
        request = urllib.request.Request(f"http://127.0.0.1:{port}/.well-known/agent-card.json")
        with urllib.request.urlopen(request,timeout=5) as response:
            card = json.loads(response.read().decode())
        self.log.write(event="a2a_agent_card",port=port,card=card)
        return card

    def call(self,port,method,params,timeout=10):
        if self.partition_source():
            self.log.write(event="a2a_call",port=port,method=method,status="partition_blocked")
            raise ConnectionError("application-proxy partition")
        payload = {"jsonrpc":"2.0","id":next(self.ids),"method":method,"params":params}
        request = urllib.request.Request(f"http://127.0.0.1:{port}/rpc",
            data=json.dumps(payload,ensure_ascii=False).encode(),method="POST",
            headers={"Content-Type":"application/json","A2A-Version":"1.0"})
        with urllib.request.urlopen(request,timeout=timeout) as response:
            body = json.loads(response.read().decode())
        self.log.write(event="a2a_call",port=port,request=payload,response=body)
        if "error" in body:
            raise RuntimeError(body["error"])
        return body["result"]

    def send(self,port,task):
        return self.call(port,"SendMessage",{"message":message(data=task)})

    def get(self,port,task_id,timeout=10):
        return self.call(port,"GetTask",{"id":task_id,"historyLength":20},timeout=timeout)

    def cancel(self,port,task_id):
        return self.call(port,"CancelTask",{"id":task_id})
