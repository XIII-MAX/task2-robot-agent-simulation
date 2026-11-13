import argparse
import itertools
import json
import threading
import urllib.request

from closed_loop_v2.common import JsonlLog, NetworkClient, start_http_server

VERSION = "2026-07-28"
TOOLS = [
    ("scene_sense","读取指定执行者的局部观测","/sense"),
    ("scene_move","调用局部移动技能","/move"),
    ("scene_execute","执行通用任务动作","/execute"),
    ("scene_register_task","向环境注册任务及依赖","/register_task"),
    ("scene_release_task","释放任务操作所有权","/release_task"),
    ("forecast_observe","更新世界模型观测","/observation"),
    ("forecast_simulate","对联合候选进行反事实预演","/simulate"),
    ("forecast_feedback","根据执行反馈校准预测模型","/feedback"),
]


class MCPGateway:
    def __init__(self,port,env_port,forecast_port,log_dir):
        self.port = port
        self.env_port = env_port
        self.forecast_port = forecast_port
        self.log = JsonlLog(f"{log_dir}/mcp_server.jsonl")
        self.client = NetworkClient("mcp_gateway",f"{log_dir}/messages_mcp_gateway.jsonl")
        self.lock = threading.RLock()

    def definitions(self):
        return [{"name":name,"title":description,"description":description,
                 "inputSchema":{"type":"object","properties":{}}} for name,description,_ in TOOLS]

    def handle(self,method,path,payload):
        if path == "/health":
            return 200,{"ok":True,"protocol":"MCP","version":VERSION}
        if path != "/mcp" or method != "POST":
            return 404,{"error":"not_found"}
        with self.lock:
            request_id = payload.get("id") if payload else None
            try:
                if not payload or payload.get("jsonrpc") != "2.0" or "method" not in payload:
                    raise ValueError("invalid JSON-RPC request")
                meta = payload.get("params",{}).get("_meta",{}).get("io.modelcontextprotocol",{})
                if meta.get("protocolVersion") != VERSION or "clientInfo" not in meta or "clientCapabilities" not in meta:
                    raise ValueError("required MCP _meta fields missing or unsupported")
                result = self.rpc(payload["method"],payload.get("params",{}))
                response = {"jsonrpc":"2.0","id":request_id,"result":result}
                self.log.write(event="mcp_call",method=payload["method"],request_id=request_id,
                               protocol_version=VERSION,status="ok")
                return 200,response
            except Exception as exc:
                self.log.write(event="mcp_call",method=payload.get("method") if payload else None,
                               request_id=request_id,status="error",error=str(exc))
                return 200,{"jsonrpc":"2.0","id":request_id,"error":{"code":-32602,"message":str(exc)}}

    def rpc(self,method,params):
        if method == "server/discover":
            return {"resultType":"complete","protocolVersion":VERSION,
                    "serverInfo":{"name":"closed-loop-capability-gateway","title":"闭环能力网关","version":"3.0.0"},
                    "capabilities":{"tools":{"listChanged":False}}}
        if method == "tools/list":
            return {"resultType":"complete","tools":self.definitions()}
        if method == "tools/call":
            name = params.get("name")
            arguments = params.get("arguments",{})
            match = next((t for t in TOOLS if t[0] == name),None)
            if not match:
                raise ValueError(f"unknown tool: {name}")
            port = self.forecast_port if name.startswith("forecast_") else self.env_port
            result = self.client.request("POST",port,match[2],arguments)
            return {"resultType":"complete","content":[{"type":"text","text":json.dumps(result,ensure_ascii=False)}],
                    "structuredContent":result,"isError":False}
        raise ValueError(f"unsupported MCP method: {method}")


class MCPClient:
    def __init__(self,name,port,log_path,partition_source=None):
        self.name = name
        self.port = port
        self.log = JsonlLog(log_path)
        self.ids = itertools.count(1)
        self.partition_source = partition_source or (lambda: False)

    def call(self,method,params=None):
        request_id = next(self.ids)
        if self.partition_source() and method == "tools/call" and params.get("name", "").startswith("forecast_"):
            self.log.write(event="mcp_call",method=method,status="partition_blocked")
            raise ConnectionError("application-proxy partition")
        params = dict(params or {})
        params["_meta"] = {"io.modelcontextprotocol":{
            "protocolVersion":VERSION,"clientInfo":{"name":self.name,"version":"3.0.0"},
            "clientCapabilities":{}}}
        payload = {"jsonrpc":"2.0","id":request_id,"method":method,"params":params}
        request = urllib.request.Request(f"http://127.0.0.1:{self.port}/mcp",
            data=json.dumps(payload,ensure_ascii=False).encode(),method="POST",
            headers={"Content-Type":"application/json","MCP-Protocol-Version":VERSION})
        with urllib.request.urlopen(request,timeout=10) as response:
            body = json.loads(response.read().decode())
        self.log.write(event="mcp_call",request=payload,response=body)
        if "error" in body:
            raise RuntimeError(body["error"]["message"])
        return body["result"]

    def tool(self,name,arguments):
        result = self.call("tools/call",{"name":name,"arguments":arguments})
        if result.get("isError"):
            raise RuntimeError(result)
        return result["structuredContent"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port",type=int,required=True)
    parser.add_argument("--env-port",type=int,required=True)
    parser.add_argument("--forecast-port",type=int,required=True)
    parser.add_argument("--log-dir",required=True)
    args = parser.parse_args()
    app = MCPGateway(args.port,args.env_port,args.forecast_port,args.log_dir)
    start_http_server(args.port,app).serve_forever()
