import argparse
from closed_loop_v3.mcp_adapter import MCPGateway, VERSION
from closed_loop_v2.common import start_http_server

TOOLS = [
    ("scene_sense","读取本设备局部观测与通信邻居","/sense"),
    ("scene_move","调用局部移动技能","/move"),
    ("scene_execute","执行环境任务动作","/execute"),
    ("scene_register_task","注册任务及依赖","/register_task"),
    ("scene_release_task","释放任务操作所有权","/release_task"),
]


class DistributedMCPGateway(MCPGateway):
    def definitions(self):
        return [{"name":name,"title":description,"description":description,
                 "inputSchema":{"type":"object","properties":{}}} for name,description,_ in TOOLS]

    def rpc(self,method,params):
        if method == "server/discover":
            return {"resultType":"complete","protocolVersion":VERSION,
                    "serverInfo":{"name":"distributed-device-gateway","title":"分布式设备能力网关","version":"5.0.0"},
                    "capabilities":{"tools":{"listChanged":False}}}
        if method == "tools/list":
            return {"resultType":"complete","tools":self.definitions()}
        if method == "tools/call":
            name = params.get("name")
            match = next((t for t in TOOLS if t[0] == name),None)
            if not match:
                raise ValueError(f"unknown tool: {name}")
            result = self.client.request("POST",self.env_port,match[2],params.get("arguments",{}))
            import json
            return {"resultType":"complete","content":[{"type":"text","text":json.dumps(result,ensure_ascii=False)}],
                    "structuredContent":result,"isError":False}
        raise ValueError(f"unsupported MCP method: {method}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port",type=int,required=True)
    parser.add_argument("--env-port",type=int,required=True)
    parser.add_argument("--log-dir",required=True)
    args = parser.parse_args()
    app = DistributedMCPGateway(args.port,args.env_port,None,args.log_dir)
    start_http_server(args.port,app).serve_forever()
