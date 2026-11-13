import argparse
import json

from closed_loop_v2.common import NetworkClient, start_http_server
from closed_loop_v3.mcp_adapter import MCPGateway, VERSION


class IoTMCPGateway(MCPGateway):
    def __init__(self, port, search_port, log_dir):
        super().__init__(port, 0, None, log_dir)
        self.search_port = search_port
        self.search_client = NetworkClient("iot-mcp", f"{log_dir}/iot_mcp_transport.jsonl")
        self.defs = [
            ("iot_discover", "发现已实时上报的设备及能力", "/registry"),
            ("iot_query", "按能力、类型、目标和位置查询设备局部观测", "/queries"),
            ("iot_dispatch", "经涌现协调Agent下发目标任务", "/tasks")]

    def rpc(self, method, params):
        if method == "server/discover":
            return {"resultType": "complete", "protocolVersion": VERSION,
                    "serverInfo": {"name": "iot-search-gateway", "title": "智联网搜索调度网关", "version": "6.0.0"},
                    "capabilities": {"tools": {"listChanged": False}}}
        if method == "tools/list":
            return {"resultType": "complete", "tools": [{"name": name, "description": desc,
                    "inputSchema": {"type": "object", "properties": {}}} for name, desc, _ in self.defs]}
        if method == "tools/call":
            match = next((item for item in self.defs if item[0] == params.get("name")), None)
            if not match:
                raise ValueError("unknown tool")
            args = params.get("arguments", {})
            result = self.search_client.request("GET" if match[1] == "/registry" else "POST",
                                                self.search_port, match[2], args, timeout=700)
            return {"resultType": "complete", "content": [{"type": "text", "text": json.dumps(result, ensure_ascii=False)}],
                    "structuredContent": result, "isError": False}
        raise ValueError("unsupported MCP method")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, required=True)
    parser.add_argument("--search-port", type=int, required=True)
    parser.add_argument("--log-dir", required=True)
    args = parser.parse_args()
    start_http_server(args.port, IoTMCPGateway(args.port, args.search_port, args.log_dir)).serve_forever()
