import argparse
import json

from closed_loop_v2.common import NetworkClient, start_http_server
from closed_loop_v5.mcp_adapter import DistributedMCPGateway


class SearchEnabledMCPGateway(DistributedMCPGateway):
    def rpc(self, method, params):
        if method == "tools/call" and params.get("name") == "scene_reset_episode":
            import json
            result = self.client.request("POST", self.env_port, "/reset_episode", {})
            return {"resultType": "complete", "content": [{"type": "text", "text": json.dumps(result)}], "structuredContent": result, "isError": False}
        if method == "tools/call" and params.get("name") == "scene_capture":
            import json
            result = self.client.request("POST", self.env_port, "/capture", params.get("arguments", {}), timeout=60)
            return {"resultType": "complete", "content": [{"type": "text", "text": json.dumps(result, ensure_ascii=False)}],
                    "structuredContent": result, "isError": False}
        return super().rpc(method, params)

    def definitions(self):
        result = super().definitions()
        result.append({"name": "scene_reset_episode", "description": "完成后开始新一轮演练", "inputSchema": {"type": "object", "properties": {}}})
        result.append({"name": "scene_capture", "description": "采集本设备当前RGB传感器图像",
                       "inputSchema": {"type": "object", "required": ["agent_id"], "properties": {"agent_id": {"type": "string"}}}})
        for tool in result:
            if tool["name"] == "scene_sense":
                tool["inputSchema"] = {"type": "object", "required": ["agent_id"],
                    "properties": {"agent_id": {"type": "string"}}}
            if tool["name"] == "scene_move":
                tool["inputSchema"] = {"type": "object", "required": ["agent_id", "target"],
                    "properties": {"agent_id": {"type": "string"}, "target": {"type": "array", "items": {"type": "number"}}}}
        return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, required=True)
    parser.add_argument("--env-port", type=int, required=True)
    parser.add_argument("--log-dir", required=True)
    args = parser.parse_args()
    start_http_server(args.port, SearchEnabledMCPGateway(args.port, args.env_port, None, args.log_dir)).serve_forever()
