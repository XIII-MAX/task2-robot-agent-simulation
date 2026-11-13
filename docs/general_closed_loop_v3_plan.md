# 通用完整闭环V3：场景、模型与标准协议接入方案

日期：2026-11-08

## 目标

保留V2的独立Agent、局部感知、反事实预演、任务依赖、失效接替和校准证据链，将固定搜救案例改为可配置场景和任务图，并接入Kimi、A2A与MCP。

## 三类验证任务

1. 城市搜救：区域搜索→发现人员→现场核验→地面救援。
2. 仓储转运：库存扫描→发现物资→抓取核验→地面配送。
3. 设施巡检：区域巡查→发现异常→现场复核→地面处置。

三类任务使用同一套通用任务节点、能力、依赖、环境动作和证据接口。场景差异通过配置表达，不修改统筹Agent核心代码。

## 通用接口

- Scenario：区域、执行者能力、初始任务、发现后任务模板、动作时长、动态事件。
- TaskNode：标识、动作、目标、依赖、能力、版本、优先级、所有者和环境完成证据。
- ForecastModel：输入公开/上报状态与候选联合计划，输出时间、成功概率、资源冲突和不确定性。演示使用明确标注的假设预测模型，不读取隐藏目标，不宣称神经网络或训练完成。
- Planner：输入自然语言目标、公开场景和能力约束，输出经JSON Schema与硬约束校验的任务图。Kimi不可用时使用明确标注的确定性回退，不模拟Kimi响应。

## Kimi接入

- 使用OpenAI兼容Chat Completions接口。
- 中国区端点：`https://api.kimi.com/coding/v1/chat/completions`。
- 默认模型：`kimi-for-coding`，可通过环境变量覆盖。
- 密钥仅从`KIMI_API_KEY`环境变量读取，不写入代码、日志或交付包。
- 当前服务器未配置凭证。连接器、请求/响应审计和回退可以先验证；真实Kimi闭环调用必须等待凭证后验收，状态明确记为`credential_missing`。
- 官方文档：https://www.kimi.com/code/docs/en/

## A2A 1.0

- AgentCard：`GET /.well-known/agent-card.json`。
- JSON-RPC：`SendMessage`、`GetTask`、`ListTasks`、`CancelTask`。
- 消息使用`messageId`、`role`、`parts`，结构化任务放在Part的`data`字段；任务状态使用`TASK_STATE_*`。
- 执行结果通过Artifact表达，重要消息保留在Task history。
- 规范：https://a2a-protocol.org/latest/specification/

## MCP 2026-07-28

- Streamable HTTP单端点：`POST /mcp`。
- 支持`server/discover`、`tools/list`和`tools/call`。
- 每个请求携带`_meta.io.modelcontextprotocol/protocolVersion`、clientInfo和clientCapabilities。
- 工具覆盖局部场景查询、移动/执行技能、世界模型预演和反馈校准。
- 规范：https://modelcontextprotocol.io/specification/2026-07-28/architecture 和 /basic/transports、/server/tools。

## 验证要求

- 三类场景均完成完整任务链，核心代码不因场景改变。
- 至少一次真实A2A AgentCard发现、SendMessage和GetTask证据获取。
- 至少一次真实MCP server/discover、tools/list和tools/call；闭环中的预演和环境动作使用MCP，不只是协议演示。
- 保存原始JSON-RPC请求/响应类型、方法、任务ID和时延，不保存凭证。
- 严格区分`kimi_live`、`deterministic_fallback`和`credential_missing`。
- 不把假设预测模型称为训练模型，不把协议接入等同于算法收益。
