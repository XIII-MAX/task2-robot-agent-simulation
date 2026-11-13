# 统一大模型配置

开发机文件：`/home/dataset-assist-0/task2-real-demo/config/llm.local.json`。

Windows本地模板副本：`D:\Dsh\works\task2-real-demo\config\llm.local.json`。本地与服务器是两个副本；在运行程序的那台机器上编辑，修改后重启任务生效。本次只创建了无密钥模板，没有填写任何真实凭据。

## 最小配置

```json
{
  "version": 1,
  "default_profile": "main",
  "profiles": {
    "main": {
      "provider": "deepseek",
      "mode": "live",
      "base_url": "https://api.deepseek.com",
      "model": "填写账户可用的模型ID",
      "api_key": "填写自己的API_KEY",
      "timeout": 45,
      "attempts": 2,
      "max_tokens": 1600
    }
  },
  "agents": {}
}
```

`base_url`可以是服务根路径、带`/v1`的地址或完整`/chat/completions`地址。填写完整服务地址时不要再重复路径。`provider`可选deepseek、kimi、generic；generic用于兼容Chat Completions工具调用格式的HTTPS服务。

Kimi可使用模板中的kimi profile，按账户所在平台填写base_url和model。未假定某个模型ID必然对该账户开放。请求默认不强行发送temperature，以兼容现有Kimi接口约束。

模板中已提供DeepSeek和Kimi两组配置。`default_profile`选择默认服务，`agents`只填写覆盖项，例如`{"G2":"kimi","U2":"kimi"}`，其余机器人使用默认profile。不同机器人共享配置但保留独立对话和记忆。

## 密钥的两种保存方式

1. 直接填入本机私有配置的`api_key`，便于集中管理。服务器模板创建权限为600，该文件已经加入Git忽略规则。
2. 把`api_key`留空，设置`api_key_env`，例如`DEEPSEEK_API_KEY`或`MOONSHOT_API_KEY`。密钥仍保存在环境变量中。

两者同时设置时，非空`api_key`优先。日志、manifest和配置检查输出不会列出密钥。不要把填写后的私有文件替换成公开的example文件。

## 在服务器编辑、检查、运行

```bash
cd /home/dataset-assist-0/task2-real-demo
nano config/llm.local.json
chmod 600 config/llm.local.json

# 只检查配置与密钥是否就绪；不启动Isaac，也不请求供应商
/home/dataset-assist-0/runtime/nurec-export/bin/python \
  -m closed_loop_v8.model_config --config config/llm.local.json

# 使用自动准备的全场景；每次选择新的输出目录
/home/batchcom/miniconda3/envs/env_isaaclab/bin/python \
  -m tools_v8.launch_demo \
  --scene-index /home/dataset-assist-0/datasets/derived/scene002_automatic/scene_index.json \
  --llm-config config/llm.local.json \
  --mode live --seconds 120 --output runs/scene002_live_new
```

只有配置检查通过且供应商响应被实际用于机器人动作，才能判为live验收通过。scene_001及scene_002已有真实供应商调用记录；具体运行和限制见各场景验收文档。

十机器人邻域观测下，当前DeepSeek网关模型曾在`max_tokens=1600`时返回截断响应，已用失败观测独立复现为`response_truncated`。十机器人模板采用`max_tokens=4096`、`timeout=90`；实际私有配置只调整这两个预算字段，密钥、base_url及模型ID保留。无效响应不会成为动作回执，也不会自动改成规则策略；日志只记录安全的错误类别。

配置选择顺序：显式`--llm-config`（旧名`--profiles`也可）→环境变量`ROBOT_LLM_CONFIG`→项目`config/llm.local.json`→旧的逐项环境变量配置。配置文件存在时，旧的模型名/base URL环境变量不会覆盖文件；密钥环境变量引用仍按配置读取。`rule_fallback`模式不读取模型配置。

旧版`model_profiles.example.json`格式仍可作为`--profiles`输入，但推荐使用带version/default_profile/profiles的新格式。
