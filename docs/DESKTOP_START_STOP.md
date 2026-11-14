# 开发机桌面启动与停止

桌面入口由 `tools_v8/install_console_desktop.sh` 安装：

- **启动 Agent 控制台**：打开本机控制台 `http://127.0.0.1:31880`，在页面输入任务并点击“启动真实 Agent”。已运行时复用控制台。
- **停止 Agent 和控制台**（停止图标）：关闭本项目的 Agent/Isaac 工作进程、控制台及专用 Chrome 展示窗口；不再继续发起模型请求。保留 API 配置、场景、源代码与运行记录。页面内的“停止仿真”只停止当前任务，桌面开关才同时关闭控制台。

停止开关不依赖网页仍能响应；按项目的精确工作目录和 Python 模块核对进程，浏览器按专用 profile 核对。先终止进程，8 秒后对仍未退出的本项目进程强制关闭；重复执行有效。停止时已经被模型服务接受的请求无法撤销服务端处理，但本机请求连接和后续调用会随 Agent 退出而终止。

最近一次停止结果在 `runs/desktop_stop.json`，日志在 `runs/desktop_stop.log`；包含剩余进程和 31880/31859 端口检查。若未完全停止会弹出失败通知，不会结束无关 Isaac 或个人浏览器进程。

开发机终端也可直接执行：

```bash
/home/dataset-assist-0/task2-real-demo/tools_v8/start_console.sh
/home/dataset-assist-0/task2-real-demo/tools_v8/stop_console.sh
```

默认场景由 `config/platform.json` 管理，当前是 CrossFly `yingzhouyuan`。模型服务沿用现有 `config/llm.local.json`；桌面开关不会显示或修改密钥。停止与启动相互独立，停止后不会自动重启。

安装器同时设置可执行权限与 XFCE 桌面入口校验元数据，依据 [XFCE 官方文档](https://docs.xfce.org/xfce/thunar/custom-actions#trust_multiple_desktop_files_at_once)。已在当前 XFCE 会话中核实停止入口的校验值。
