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

默认场景由 `config/platform.json` 管理，当前是 `scene_002` 全场巡检与异常闭环演示。模型服务沿用现有 `config/llm.local.json`；桌面开关不会显示或修改密钥。停止与启动相互独立，停止后不会自动重启。

## 持久保存与恢复（2026-11-16）

控制台、启停程序与Git历史均位于开发机NFS持久盘。项目根目录为 `/home/dataset-assist-0/task2-real-demo`，Git公共目录为 `/home/dataset-assist-0/task2-work/.git`。桌面本身在容器overlay中，因此安装器将两个入口的主副本同时保存到持久目录 `deployment/desktop/`，再复制到桌面。

若桌面重置或快捷方式丢失，恢复命令为：

```bash
bash /home/dataset-assist-0/task2-real-demo/tools_v8/install_console_desktop.sh
```

安装器只恢复入口、权限与XFCE信任信息，不启动控制台或Agent。回归测试在临时目录中移除整份桌面后重装，验证两份入口逐字节恢复且没有启动服务。

快照备份保存在 `/home/dataset-assist-0/backups/task2-console/`，按北京时间生成独立目录。每份包含源码压缩包、Git bundle、环境版本清单、持久场景资产引用、桌面主副本及恢复说明；私有模型配置另放在服务器上的受限子目录中，目录权限700、文件600，不纳入源码压缩包。

场景PLY/网格/派生数据仍在 `/home/dataset-assist-0/datasets/` 持久盘，不在源码压缩包内重复复制。Conda、Isaac、驱动和这些场景资产属于运行依赖；源码快照不是包含整个操作系统与CUDA环境的迁移镜像。备份记录其版本与路径供恢复核对。

专用Chrome下次启动使用 `--disable-gpu` 绕开已观察到的Xvnc浏览器GPU进程崩溃；Isaac服务端GPU渲染不变。页面减少未变化数据的重复刷新，详见 `CONSOLE_PERFORMANCE_AND_AGENT_ARCHITECTURE.md`。

## 升级后的开发机（2026-11-16）

SSH入口已更新为 `ssh -p 30916 batchcom@124.225.178.29`。控制台已恢复预热，新主机使用 `runs/console-browser-profile/<hostname>`，避免持久盘中旧主机的Chrome锁阻止启动。旧浏览器配置保留；停止器只匹配本项目的旧专用配置或当前主机专用配置，不会停止其他主机/个人浏览器。

从本机查看：

```powershell
ssh -N -L 31880:127.0.0.1:31880 -p 30916 batchcom@124.225.178.29
```

随后访问 `http://127.0.0.1:31880/`。本机浏览器直接交互可避开VNC桌面传输延迟；场景与原生传感器仍在开发机运行。

安装器同时设置可执行权限与 XFCE 桌面入口校验元数据，依据 [XFCE 官方文档](https://docs.xfce.org/xfce/thunar/custom-actions#trust_multiple_desktop_files_at_once)。已在当前 XFCE 会话中核实停止入口的校验值。
