# Live Console Implementation Plan

> **For agentic workers:** Use superpowers:executing-plans to implement this plan task-by-task. Work inline; no delegation requested.

**Goal:** 在Ubuntu桌面运行聚焦活动区、显示真实任务和Agent控制链的控制台。

**Architecture:** Python服务管理单个Isaac子进程；现有run_demo生成真实任务和事件、相机/帧。浏览器按相同时间点展示影像与控制链，录像复用相同数据。

**Tech Stack:** Python stdlib、现有NumPy/Pillow/Isaac、HTML/CSS/JavaScript，无新增生产依赖。

**Spec:** docs/superpowers/specs/2026-11-14-live-console-design.md

## Global Constraints

- 十个物理实体、现有93.86尺度、机器人根缩放1、真实DeepSeek，私密配置不对外返回。
- 任务/公开说明/工具/反馈必须来自同一运行；回放明确标识。
- 主相机自动覆盖机器人及航点，保留真正的像素/位姿证据。
- 服务绑定127.0.0.1，所有子进程参数用列表传递，一次只运行一例。

## Review Focus

- 未来模型事件不能提前显示。
- 通信不能把运动中的机器人伪装成已完成导航。
- 中文长任务、空任务和连续启动均有明确行为。
- 停止初始化中的任务可回到可启动状态。
- 桌面打开与宿主物理显示结果明确区分。

### Task 1: 相机与控制事件

- [x] 为相机覆盖、任务原文、事件时序和动作绑定写失败测试。
- [x] 实现presentation.py：活动区相机、逐机器人任务和ControlTimeline。
- [x] run_demo将任务真正交给Agent并记录接收、模型返回；中文公开动作说明。
- [x] 回归与一次真实运行验证。

### Task 2: 服务与浏览器

- [x] 为任务验证、并发启动和文件路径限制写测试。
- [x] 实现console.py单例运行管理、状态/图像API、停止和真实历史回放。
- [x] 实现现有布局下的实时任务表、Agent控制链和相机画面。
- [x] 浏览器交互、桌面/窄屏及控制台错误验证。

### Task 3: 部署与交付

- [x] Ubuntu启动脚本、桌面入口、循环本地服务运行。
- [x] XFCE/Xvnc :1启动控制台Chrome应用进程；已建桌面入口。物理宿主显示器未观察，不声明已显示。
- [x] 导出聚焦机器人并带任务控制链的新视频。
- [x] 双端回归、严格物理/模型证据、凭据检查和源码提交。

本轮追加：独立1080p自由相机、滚轮/拖动/平移/聚焦/全景、任务结束冻结查看；同机位录像单独保留。详见docs/SCENE002_LIVE_CONSOLE.md。
