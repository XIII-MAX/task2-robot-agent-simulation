---
name: ATLAS 多机器人协同控制台
description: 中性深灰操作台，三维场景为主体，饱和色表达状态。
colors:
  bg-app: "#0F1113"
  bg-panel: "#16191C"
  bg-raised: "#1D2125"
  bg-selected: "#272C31"
  line: "#2A2F35"
  line-strong: "#3A4047"
  text-primary: "#E9EBED"
  text-secondary: "#A7AEB6"
  text-tertiary: "#838C95"
  state-warn: "#E9A53A"
  state-bad: "#F05D53"
  state-target: "#E667D6"
  selected: "#FFFFFF"
---

# ATLAS 界面规范

## Overview

操作员需要确认覆盖进度、定位异常设备、查阅单机证据。场景使用 Isaac Sim 相机图像及浏览器 Canvas 叠层。

## Colors

常态用中性灰。等待、故障和待处置目标分别用琥珀黄、红和品红，并配文字及不同标记。

## Typography

中文用系统黑体，数字等宽。正文 13 px，辅助 12 px，编号 14 px，指标 17 px，核心数值 26 px。

## Layout

桌面顶栏 44 px，编组条 34 px，机队 264 px，Agent 档案 312 px，底部时间轴约 50 px。中间为场景，1920×1080 下占屏幕 55% 以上。

## Elevation & Depth

悬浮控件使用 92% 不透明深底。栏间使用单条分隔线，内部平铺。

## Shapes

控件圆角 4 px，面板直角。无人机 ◆，地面机器人 ■，等待 ▲，故障 ✕，疑似目标 ◎。

## Components

机队将需要关注的设备置顶。列表、场景、档案及事件共用选择状态。图层按场景记忆。停止前需输入确认。录制事件、实时进度与回放共用一条轴。

## Do's and Don'ts

显示可从现有接口验证的数据。分区覆盖指分区到访。平面覆盖与轨迹只使用已有观测，缺少地面标定时在俯视图显示。遇到仿真端未提供的设备电量、心跳、控制权或暂停能力，省略对应控制或数据。

| 区域 | 入口 | 实现文件 |
| --- | --- | --- |
| 顶栏、编组、机队及档案 | 主控制台 | closed_loop_v8/web_console/index.html |
| 中性配色和桌面布局 | 主控制台样式 | closed_loop_v8/web_console/atlas.css |
| 画面、感知、投影及现有接口 | 浏览器控制逻辑 | closed_loop_v8/web_console/console.js |
| 工作台交互、图层与事件 | ATLAS 界面逻辑 | closed_loop_v8/web_console/atlas.js |
