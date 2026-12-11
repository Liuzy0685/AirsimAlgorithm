# 五机出生点接口实现与验收记录（2026-12-11）

本文件保留暂存交接及实测边界。用户随后要求恢复工作，完成最后检查后提交并推送当前功能分支。

## 已完成

- FlyingExampleMap 五机候选出生区域、地图边界、逐机 XY 起点静态预检。
- 不可变配置包、实际应用/重新验证、配置 ID/revision 与任务预检/启动绑定。
- 受控仿真进程归属检查（PID + 创建时间），不关闭外部仿真，不强杀、不传送、不自动起飞。
- 实际地图、地面边界、起飞柱体网格、实际机位及原有 0.6 秒时效检查。
- 前端请求携带出生点版本，未验证状态禁用任务操作；逐机拖动界面仍由 C 后续接入。
- 恢复降落修复：AirSim 提前报告 landed 时，还需核验已记录的地面高度，不能提前解除武装；不把旧地面记录当成新碰撞，保留新碰撞拒绝。
- 接口文档 `docs/editable_five_spawns.md` 及回归测试。

## 实测结果与边界

1. 五机默认出生点应用、真实预检、创建 READY 任务通过。
2. 五机均完成起飞，但基本飞行失败：Drone2 最终派发 LiDAR 年龄约 0.610 秒超过 0.6 秒门限，未放宽限制；其余四机协同停止并清理。
3. Drone2 经修复后的现有 recovery-land 接口完成恢复；最终五机均落地、解除武装并释放控制权，manual_intervention_required=false。
4. 清理后修改 Drone5 X 从 0.5 米到 1.5 米，应用配置重启自有仿真，实测机位正确；其余飞机保持原位。几何版本变化曾拒绝任务，经重新核验后稳定通过；另补网格返回顺序无关的指纹排序与测试。
5. 最新服务重启后配置变为 NEEDS_RECHECK，重新 verify 至 VERIFIED revision=7；成功创建 READY 任务 `478371e536064140abf66ef3b5a8ea01`，未启动该任务。
6. 完整编队移动、收敛、到达未通过验收，不能将本次接口完成当成完整飞行通过。

## 验证

- 全量：2470 passed，6 subtests passed，305.67 秒。日志 `runs/spawn_acceptance_20261211/pytest_final.txt`。
- 最后新增的进程归属/网格指纹等测试另行通过；专项最近一轮 86 passed，之后指纹顺序新增测试单独 1 passed。
- Node 前端请求契约及 app.js 语法检查通过。
- Git diff --check 通过。
- 恢复后的最后检查：出生点、仿真进程归属、任务 API、地图、城市单机兼容、恢复降落和 B 接口专项共 177 passed；前端请求契约、JavaScript 和 PowerShell 语法检查通过。

运行证据保存在被 Git 忽略的 `runs/spawn_acceptance_20261211/`，凭据在 `runs/operator_open_5/operator.token`，不得提交凭据或原始运行目录。

## 恢复工作

仓库：`D:\30817\Adrone\AirsimAlgorithm-git`；分支：`feature/adaptive-local-trajectories`；实现基于已快进合并的 main `b1ee099`。

暂停时 API 位于 `127.0.0.1:8790`，运行目录 `runs/operator_open_5`；自有 UE 使用 FlyingExampleMap 和已编辑配置。恢复时先读取当前任务/飞机状态，不假设暂停期间运行状态未变化，不自动起飞。若需停 API，通过 process.json 中 stop_file 协作停止。

恢复时端口 8790 已不再监听，本轮只做最后审阅和自动化回归，未重新启动仿真或飞行。后续飞行重点是保留 0.6 秒限制排查 LiDAR 时间戳推进/派发时效，接着 B 完整五机协同验收、C 逐机拖动与应用界面。
