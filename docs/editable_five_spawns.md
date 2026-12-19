# 五机可编辑出生点与任务 API

适用：FlyingExampleMap、Drone1–Drone5、World NED 米。城市单机接口保持原有配置。本接口提供 A 侧契约，C 的逐机拖动界面和 B 的完整编队飞行验收仍需分别接入。

## 启动

在仓库根目录执行：

```powershell
.\scripts\start_open_five_operator.ps1
```

默认 API 为 `http://127.0.0.1:8790/api/v1`，凭据文件为 `runs/operator_open_5/operator.token`。所有业务请求使用 `Authorization: Bearer <文件内容>`，凭据不得提交仓库。可使用 `-Project`、`-EditorExe`、`-PythonExe`、`-Port` 指定本机路径。底层 Python 入口为 `scripts/editable_spawn_operator.py --help`。启动 API 不启动仿真或飞行；应用出生点和启动任务分别需要显式请求。

停止 API：读取 `runs/operator_open_5/process.json`，创建其中 `stop_file` 指定的文件。服务协作停止并等待清理，不强杀控制器或 UE。

## 地图和出生点规则

`GET /maps/current` 返回地图版本、已测障碍、局部覆盖语义及 `spawn_rules`。地图边界为 X `[-5,45]`、Y `[-16,16]`；不代表整个范围都是可编辑出生区域。编辑区域为 X `[-2,15]`、Y `[-14,4]`，再内缩至少 1 米净空，因此机体中心可选 X `[-1,14]`、Y `[-13,3]`。Z 固定为 0，Yaw 固定为 0，巡航 Z 为 -2，初始机间距离至少 3 米。

| 飞机 | 默认 X | 默认 Y | 默认 Z |
| --- | ---: | ---: | ---: |
| Drone1 | 0.5 | -6 | 0 |
| Drone2 | 0.5 | -3 | 0 |
| Drone3 | 0.5 | -9 | 0 |
| Drone4 | 0.5 | 0 | 0 |
| Drone5 | 0.5 | -12 | 0 |

这些是候选出生点。静态校验成功不代表可以起飞。运行时还检查地图资产/关卡、参考物体、六块实测地面边界、全部返回网格中的起飞柱体障碍、实际机位、碰撞历史、控制权释放及原有 0.6 秒状态时效。渲染网格覆盖仍不能证明完整航路安全；飞行时保留 LiDAR、机间安全及最终派发门控。

## 请求顺序

1. `GET /capabilities`、`GET /maps/current`、`GET /spawn-configurations/current`。
2. `POST /spawn-configurations/validate`：只做静态候选检查，不修改仿真、不接管飞机。
3. `POST /spawn-configurations`：保存不可变配置包，返回 `CANDIDATE`、配置 ID 和 revision；不启动 UE。
4. `POST /spawn-configurations/{id}/apply`：应用配置。仅在所有历史任务清理确认、无活动控制器时，安全退出本服务拥有且已落地的旧仿真，再用生成的 settings 启动新仿真并检查实际机位。不会传送、复位、强杀或自动起飞。
5. 轮询 `GET /operations/{request_id}` 或 `GET /spawn-configurations/{id}`，等待 `VERIFIED`。
6. 刷新 capabilities 和地图，再使用返回的配置 ID/revision 调用 `POST /missions/validate`、`POST /missions`、`POST /missions/{mission_id}/start`。
7. 停止任务用现有 `POST /missions/{mission_id}/stop`；清理未确认时用 `POST /missions/{mission_id}/recovery-land`。接受请求不等于降落或释放完成，必须检查最终逐机结果。

静态校验和创建配置使用同一格式，但每次独立操作应使用新的 request_id：

```json
{
  "request_id": "spawn-create-01",
  "map_id": "从 maps/current 获取",
  "map_revision": "从 maps/current 获取",
  "vehicle_starts": {
    "Drone1": {"position_ned_m": [0.5,-6,0], "yaw_deg": 0},
    "Drone2": {"position_ned_m": [0.5,-3,0], "yaw_deg": 0},
    "Drone3": {"position_ned_m": [0.5,-9,0], "yaw_deg": 0},
    "Drone4": {"position_ned_m": [0.5,0,0], "yaw_deg": 0},
    "Drone5": {"position_ned_m": [1.5,-12,0], "yaw_deg": 0}
  }
}
```

apply/verify 请求为 `{"request_id":"spawn-apply-01","expected_revision":1}`，expected_revision 必须使用刚读取的值。同一请求原样重试幂等，不能换内容复用 request_id。

任务请求除原有字段，还必须包含 `spawn_configuration_id` 和整数 `spawn_revision`。例如领航机终点 `[12.5,-6,-2]`、`formation: {"shape":"vee","spacing_m":3}`。它是开放区域测试终点，不是原先落入建筑包围盒的 `[30.5,-6,-2]`。应用新配置后旧任务不能启动，必须重新预检和创建。

已有外部仿真时返回 `AWAITING_RESTART`，不会关闭它。先安全结束外部仿真，以生成的 settings 和同一关卡手动启动，再调用 `POST /spawn-configurations/{id}/verify`。重启 API 后旧配置变为 `NEEDS_RECHECK`，不自动重放应用/任务。配置文件或地图变化、未清理任务、飞行中编辑、状态过期都会拒绝。

## C/B 对接

C：逐机拖动仅修改本地草稿；地图边界与可编辑区域分别显示。确认编辑后依次校验、创建、应用和轮询，再刷新 capabilities。`spawn_verified=false` 时禁用任务预检/创建/启动；版本变化使旧任务失效。当前前端已增加请求版本绑定和未验证禁用，拖动界面另行实现。

B：使用 A 生成的同一 settings/swarm/formation 和逐机原点转换执行。出生点排列不等于目标队形，起飞后仍需逐机可行路线、汇合协调和编队收敛；不能直接跨建筑拉向名义槽位。后续分别验收五机移动、收敛、到达、降落及释放，再增加前端负载。

## 出生点预检超时排查

按请求 ID 搜索服务的 `service_*.err.log`。先看 `simulator_apply`（旧实例安全退出及新实例启动），再看 `reader_start`、`initial_state`、`camera_poses`、`mesh_read`、`mesh_validation`、`fresh_state`。其中 `mesh_read` 包含 SDK 接收和解码，单凭它无法区分 UE 渲染线程与客户端解码耗时。每个阶段记录开始和耗时。若调用未返回，查看最后一个开始阶段和最终失败原因。

应用完成仿真启动后，运行时预检的所有尝试合计限时 60 秒。外部复核直接进入预检。超时仅终止只读预检子进程，操作和配置均为 `FAILED`，错误码为 `spawn_preflight_timeout`，`runtime_verified=false`。SDK 提前抛出的非业务异常归入 `spawn_probe_failed`，原因包含阶段。重新读取配置版本后使用新的请求 ID 复核。禁止用静态校验结果替代运行时通过。

在仓库根目录运行 `python -m pytest -q tests/test_editable_spawns.py tests/test_spawn_simulator.py tests/test_operator_api.py`。其中 `test_http_stalled_preflight_fails_and_releases_pending` 用 3 秒测试预算模拟永久阻塞，检查 HTTP 状态、清理和重新复核。真实联调按上面的请求顺序执行到应用并轮询操作和配置，确认 `COMPLETED`、`VERIFIED`、`runtime_verified=true`。本项无需创建任务或起飞。
