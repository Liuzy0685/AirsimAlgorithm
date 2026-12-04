# ModularLowPolyCity 当前轨迹避障任务

在 `D:\30817\Adrone\AirsimAlgorithm-git` 的 PowerShell 运行：

```powershell
.\scripts\run_modular_city.ps1 -Fly
```

这会执行现有 `AutomaticMode` 的 `trajectory` 分支，包括配置中已启用的自适应候选曲线、局部障碍记忆、轨迹选择和最终安全检查。它使用实时 LiDAR 做未知环境局部避障；地面网格校验只负责启动准入，没有把城市模型当作规划器的已知障碍地图。不带 `-Fly` 时只做地面预检。

脚本在 RPC 未启动时打开独立城市游戏窗口，明确使用本目录下的单机 Disarmed settings。已有 RPC 时不会重置或覆盖它；实际机群、settings 或标记不匹配会拒绝起飞。编辑器无需点击 Play。默认工程为相邻 `Map\CityAirSimSandbox\Blocks.uproject`，其他机器可传 `-Project`、`-EditorExe`、`-PythonExe`、`-Dependencies`；需要现有 Python 依赖和 AirSim PythonClient。

## 本次绑定的地图与任务

- 地图：`/Game/CityMaps/ModularLowPolyCity`。
- 配置：`configs/city/modular_low_poly_city/{settings_1.json,flight_1.yaml,mission.json}`。
- 单机：Drone1，实际出生位置使用真正的 PlayerStart 类实例 `CityProbePlayerStart`；用户标签为 `PlayerStart` 的对象实际是普通 Actor。
- 已把原先接入时创建的 CityProbePlayerStart 的 XY、朝向对齐到用户 PlayerStart，Z 保持 100cm；没有修改用户 PlayerStart / MissionEnd 的任何坐标。
- UE 原点厘米：`[1340,9020,100]`；PlayerStart 标记 `[1340,9020,380]`，MissionEnd `[8550,2830,0]`。
- 任务使用标记的 XY，当前终点相对起点为约 `(72.1,-61.9)m`，直线距离约95m；巡航高度为原点相对 NED Z=-2m。标记 Z 不作为起飞高度或地形跟随指令。
- 为覆盖这条用户指定任务，城市入口显式允许110m圆形任务围栏，并叠加城市 XY 边界。其他入口默认50m上限保持原样。边界只是活动范围，不能证明内部没有障碍。
- 地面仅采用这份地图记录且运行时复核的87个精确对象名。保留静止、落地、法线、穿透深度与新碰撞事件判断；没有全局放行 `Object_*`，没有放宽感知时效。

当前保存 `.umap` SHA256：`0e84a36e7163a7175c2ec357edfd8de23429327e755bf557897b1a5069250fde`。标记和地图保存后发生变化会拒绝起飞，需要重新核验更新任务资料。原地图备份仅在本机 `AirsimAlgorithm-feature-wang\tmp\city_mission_prepare\ModularLowPolyCity_before_spawn_alignment.umap`，SHA256 `e418c50d5beecd104e429c3bdade63eb85ae499b5de490f1e1ddfbd324549381`。UE二进制资产没有随代码提交；其他同学需要同步对应工程和资源，不能只复制JSON绕过校验。

AirSim 网格顶点为运行世界原点相对的 UE 轴向厘米，校验时对编辑器绝对坐标减去已核实的原点。只使用 indices 实际引用的顶点计算 AABB，避免将接口多分配的数组尾部当作几何。此校验不是碰撞网格全部依赖的完整哈希清单。

## 停止与结果

控制台会打印此次 `runs/city_trajectory_<时间>` 路径。需要停止时，在另一个 PowerShell 创建打印路径下的 `STOP` 文件，例如 `New-Item -ItemType File '<本次运行目录>\STOP'`。控制器会经既有停止/降落流程处理；不要用结束进程代替降落。结果必须同时检查到达与清理状态。`MANUAL_INTERVENTION_REQUIRED` 不能当作已落地或已释放控制权，也不能直接重跑。

本次接入已完成真实城市实例的只读准入验证；**尚未证明这条95m路线能到达并完成降落**。路径、传感器负载和局部脱困仍要由实际 `-Fly` 运行日志确认。这不是五机配置，也不表示前端地图切换或编号多机标记已经接通。

验证：最终完整回归1996项测试及6个子测试全部通过；城市入口/地面/命令行针对性53项通过，自动飞行及共享清理相关97项通过（这些集合有重叠，不能相加）。真实只读预检与测试XML见 artifacts/city_trajectory/2026-12-01/。

2026-12-02：城市入口新增路线关键点与滚动子目标，使用本目录 trajectory_1.yaml；配置、已观测空间要求、固定高度及恢复行为见 [子目标接入说明](route_subgoals_20261202.md)。实际城市航线仍待验收。
