# 实时三维局部地图接入与验证

本版本在现有操作台增加 Three.js 三维点云面板，支持离线回放、协同控制器已有 LiDAR 的只读导出、局部表面累积与实时展示。保留任务控制、二维选点、相机和编队接口。它使用 AirSim 提供的传感器位姿，不是自主定位 SLAM；不提供 RGB-D 彩色表面重建，也不把展示地图送入规划或安全网关。

## 拉取与依赖

开发分支为 `feature/adaptive-local-trajectories`，已合入 `origin/main` 的 `686cd94` 和 C 的 `feature/frontend-operator-console` 的 `1f9a9ea`。共享 settings、导航和编队 YAML 未改动。已有 Python 环境安装项目 requirements 即可，不需要 Open3D、ROS 或新的相机配置。

Three.js 0.180.0、OrbitControls 及 MIT 许可证随仓库固定提供，浏览器不从 CDN 下载脚本。来源与文件哈希见 `frontend/static/vendor/three-provenance.json`。运行时需要支持 WebGL2 与 import map 的浏览器；不支持时三维面板提示失败，原操作台仍可使用。

## 先运行离线回放

在仓库根目录、已激活项目 Python 环境的 PowerShell 中运行：

```powershell
python scripts/generate_mapping_demo.py --output runs/mapping/synthetic_demo.jsonl
python -m telemetry.server --mapping-replay runs/mapping/synthetic_demo.jsonl --mapping-loop
```

打开 `http://127.0.0.1:8000`。生成器拒绝覆盖已有文件；再次生成时用新的输出文件名。合成场景包含地面、三根柱体和墙面，界面持续显示“合成数据回放 · 非实测”。它仅用于坐标、累积、协议和交互调试，不是 AirSim 实测，合成采样也不模拟遮挡射线。

不带 `--mapping-loop` 时播完保留最后一帧并显示“回放完成”。循环播放会重置地图会话。回放不叠加当前真实任务、静态地图与实时机群，避免将不同场景混在一起。原遥测连接失败不影响点云回放；服务可能报告未连接 A 状态服务，这是没有启动飞行服务时的正常状态。

## 接已有控制器的实时数据

### 首次联调先做地面真实扫描

已有 AirSim 实例运行并加载所选关卡、全部飞机落地静止且 API 控制关闭时，可使用专用只读采集器。该采集器不会启动仿真、获取 API 控制、解锁、起飞、移动或降落；每帧采集前后检查全部飞机的落地/速度/API 状态。关卡、地图哈希、参考对象、settings 与公共坐标必须通过核对。

```powershell
python scripts/capture_mapping_ground.py --settings-json configs/acceptance/settings_5.json --map-manifest configs/operator/flying_example.json --blocks-project "D:\blocks\blocks\Blocks.uproject" --engine-log "D:\blocks\blocks\Saved\Logs\Blocks.log" --samples 16 --output runs/mapping/ground_01.jsonl --spool runs/mapping/ground_live/Drone1.scan.json --report runs/mapping/ground_01_report.json
```

工程与 engine-log 必须改成本机本次实例的实际路径；输出记录和报告必须是新文件。采集器检查 SensorLocalFrame、传感器实测位置与机体位置/安装偏移是否一致，避免对已经位于公共坐标的点云再次叠加出生偏移。当前只支持零出生旋转和单个显式 LiDAR 的共享配置。

可同时运行 `python -m telemetry.server --mapping-spool runs/mapping/ground_live/Drone1.scan.json` 观察实时采集，结束后显示过期。也可在采集结束后用 `python -m telemetry.server --mapping-replay runs/mapping/ground_01.jsonl --mapping-loop` 查看历史回放。地面不移动，因此不能用它验收飞行拼接、控制负载或全场景覆盖。

2026-11-29 本机 FlyingExampleMap 实测16帧通过，使用未修改的五机 settings：每帧10224～10345个原始点、导出3408～3449点；传感器局部位置与机体/安装偏移误差最大约3×10⁻⁹米；公共坐标和地图身份核对通过。五机前后均落地、静止且API关闭，所属仿真实例正常退出。页面基本显示已由用户确认；这不代表所有交互项均验收。

### 飞行时复用已有采集

第一版只导出指定一架飞机，默认 Drone1。实时导出目前接在 `SwarmFlightBridge`，因此适用于现有协同任务控制器，包括只展示 Drone1 的双机/五机任务；独立的旧单机 automatic 控制器尚未接入导出。地图服务与前端不读取 AirSim RPC。

在启动现有控制器或 operator API **之前**，在同一 PowerShell 设置：

```powershell
$env:UAV_MAPPING_SPOOL = Join-Path $PWD 'runs/mapping/live'
$env:UAV_MAPPING_VEHICLE = 'Drone1'
# 在此终端按原联调文档启动现有 API/协同任务，让子进程继承这两个变量。
# 地图服务只观察数据，不能启动或批准飞行。
```

另开已激活环境的 PowerShell，进入同一仓库：

```powershell
python -m telemetry.server --mapping-spool runs/mapping/live/Drone1.scan.json --mapping-record runs/mapping/flight_01.jsonl
```

`--mapping-record` 可省略。记录文件只允许新建，不覆盖旧记录。完成采集后可用 `--mapping-replay runs/mapping/flight_01.jsonl` 回放实际历史数据，界面显示“历史扫描回放 · 非实时”。控制器仍必须按原有安全流程停止/落地/释放；关闭地图网页不改变飞行状态。

移除环境变量后，之后启动的控制器不再导出：

```powershell
Remove-Item Env:UAV_MAPPING_SPOOL -ErrorAction SilentlyContinue
Remove-Item Env:UAV_MAPPING_VEHICLE -ErrorAction SilentlyContinue
```

这不会改变已经运行的进程。首次连接实时地图之前，仍需先解决当前任务目标有效性和飞行预检问题；尤其不能直接重飞 FlyingExampleMap 中已判定落入方块的旧目标。参见 `flying_example_five_no_motion_20261124.md`。

## 数据链路与资源限制

控制器已有有效点云 → SensorLocalFrame 到局部 NED → 已有公共 World NED 转换 → 有界展示副本 → 后台原子替换 spool → 独立地图服务 → 同源 WebSocket → Three.js。

- 默认导出关闭。启用后最多 2 Hz，每扫描最多 4000 点；控制线程只做有上限的抽样/复制和非等待提交。后台队列只保留一个待写扫描，新数据覆盖旧数据。IO 失败不会向飞控调用者抛出，后台记录告警。
- 读取已有扫描，不增加 LiDAR RPC。导出仍有复制与 GIL 开销，必须进行开启/关闭对照，不能声称零开销。网关继续用原始请求时间判断时效，导出不会刷新扫描年龄。
- 独立地图服务按 0.20 m 体素去重，保留扫描位置周围 20 m、最近 20 秒（源仿真时间）内的表面点，最大 24000 点。参考地面网格不是扫描结果。此缓存不是空闲/占据/未知概率地图，不把无点区域认作可通行。
- 暂未做动态物体分类，队友等移动物体可能留下短时残影，最长受保留窗口限制。不能把该展示缓存当作安全障碍记忆。
- 实时数据超过 2 秒显示过期；这仅是展示提示，未改变飞行的既有时效限制。旧数据保留供查看。文件损坏、时间异常和断线分别提示，不生成假扫描。
- 每个浏览器客户端只读，慢客户端发送等待有上限，不建立无界推送队列；最大 8 个订阅。每次发送完整的**有界局部快照**，没有重发全局历史地图。后续如需更大规模再引入块增量和 LOD。
- 暂停按钮只暂停画面，服务继续接收，浏览器只保留最新待显示帧。继续时追到最新帧；重连自动取得完整局部快照。页面隐藏时停止渲染，点云几何缓冲复用。

## 协议

`GET /mapping/status` 返回模式、会话、版本、点数、源时间、处理状态和录制结果。`WS /ws/mapping` 仅同源订阅，不接受任务命令。沿用遥测服务的本机绑定，不开放远程访问。

状态消息为 JSON `mapping.status`。几何消息为二进制：4 字节小端无符号 JSON 头长度、UTF-8 JSON 头、连续小端 float32 XYZ。JSON 头包括 `type=mapping.snapshot`、`version=1`、`frame=world_ned`、`encoding=float32-le-xyz`、`session_id`、`revision`、来源车辆/流/序号、`mode`、`source_kind`、原始采集时间、十进制字符串仿真纳秒、扫描位置/轨迹及点数。

控制器 spool/录制采用逐行 `mapping.scan` JSON，字段验证定义在 `mapping/pointcloud_stream.py`。一个 JSON 行不超过 512000 字节，快照最多 24000 点。大纳秒时间戳使用字符串，避免 JavaScript 丢失整数精度。服务状态与地图快照明确 `flight_authorized=false`。

坐标均以米为单位。Three.js 仅在显示边界执行 `(x,y,z)_NED → (x,-z,y)`，保持右手系。传感器安装偏移已参与转换，不可再次叠加。无人机图标来自已有有效遥测，青色扫描位置来自传感器，二者不混称。实时叠加层需人工确认来自同一仿真实例；本版没有跨源场景身份认证，也未实现三维选点/飞行中修改终点。

## 验证与后续

自动测试覆盖坐标转换、包长度与非有限数拒绝、体素去重、范围/历史/容量限制、流重置、阻塞磁盘时队列限制、原扫描时间保持、导出到实时服务/录制再回放、损坏记录、同源门控和重连完整快照。

用户已手动确认回放页面基本显示正常；浏览器自动化访问仍被保存的权限设置拒绝，因此完整交互矩阵未由自动化验收。手动检查暂停/继续、全景、跟随、网格开关、窗口缩放、回放完成与刷新重连。真实 LiDAR 地面采集已完成，飞行负载对照尚未进行。

下一步先做合法任务下的单来源真实采集，比较开启/关闭地图导出和不同相机负载的控制周期、RPC 与网关年龄；然后才扩展 RGB/Depth 同步、内参标定、彩色点云及 TSDF。是否引入 RTAB-Map 自主定位，作为独立研究阶段决定。

## 双机飞行负载初测

2026-11-29 完成一组串行关闭/开启地图导出的双机飞行。使用原 `settings_2.json`、`swarm_2_navigation.yaml`、`formation_2.yaml` 和 FlyingExampleMap；领航终点 `(15.5,-3,-2)` 与终端槽位先经过已知地图检查，运行时关卡与已知对象变换也经过核对。两轮实际 Python 源文件哈希和配置哈希相同，未修改飞行参数、安全阈值或地图资产。

| 指标 | 关闭导出 | 开启导出 |
| --- | ---: | ---: |
| 任务验收 | 通过 | 通过 |
| 领航机平均控制频率 | 19.99 Hz | 19.97 Hz |
| 领航机控制周期 P95 | 50.65 ms | 50.66 ms |
| 领航机感知快照年龄 P95 | 105.56 ms | 105.37 ms |
| 跟随机控制周期 P95 | 50.74 ms | 50.76 ms |
| 跟随机控制超时警告 / 超时停止 | 0 / 0 | 1 / 0 |
| 网关拒绝 / 非地面碰撞事件 | 0 / 0 | 0 / 0 |
| 最小观测机间距离 | 3.00 m | 3.00 m |
| 地图订阅端收到快照 | 0 | 153 |

开启导出时单个独立地图服务及订阅端运行，最大局部点数达到24000上限。消费者接收时的源数据年龄中位数约727 ms、P95约1035 ms，包含采集/导出/服务轮询/推送，不等同于网络耗时，也不是飞控安全网关年龄。两轮感知过期计数与超时停止均为0；两架飞机分别以领航任务完成/全队协同结束退出，实际落地、解除武装、API释放及UE退出均确认。

这只是各一轮、先关后开的试验，不能宣称性能提升、零开销或统计上的无退化。原网页保持地面历史回放不变，实际飞行点云由独立本机订阅端接收，因此未验收浏览器实时渲染负载。没有增加相机流，没有测试五机、窄通道或交叉冲突。默认策略未记录成功派发时的最终网关年龄；表中感知快照年龄不能替代它。另一次最初启动因地面尚未稳定而在控制器启动前被阻止，后来确认地面/API释放后安全退出，原记录单独保留。

`run_swarm_acceptance.py --map-manifest` 现在会在任何飞机RPC前拒绝已知无效终点，并将清单传给原启动器再次检查；其源码清单同时纳入mapping与telemetry模块。205项相关Python测试与3项Node协议测试通过。

原始日志、实际飞行点云、逐轮结果及分析工具见 `artifacts/mapping_flight_ab/2026-11-29/`。继续验证应先增加重复次数和最终网关派发年龄观测，再逐步扩展相机/五机负载。当前网页可切换为本次飞行记录回放，模式仍明确为“历史扫描回放”，并非飞机仍在飞行。
