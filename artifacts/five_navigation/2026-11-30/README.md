# 五机基础任务：未通过，已安全收尾

受测提交 `6bec6d009cad11dec412d23e573e8a941903d925`，生产实现沿用 `e35e288`。FlyingExampleMap，原共享五机settings、导航/编队YAML与地图清单不变。默认YAML目标在已知方块内，本轮明确通过生产HTTP任务接口选择 `(15.5,-6,-2)`，V形、3m间距。领航终点及四个终端槽位通过已知地图预检，不把端点通过当成路径保证。

## 观察结果

- 正常任务启动器执行；Drone3在 `enableApiControl(True)` 进入原始RPC之前被 `guard_lifecycle` 以 `authoritative_snapshot_unavailable` 拒绝，未取得API、未武装、未起飞。
- 其余四架进入起飞，随后协同停止。原控制器四份结果均确认落地、解除武装与API释放。没有完成导航或编队任务，不做五机通过声明。
- 任务监督约94.97秒后报告 `FAILED / cleanup_unverified`。Drone3的会话被标记 `MANUAL_INTERVENTION_REQUIRED`，导致全队清理未验证；该机未武装不能被简单写成飞行后降落失败。
- 186次任务HTTP采样中有5次尚无新鲜运行时状态；11次不完整状态包含 `AirSim timestamp did not advance`（10次Drone1，1次Drone1+Drone2）。抽样不能精确重建Drone3守卫瞬间，不能唯一归因为CPU、GPU、网络、B、其他进程或某个快照字段。
- B日志只有服务断开后的重连信息，本次不足以评判B的槽位算法。没有启动后续点云订阅/额外摄像头场景。

## 恢复边界与安全收尾

通过原认证HTTP显式请求恢复，原恢复子进程先为Drone1开启API，再对已经解除武装的Drone1调用 `armDisarm(False)`，返回False，按原规则停止于 `recovery_disarm_unconfirmed`，没有将False猜测为成功。此前双机两种恢复场景通过不覆盖这个“部分飞机已完成清理、另一架从未接管”的混合场景。

本机SimpleFlight源码 `OffboardApi::disarm` 仅在Active/Armed/BeingArmed且API受控时返回True；已Disarmed会返回False。这与现场及先前成功解除武装记录一致，但False本身不是通用的“已解除武装”证据，不能直接放宽返回值检查。

专用只收尾脚本取得五机独占锁、核对同一UE PID及原始预检证据，并重新观察全部飞机落地静止。四机沿用同任务原控制器的成功解除武装回执；Drone3核对初始Disarmed、网关在原始API前拒绝、未取得API/未武装的结果与日志，并确认当前API关闭。仅经网关释放恢复进程重新开启的Drone1 API，不发送武装、起飞、位移或第二次解除武装命令。最终五机落地、静止、API关闭，正常退出所属UE。原任务和原恢复失败结果没有改写，另外保存 `terminal_cleanup.json`。

本轮其他机械臂项目的两个Python进程原样保留；硬件负载未隔离。最终进程/端口核对见 `final_process_check.json`。

## 下一步

1. 给首次控制权获取前的状态通道补足可诊断的有界等待/整队启动协调，仍只接受新鲜完整状态；为拒绝记录连接、完整性、错误与年龄，不延长0.6秒阈值。
2. 恢复流程识别各机已经完成的清理阶段，绑定同实例同任务可信回执，支持部分完成与从未接管的飞机；不能把任意False视为解除武装成功。
3. 补异常测试后重做五机基础任务，基础任务通过后再验证点云和相机负载。

本次只验证、诊断和归档，没有改生产代码或共享配置，未重复运行未受影响的全量测试。

`runtime.zip` 保存原日志、感知/派发审计、逐机CSV、公开HTTP与状态采样、原失败和单独收尾证据。凭据文件排除，生成的运行时swarm YAML去除B令牌后另存脱敏副本，原文件不修改。`source.zip` 为测试/收尾脚本与关键生产源码快照；`manifest.json` 为文件及ZIP成员SHA256。两个ZIP均校验CRC。
