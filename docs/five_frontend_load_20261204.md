# 五机前端后端订阅负载验收（2026-12-04）

使用真实C遥测/建图与相机应用，在隔离的127.0.0.1:8001/8781端口通过HTTP和WebSocket订阅。同一FlyingExampleMap、共享settings_5.json、formation_5.yaml及声明的10米前进开发任务，保留0.6秒时效和全部安全门控。没有新增飞行控制入口，也没有修改共享settings或YAML。

这是后端API、点云传输及图像采集负载测试，未运行浏览器WebGL渲染，不能报告浏览器FPS。显示地图与飞控感知分别计时；显示源停止发布后按原规则变为STALE，不续期旧数据。完整状态样本保留，不把状态消息数量当作点云帧数。

无额外订阅基线已完成五机全流程（five_cleanup_handoff_20261204.md）。首次点云轮在点云产生前触发启动屏障竞态，失败及独立安全核验见startup_barrier_clock_20261204.md；该失败不算点云负载通过。修复后复测如下；不同阶段为有限样本，不据此声称算法普遍提速。

## pointcloud_only

提交6cdf4608990576d7a92eaa2d0ec715d81e8767b8；五机全流程通过，观察时长235.49秒，采样最小机间距离2.99957米，非地面碰撞0。终点固定航向槽位稳定3.107秒。

接收真实二进制点云230帧，显示地图最多24142点；全部观察阶段状态分布{'WAITING': 24, 'LIVE': 161, 'STALE': 42}（包含启动等待和降落后源停止阶段）。额外相机视角0，每路请求0FPS、全局采集预算10FPS，实际HTTP成功帧0，保存各视角样帧0。请求值不等于实际采集FPS，预算及慢RPC回退保持开启。

五机控制频率19.98～19.98Hz，感知年龄P95最大115.21毫秒，感知过期及控制超时停止合计0.0。全部降落、解除武装、API释放后关闭本轮观察器和仿真；详见artifacts/frontend_load/2026-12-04/pointcloud_only。

## pointcloud_two_cameras

提交c26417e985499cc5d985c0e7c3d25fdeae527928；五机全流程通过，观察时长235.03秒，采样最小机间距离2.99951米，非地面碰撞0。终点固定航向槽位稳定2.866秒。

接收真实二进制点云229帧，显示地图最多24000点；全部观察阶段状态分布{'WAITING': 23, 'LIVE': 152, 'STALE': 42}（包含启动等待和降落后源停止阶段）。额外相机视角2，每路请求5FPS、全局采集预算10FPS，HTTP成功响应数（含缓存）2157，保存各视角样帧2。请求值不等于实际采集FPS，预算及慢RPC回退保持开启。

相机预算观测：{"Drone1/first": {"sampled_unique_captures_lower_bound": 216, "effective_fps_limit_median": 1.4568931131061982, "note": "Backend-reported budget limit, not measured browser FPS; status sampling can miss captures"}, "Drone1/third": {"sampled_unique_captures_lower_bound": 216, "effective_fps_limit_median": 1.4568931131061982, "note": "Backend-reported budget limit, not measured browser FPS; status sampling can miss captures"}}。

五机控制频率19.97～19.98Hz，感知年龄P95最大115.11毫秒，感知过期及控制超时停止合计0.0。全部降落、解除武装、API释放后关闭本轮观察器和仿真；详见artifacts/frontend_load/2026-12-04/pointcloud_two_cameras。

## 十路图像：扫描时间戳停滞，未通过

源提交 eda581e，运行 five_load_c10_20261204_132132_live。修复启动文件读取重试后，五机实际起飞，订阅器接收20个二进制点云帧并保存十个相机样帧。Drone5在13:22:18发现LiDAR原始时间戳连续5次未推进，持续0.506秒，触发原有0.5秒停滞判定；最终网关以invalid_lidar_frame_at_gateway拒绝。该帧附近RPC约12毫秒，不能将此故障归结为之前的300毫秒慢RPC。没有放宽停滞或0.6秒网关时效。

本轮总计81.65秒，最小采样间距2.94465米，非地面碰撞0；飞行验收失败。Drone1～4自动完成降落、解除武装和API释放；Drone5要求人工介入，随后在旧控制进程停止后通过现有显式恢复流程完成降落、正向解除武装回执和API释放。恢复独立验证五机cleanup_verified=true后正常关闭自有仿真。成功恢复不把本轮飞行结果改写成通过。

完整失败、观察器、生命周期和显式恢复证据见artifacts/frontend_load/2026-12-04/ten_camera_lidar_stall。十路的负载关系尚需对照，不能仅凭一次停滞判定GPU或图像服务为唯一根因。

## 十路地面采集机制核验

在独立自有实例、不接管且五机落地状态下，通过AirSim控制台只读getall核验SceneCaptureComponent2D属性。十路请求前后，bCaptureEveryFrame=True及bCaptureOnMovement=True均为原有三路；活动Scene视角由3变为10。新增视角已按需采集，不能把源码中可能的逐帧配置推断为本机新增七路持续渲染。没有修改引擎属性、共享settings、YAML或地图资产。

无摄像头、十路capture_utilization=0.5、十路0.25各观察40秒，五机均未接管、不飞行；各组扫描时间戳观测间隔超过0.5秒的次数：{"no_camera": 0, "ten_cameras_half_budget": 0, "ten_cameras_quarter_budget": 0}。这次地面样本未复现飞行停滞；顺序试验、短样本及半预算阶段约2秒回归测试负载均限制结论，不能证明调低预算已修复。首次探针误用统一LiDAR名称而退出，后按共享settings实际LidarSensor1～5重测，保留两次记录。详见artifacts/frontend_load/2026-12-04/ground_camera_profile。

网关现补充gateway_invalid_lidar日志：原始invalid_reason、扫描编号、点数、请求开始/接收/拒绝时间及缓存扫描编号，拒绝原因码不变。三项回归覆盖stale、rpc_error、missing_sensor，确保无效原始帧仍拒绝、无派发、无缓存扫描续期；网关与接线相关测试59项通过。
