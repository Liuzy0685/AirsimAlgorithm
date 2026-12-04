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
