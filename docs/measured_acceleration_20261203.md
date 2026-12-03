# 带初始加速度的真实城市飞行与离线回放（2026-12-03）

## 飞行采集

代码基线30cc57b；使用仓库已有 ModularLowPolyCity 地图、settings_1.json、flight_1.yaml 和 trajectory_1.yaml。先只读预检，再执行现有避障控制器。新五次曲线和多段链没有参与速度派发。本次没有开启新的前端或相机负载。

运行目录：runs/city_trajectory_20261203_164518。任务成功到达，日志控制阶段209.13秒，路径累计117.23米，最终距离0.17米；平均控制频率19.98Hz，控制周期P95为52.12毫秒，感知快照年龄P95为112.78毫秒，无控制超限停止/感知过期悬停。以上为本轮日志指标，不是新算法提速证据，也不能把轨迹日志的估计净空当作连续实测机体净空。

随后正常降落，确认地图支撑面Object_138接触、解除武装、释放API控制权，最终CONTROL_RELEASED、cleanup_verified=true。确认这些结果后，正常关闭本轮唯一的独立仿真实例；没有强制关闭编辑器，没有重置或传送无人机。

这是一次采集运行，未做交错重复对照。此前另一轮195.34秒，本轮209.13秒；两轮均使用原控制器，不能把差异归因于新的离线原型或加速度字段，也不能声称当前实现已经更快。

## 新数据与拒绝诊断

取得8份带同次状态加速度和时间戳的快照，其中7份可产生可比较前视。第一份加速度水平模约0.689m/s²，高于当前离线模型选取的0.35m/s²总加速度界限；这不是“仿真一定不安全”的结论，而是该边界状态不满足当前候选模型的前提。

增加明确的 initial_acceleration_exceeds_model_bound 拒绝，保留原输入，不截断、不改成零。即使曲线内部后续满足界限，其起点已超界，也不能宣称整段都满足此界限。

另提供显式 --assume-zero-acceleration 诊断反事实选项，用于同输入对照；始终保存原测量向量，并标记 diagnostic_zero_override，不进入飞行控制。

本次实测加速度回放结果：1份超出初始模型界限、5份未找到通过条件的完整链、1份有候选、1份前视不足。零假设反事实也是1份有候选，但拒绝原因和各时长可行性不同，因此仅比较“通过数”会漏掉状态差异。当前模型及有界搜索没有证明不存在可行轨迹。

新模块本轮离线分析最长约33.89毫秒，超过12毫秒参考预算；这还不包括前处理和IPC，不能接入在线决策。需要继续完善起始状态到路线的接续，并建立可中断的计算预算及控制器跟踪验证，不能通过放宽0.6秒感知时效或0.9米硬净空解决。

## 验证与复现

本轮相关测试52项通过，包含初始加速度超界拒绝、反事实与测量来源区分、既有多段接续/前视/回放检查。完整状态链路回归记录见前一提交的 artifacts/acceleration_context/2026-12-03。

```powershell
python scripts/analyze_corridor_chains.py --snapshot artifacts/measured_acceleration/2026-12-03/snapshots/flight_route_replay_01.json.gz --output-json runs/measured.json
python scripts/analyze_corridor_chains.py --snapshot artifacts/measured_acceleration/2026-12-03/snapshots/flight_route_replay_01.json.gz --assume-zero-acceleration --output-json runs/zero_counterfactual.json
```

证据位于 artifacts/measured_acceleration/2026-12-03：8份原始冻结快照、两种明确标记的回放、飞行结果、关键清理日志、测试输出和SHA256来源记录。完整飞行日志保留在本机运行目录。
