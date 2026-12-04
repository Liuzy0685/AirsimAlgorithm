# 同次状态样本的加速度诊断上下文（2026-12-03）

## 问题与修改

此前 VehicleState 只保留位置和速度，没有保存 RPC 已返回的 linear_acceleration；因此旧轨迹快照无法还原初始加速度，离线曲线只能显式假设为零。

现增加可选的 `linear_acceleration_ned_mps2` 字段。StateReader 从同一次 getMultirotorState 的 kinematics_estimated 实例字段读取，只有明确返回且三个分量均为有限数值时才保存；缺失、Python 类默认零值、布尔值、字符串、NaN/Inf 都记为 None。没有增加 RPC，没有用相邻帧差分伪造同次测量。

StateProvider 转到公共坐标系时，对加速度应用与速度相同的固定旋转，不加位置平移。既有外部状态 wire 协议未增加必填字段。

局部规划请求和受限回放快照增加 acceleration_xy、同次 AirSim timestamp 和本机接收时刻。它们仅用于诊断；原规划器和速度派发逻辑不读取新加速度字段作控制决策。旧 v1 快照缺少这些字段仍可读取，可选加速度形状或数值非法时拒绝恢复。

多段离线分析有加速度时使用指定向量，缺失时仍显式标记为零假设，不能把旧快照描述成已测得初始加速度。RPC 的 estimated 值仍需现场核对坐标、噪声与时延，不能等同于经过实飞验证的边界状态。

## 来源核对

本机 AirSim-main 的 `AirLib/include/api/RpcLibAdaptorsBase.hpp` 将 KinematicsState 的 linear_acceleration 与 `s.accelerations.linear` 双向映射；PythonClient/airsim/types.py 的 KinematicsState 有类级零向量默认值。因此采用“实例明确返回”检查，避免把未返回字段的默认值当成测量。源代码核对不是传感器精度或同步性能的实测结论。

## 验证和限制

测试覆盖明确返回/缺失/类默认/异常数值、公共坐标旋转且不污染原状态、快照深拷贝和旧快照兼容。完整回归2235项及6项子测试通过（264.18秒）。随后补充2项数据链路测试和1项诊断来源测试，并将底层零加速度标记改为仅描述边界值；最终相关测试96项及6项子测试通过。没有重复把后续新增测试计入前次完整回归。测试输出见归档。

未启动新仿真，未新增飞行 RPC，未改变0.6秒感知门控、碰撞门控或安全净空，也没有让新的曲线派发飞行。下一轮需要采集带新上下文的真实快照，检查估计加速度的有效性，再开展受预算约束的影子运行。

底层曲线报告使用 `initial_acceleration_boundary_is_zero` 仅说明指定边界是否为零；是否采用零假设由快照分析层的 `initial_acceleration_assumed_zero` 标记，避免将测得的零值与缺测假设混淆。
