# 实验性原生 LiDAR 错峰扫描

状态：安装.NET Framework 4.8 SDK后，隔离插件已编译并完成同DLL地面关闭/开启/关闭对照；实际扫描已错峰，状态采集长尾改善，但仿真总推进没有改善，真实五机仍因扫描过期失败。显式恢复确认五机落地/disarm/API关闭，所属UE退出。保持实验状态，未替换正式插件。详见[实际验证](../../docs/native_lidar_phase_validation_20261201.md)。

本机原生慢帧统计发现五机同步批量射线约7.6万次，查询约148ms，主控制Actor在同一个90帧统计窗口内最大约170ms。这是各节点窗口最大值，不是同一条调用栈的精确配对。详见[原生诊断](../../docs/native_lidar_timing_20261201.md)。

补丁保持每机原10Hz仿真扫描周期、150000 points/s、通道、视场、距离和点云生成逻辑，仅给各机首次扫描增加不同相位。后续按原FrequencyLimiter周期运行；不改仿真时钟、返回时间戳或Python状态/扫描时效。相位不减少总射线开销，不能保证总推进速度提高，也不能单独保证五机任务通过。

默认未设置`AIRSIM_LIDAR_PHASE_OFFSETS`时保持原始调度。首次非零相位等待为“原周期+相位”，防止仅等待相位就产生不足一个原周期的短扫描。初始reset输出仍沿用原逻辑，必须等待真实有效扫描通过原预检。相位需要在启动原生仿真实例前设置；Python应用本身读取该变量不会改变已编译的原插件。

## 准备与编译

`prepare_sandbox.py`只复制到新的独立工程目录，再修改副本中`LidarSimple.hpp`和`UnrealLidarSensor.cpp`，增加本目录的`LidarPhaseSchedule.hpp`。拒绝已有目录、原工程内部目录及不匹配的源码结构；不修改原工程或全局SDK。清单记录原始/补丁文件SHA256。副本不是新的验收地图版本，复制的地图资产应与原件逐项核对。

```powershell
python native/airsim_lidar_phase/prepare_sandbox.py --project D:/30817/Adrone/blocks/Blocks.uproject --destination D:/30817/Adrone/NativeLidarPhaseSandbox
& D:/30817/UE_4.27/Engine/Build/BatchFiles/Build.bat BlocksEditor Win64 Development -Project=D:/30817/Adrone/NativeLidarPhaseSandbox/Blocks.uproject -WaitMutex -NoHotReloadFromIDE -2022
```

本机副本已经准备，不要对同一路径重复准备。最初构建错误为`Could not find NetFxSDK install dir`；安装Visual Studio的.NET Framework 4.8 SDK后，MSVC 14.44、Windows SDK 10.0.26100完成编译，约78.08秒，退出码0。.NET 8/9运行时不是这个SDK。保留最初错误；没有跳过SDK检查、创建假头文件或修改引擎构建规则。

## 显式相位计划

```powershell
python native/airsim_lidar_phase/make_plan.py --settings configs/acceptance/settings_5.json --output <新的证据目录>/phase_plan.json
```

生成器不修改settings，拒绝重复的全队传感器名称、不合法名称和空/过大集合。本机五机计划为`LidarSensor1=0.000000000;LidarSensor2=0.020000000;LidarSensor3=0.040000000;LidarSensor4=0.060000000;LidarSensor5=0.080000000`。原生解析拒绝非有限/越界相位、重复条目、缺失当前传感器及格式错误。当前实现要求全队LiDAR名称唯一，未解决跨车辆同名传感器场景。

只能在补丁成功编译、加载DLL指纹已确认的隔离实例上做关闭/开启/关闭地面对照。将JSON的`value`通过子进程环境传给该实例，不写全局环境；每轮记录环境值、settings/map/原生DLL SHA256及UE启动日志。必须读到五条相符的`AirSimLidarPhase`日志及`opt_in=1`，避免对旧DLL设置无效变量后误称启用。原清单与新实验插件构建身份不同，要明确记录，不能复用旧实例的权威状态/恢复证据。

验证应包含：实际扫描时间戳推进、重复/倒退、完整视场覆盖、每机点数与周期、最大数据年龄、物理稳定性、状态采集、原生射线批量和主Actor长尾。发生异常就停止该实验；先确认地面/API关闭再退出所属实例。当前地面已观测实际错峰及36个方位区间有点，但不等于任意障碍检测覆盖证明；补丁五机仍失败，因此没有增加点云或相机负载，也没有将该调度设为正式默认。

## 已有检查

MSVC 14.44独立C++测试通过：计划解析、格式/非有限/边界/重复/缺失拒绝、首次完整周期等待及3ms离散周期计算。8项Python测试通过：计划生成、共享五机映射、重复名称拒绝、已有目标目录保护及源码不匹配时禁止复制。没有重跑未改变的飞行实现全量测试；此前全量1963项和6个子测试是原Python飞行实现的结果，不能替代原生插件的运行时验收。实际地面和失败飞行另有原始记录。
