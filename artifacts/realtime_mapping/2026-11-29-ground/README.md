# 真实 LiDAR 地面采集证据

本机 FlyingExampleMap、原五机 settings，Drone1 读取16帧真实仿真 LiDAR，原始点数10224～10345。关卡/清单哈希/已知对象变换、运行时settings与公共NED转换核对通过。传感器安装偏移和出生偏移检查通过，没有重复加偏移。

全部五机采集前后及每帧前后均检查落地、静止、API关闭；无解锁、起飞、移动、降落或API获取。结束后所属UE实例正常退出。原始recording和UE日志在ZIP中，采集报告包含碰撞对象与时间戳等观测。

实际运行的网页服务已切到这段真实历史扫描；HTTP WebSocket四帧检查通过，明确mode=replay / source_kind=live。source_kind表示数据原本来自真实采集，mode表示当前是历史回放，两者不可混淆。地面不移动，只验收传感器/坐标/传输/录制链路，不证明飞行拼接、避障效果或控制负载。

193项相关Python测试和3项Node协议测试通过。用户确认的是此前合成预览的基本显示，不是完整交互矩阵，也不是本次真实飞行验收。复现命令和约束见仓库docs/realtime_mapping.md。
