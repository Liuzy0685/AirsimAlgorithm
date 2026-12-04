# 原生 LiDAR 参数传递性能实验

实验状态；不是飞行验收，也未替换正式 Blocks 插件。

`UnrealLidarSensor::shootLaser` 原实现逐射线按值传递 `LidarSimpleParams`。此实验只把头文件和实现的这一参数改为 `const LidarSimpleParams&`，其生命周期限于同步调用；点云生成、扫描周期、射线数量、姿态运算、碰撞查询、分割ID读取、返回时间戳均保留。是否减少端到端耗时必须实测，不能仅由消除复制推断。

准备器只复制新独立工程，拒绝已存在或与原工程有包含关系的目的目录，并在创建副本前核验源码签名。复制后验证原源码未变、所有 `.umap` 哈希一致，保留源码文件换行。该检查不是整个工程文件的完整版本锁定。共享 settings 和编队 YAML 不修改。

```powershell
python native/airsim_lidar_param_ref/prepare_sandbox.py --project <原Blocks.uproject> --destination <新实验目录>
python native/airsim_lidar_param_ref/prepare_sandbox.py --project <同一原Blocks.uproject> --destination <新基线目录> --baseline-value-copy
```

两份副本应使用相同 UE4.27/MSVC 工具链各自构建：

```powershell
& <UE4.27目录>/Engine/Build/BatchFiles/Build.bat BlocksEditor Win64 Development -Project=<副本目录>/Blocks.uproject -WaitMutex -NoHotReloadFromIDE -2022
```

启动每份副本后应核验进程实际加载的 AirSim DLL 路径和 SHA256。源码清单不能替代运行时 DLL 核验。仅地面按基线/实验/基线顺序比较仿真与墙钟时间推进比、各机扫描间隔、点数和 RPC 时间；每轮开始/结束确认五机静止落地、API关闭，再正常关闭该轮实例。地面采样不连接飞控，不等同于起飞、编队或复杂协同避障通过。

准备器测试覆盖 LF/CRLF 字节保持、仅两处签名变化、原工程与地图不可改写、不支持源码在复制前拒绝、已有/嵌套路径拒绝，以及未修改的匹配基线复制。实际构建与地面对照结论见仓库相应验证文档；只有实测收益与安全流程均满足后，才能考虑后续受控飞行或推广。
