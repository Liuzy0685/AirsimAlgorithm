# 异常恢复地面证据：离线验证

基线提交：`cd1156d1ff9fa6832b658844014a5ee0979405e9`。本目录的 `source.zip` 保存本次实现与测试源码，`manifest.json` 保存逐文件 SHA256 和报告摘要。未启动 UE、未发送飞行命令、未进行真实恢复验收。

修改解决两处证据缺口：实际任务启动前重新采集的地面/碰撞记录不再被丢弃；恢复接管前已经发生的触地，可以在同实例、同配置且稳定接触的严格条件下，参与 SDK 落地标志滞后的确认。接管时碰撞基线没有回拨。服务端证据不能由前端请求注入。

碰撞精确名称、地面高度、速度、法线、穿透、新事件、原状态时效、控制锁、最终控制权及解除武装/API释放前复查均保留。墙体碰撞即使脉冲已消失也检查；新增碰撞历史倒退检查。缺失或无效证据不允许历史接触确认。

Windows本地进程身份检测使用只读TCP监听表和进程创建时间，避免仅凭PID复用旧记录。原生测试创建短时随机端口监听，核对当前Python进程PID后关闭，不接受连接、不模拟飞行服务。此身份不识别同进程reset/关卡重载/瞬移；这些操作后必须重新安全检查并建立新任务。当前操作接口只支持本机41451；身份不可用时不启用历史接触分支。

## 结果

- 相关测试：108通过，3.90秒，报告 `regression.xml`。
- 全量测试：1911通过，6个子测试通过，262.25秒；JUnit统计1917项，零错误、失败和跳过，报告 `full_regression.xml`。
- 相关命令：`python -m pytest tests/test_ground_reference.py tests/test_recovery_landing.py tests/test_operator_api.py -q --junitxml=runs/operator_ground_recovery_20261129/regression.xml`。
- 全量命令：`python -m pytest tests/ -q --disable-warnings --maxfail=1 --junitxml=runs/operator_ground_recovery_20261129/full_regression.xml`。

相关测试包括：接管前触地且SDK标志滞后、稳定时间/帧数、缺失证据、进程替换、配置错配、墙体、异常法线/深度/速度、高度错配、时间冻结/倒退，以及启动前刷新、服务端持久化与恢复请求传递。模拟用例中的确认结果不能代替真实飞行验收。

接口不变：认证操作员显式调用 `POST /api/v1/missions/{mission_id}/recovery-land`，返回202仅表示受理。仍保留原始失败，不会失败后自动强制降落。完整说明见 `docs/前端联调与恢复_2026-11-22.md`。
