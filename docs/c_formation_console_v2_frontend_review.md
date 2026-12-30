# C 侧编队控制台 V2 补齐与验收记录

评审契约：`docs/formation_console_v2_contract.md`（统一基线 `77c8c45`）。按组长后续指示，实际工作起点为 B 分支 `f7c09cb`，C 工作分支为 `feature/c-formation-console-v2-contract`。本次仅修改前端、测试和说明；B 分支已有执行层改动的 A 审核状态不因本次工作改变。

## 本次完成

| 要求 | 实现及边界 |
| --- | --- |
| 能力驱动 | 保留五种名称，继续由 `capabilities.shapes` 决定可提交集合。纯契约测试补充扩大/收回集合、拒绝 `circle` 别名；浏览器验证三种禁用及五种自动启用。没有修改公布常量。 |
| 运行时变队 | RUNNING 且接口支持、B 心跳在线、没有待处理请求或恢复阻断时，队形/间距可编辑；终点仍锁定。发送期间防重复提交，出生点版本与能力校验仍保留。 |
| 变队状态 | 分别显示 requested、applied（附版本）、effective、A 返回的 physical_settled；显示 B 通道在线/离线/未知及最近 B 回执原因。历史 B 回执不覆盖当前操作结果。 |
| 操作与失败记录 | PENDING、DEFERRED、APPLIED、REJECTED 按真实回报显示；APPLIED 明确不是物理收敛。现有日志区域保留状态变化、原因、版本和请求 ID，去重并限制100条；属于当前页面会话记录，不能替代后端持久证据。 |
| 失联与重连 | B 离线或有待处理请求时禁用变队；状态过期时实际模式未知。任务 API 失联或手动断开时不继续显示当前已收敛；重新连接沿原只读恢复查询，不重发变队。 |
| 预检 | 沿用真实请求耗时与出生点异步粗状态，不添加七阶段假进度。浏览器补测 APPLYING → VERIFYING → VERIFIED，以及 FAILED 错误和禁止创建任务。 |
| 任务进度 | 继续显示真实任务阶段和逐机清理结果，不生成百分比。显示后端创建时间与 performance.now() 实测的本页观测跨度；终态停止，刷新/重连重新观测，明确不是完整飞行耗时。 |
| 窄屏 | 真实长错误码和请求 ID 可换行；继续检查七页、三种视口共21种布局。 |

## 后端信息缺口：完整任务执行耗时

当前 A 任务公开字段只有 `created_at_unix_ms`，未定义完整的执行开始、结束时间或执行耗时。创建时间不能当作起飞时间，前端首次看见终态的时间也不能冒充后端结束时间。因此本轮不宣称完成“完整任务执行耗时”验收。

建议 A 在后续契约明确开始/结束事件语义，提供相应时间戳或权威 duration；C 再接入。当前仅展示有来源的创建时间和明确标记的页面观测耗时，不修改后端补造字段。后端记录的失败、清理未确认及安全限制均保留。

## 自动化验证

前端纯契约/回归：

```powershell
node tests/frontend_formation_contract.cjs
node tests/frontend_connection_lifecycle.cjs
node tests/frontend_spawn_contract.cjs
node tests/frontend_spawn_editor_contract.cjs
node tests/frontend_mission_poll_race.cjs
node tests/frontend_camera_rate.cjs
node --test tests/map3d_protocol.test.mjs tests/map3d_detection.test.mjs
```

结果：6个 CJS 脚本通过，点云协议/检测8项通过。

隔离无界面浏览器（使用本机 Playwright 和 Edge，可通过 `PLAYWRIGHT_MODULE`、`BROWSER_EXE` 指定）：

```powershell
node tests/frontend_console_browser.cjs
```

测试服务器仅在随机本地端口提供测试夹具，没有连接真实 A、B 或 AirSim。覆盖：运行中编辑与终点锁定、重复提交阻止、422 invalid_formation、PENDING → DEFERRED → APPLIED、采用后仍未收敛、A 确认收敛、B 离线/过期/恢复、REJECTED 与过期原因、日志保留、应用/复核/验证及失败、21种布局、断线与重连和原相机负载约束。

最终结果：浏览器集成 PASS；JS 语法检查和 `git diff --check` 通过。测试服务器与无界面浏览器均已退出。

开发期间一次浏览器回归发现390像素编队页面被长错误码撑宽至406像素；已修复换行。失败不作为通过记录。测试截图位于忽略目录 `tmp/console-integration/`，没有写入产品或上传飞行视频。

补充 FAILED 场景时，测试曾在出生点状态等待处超时：夹具错误地同时保持失败状态和 pending 标记。已按后端语义修正夹具为真实的应用中→失败（清除 pending、无 active），最终回归通过；没有修改产品安全规则来适配夹具。
