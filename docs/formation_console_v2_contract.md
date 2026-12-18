# 编队控制台 V2：A/B/C 统一契约与验收口径

状态：生效（2026-12-18）。本文件统一队形开放范围、预检阶段反馈、任务进度展示口径和
运行时编队状态语义。与旧文档不一致时，以本文件和对应代码测试为准；修改契约必须同时
修改代码、测试和本文件。

## 1. 共同基线

- B、C 的任务从组长在发任务时给出的**同一个提交**拉分支，不接受只写分支名。
- 该基线必须同时包含 A 侧队形契约修改、已审核的 C 分支后端改动；基线未通过相关
  回归或存在未分类失败时，不发跨角色联调任务。
- 所有角色使用同一套 settings、swarm、formation、map manifest 和地图关卡。A 拥有
  这些共享配置；B、C 不得为了通过测试修改本机 settings、YAML、安全间距或门控参数。
- B、C 不直接调用 AirSim 飞控接口；C 只调用 A 的操作 API 和只读遥测/图像服务，
  B 只通过约定命令通道和 A 的内部配置通道工作。

## 2. 队形标识与开放规则

内部算法集合由 `formation/controller.py::FORMATION_SHAPES` 定义（五种）。对外公布
集合由 `common/constants.py::OPERATOR_FORMATION_SHAPES` 定义，**唯一来源**，当前为
`line / column / vee`。

| 队形标识 | 中文 | 算法槽位 | 对外状态 |
| --- | --- | --- | --- |
| `line` | 横队 | 已实现 | 已公布、可提交 |
| `column` | 纵队 | 已实现 | 已公布、可提交 |
| `vee` | V 字队 | 已实现 | 已公布、可提交 |
| `diamond` | 菱形 | 已实现、内部过渡测试覆盖 | 未公布、未实飞验收，API 拒绝 |
| `ring` | 环形 | 已实现、内部过渡测试覆盖 | 未公布、未实飞验收，API 拒绝 |

`single` 只属于城市单机 profile，不属于多机编队集合。不接受 `circle` 等别名。

统一规则：

1. `GET /capabilities.shapes` 返回 `OPERATOR_FORMATION_SHAPES`；
2. 任务预检、创建和飞行中修改队形时，形状必须属于同一集合，否则返回
   `invalid_formation`（HTTP 422），不生成任务、不更新配置、不派发命令；
3. B 的运行时配置通道只接受同一集合中的形状；`diamond / ring` 仍保留在 B 算法内
   用于后续验收，但不能通过 operator 通道提交；
4. C 不硬编码“哪些形状可用”，只读取 `capabilities.shapes`。下拉可以展示五种并
   禁用未公布的两种，但不得绕过能力列表提交；
5. 只有 A 修改 `OPERATOR_FORMATION_SHAPES` 后，新形状才对操作台和任务通道开放。

### 菱形、环形开放闸门

按顺序满足后才改 `OPERATOR_FORMATION_SHAPES` 并合并到主线：

1. B 提供 2～5 机槽位几何、最小间距、换形过渡、通行状态机、窄通道/绕柱/领队等待
   的单元或回放测试结果；
2. 在集成分支中临时打开五种，A 回归通过，B、C 用真实后端和浏览器验证能力驱动；
3. 真实 AirSim 五机验收：稳定飞行、换形收敛、障碍绕行、最近机距、无碰撞、
   完整清理；记录原始证据；
4. 组长确认后，A 修改常量并合并；失败则恢复三种并保留记录。

## 3. 预检与阶段反馈

**本轮（V2 首轮）不新增内部子阶段接口。** 对外只承诺以下真实可见状态：

- 静态出生点校验：同步请求，成功/失败与错误码；不修改仿真。
- 出生点应用/复核：异步状态 `APPLYING / VERIFYING / VERIFIED / FAILED / INTERRUPTED /
  AWAITING_RESTART / NEEDS_RECHECK` 及 `pending_spawn_configuration_id`，前端轮询
  `GET /spawn-configurations/{id}` 和操作结果。
- 任务预检 `POST /missions/validate`：同步请求，只返回最终结果或错误；不提供七阶段
  内部进度。
- C 可以展示实际发出的接口步骤、用 `performance.now()` 得到的真实等待时间、成功或
  失败原因；不能用定时器推测“当前在哪一步”，也不能把内部阶段自行标为完成。

如果后续确认要做七细分阶段，另立契约版本并先约定：阶段标识枚举（必须对应真实后端
检查）、状态、时间戳、失败码/原因、返回接口与保留时间；A 先实现并测试，C 再接入。
不在没有后端契约时先做界面假进度。

## 4. 任务进度展示口径

- 不做统一完成百分比。任务按 A 的状态机展示：`READY / STARTING / TAKING_OFF /
  RUNNING / STOPPING / LANDING / COMPLETED / STOPPED / FAILED / INTERRUPTED`。
- 同时展示真实耗时、原因、各机落地/解除武装/API 释放结果；`accepted=true` 不代表
  起飞、完成、落地或释放控制权。
- `formation_convergence.physical_settled` 只表示实际队形收敛证据，不是任务进度。
- 若后续确实需要百分比，由 A 定义字段和计算依据，C 只渲染；前端不得自行估算。

## 5. B→A→C 运行时队形状态语义

- B 心跳：`POST /internal/missions/{mid}/formation/heartbeat`，建议 0.5 秒一次；
  A 超过 2 秒未收到视为 B 配置通道失联。
- B 请求：`GET .../formation/request`，建议 5 Hz；A 的待处理请求带 30 秒有效期。
- B 结果：`POST .../formation/result`，唯一合法状态为 `APPLIED / DEFERRED / REJECTED`；
  `request_id / revision / formation` 必须与 A 请求一致。`APPLIED` 仅代表 B 规划器
  采用了配置，不代表飞机实际组成队形。
- B 状态：`POST .../formation/status`，建议 2 Hz，只使用已实际采用的 revision，字段
  为 `revision / nominal_shape / effective_mode / slot_targets_ned_m /
  tracking_error_m / sim_timestamp_ns / reason`。`effective_mode` 为
  `nominal / trail / recovering / holding`。
- A 对 C 暴露 `requested_formation`、`applied_formation`、`applied_revision`、
  `formation_runtime`、`formation_runtime_stale` 和 `formation_convergence`。
  C 只能展示 A 的这些结果，不直接消费 B，也不自行推断收敛。
- 物理收敛只在任务 `RUNNING`、权威状态完整且新鲜、B 状态新鲜且 revision 对齐、
  `effective_mode=nominal`、全部跟随机误差和相对速度满足门限并持续稳定后成立
  （当前判定实现见 `coordination/formation_convergence.py`）。
- 缺心跳、过期、旧 revision、重复时间戳、B 返回 `DEFERRED/REJECTED` 时必须显示真实
  原因并保留失败记录；不得显示成已切换或已收敛。

## 6. 本轮 B/C 任务边界与验收

### B（编队）

1. 菱形/环形开放回归：2～5 机槽位、过渡、通行、避障、窄通道/绕柱/领队等待、恢复；
   输出单元/回放结果和未通过项。
2. 运行时队形切换联调：心跳、拉取、结果、状态字段、断连/过期/重复请求、避障中
   `DEFERRED` 后恢复 `APPLIED`；确认真实配置被采用且不直接调用 AirSim。
3. 五机实飞验收配合：记录队形误差、收敛耗时、最小机距、碰撞和清理结果。

### C（前端）

1. 保持能力驱动：五种名称展示，按 `capabilities.shapes` 禁用未公布项；A 扩大集合后
   验证自动启用，展示 `invalid_formation` 等错误。
2. 预检展示：本轮只显示真实请求步骤、耗时、粗状态与错误；不做内部七阶段假进度。
3. 任务进度：按状态阶段、实际耗时和逐机清理结果展示，不做虚假百分比。
4. 变队界面：同时显示 requested / applied / effective / physical_settled，处理
   `PENDING / APPLIED / DEFERRED / REJECTED`、B 离线、过期和重连。
5. 分支整合：把后端文件改动单独交 A 审核合并；合并后重跑浏览器与契约测试，更新
   过期文档。

### 验收证据

- 代码测试：A 操作 API、B 队形/运行时通道、C 前端契约和浏览器夹具分别通过，并记录
  命令与结果；
- 真实服务联调：真实 A API + B + C，不是只有夹具；
- 真实飞行：五机场景的任务完成、最小机距、收敛证据、碰撞和逐机清理；
- 夹具、浏览器测试和离线回放不能替代真实飞行验收。
