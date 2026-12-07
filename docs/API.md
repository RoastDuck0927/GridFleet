# API 与输入输出契约

所有接口本地使用，无账户/鉴权系统；建议默认绑定127.0.0.1。JSON字段命名与版本统一，错误返回 code/message/details/requestId，前端显示实际诊断。API路径和字段可在实现中细化并更新本文。

## 已实现的地图和工作计划输入

`GET /api/maps/default` 返回默认地图 JSON，`POST /api/maps/validate` 接收地图 JSON 并返回尺寸、存储格和设施数量；非法地图给出实际校验错误。`GET /api/workloads/template` 下载真实 XLSX 模板。`POST /api/workloads/import` 使用 multipart 表单字段 `map_json`（地图 JSON 字符串）与 `workbook`（XLSX 文件），返回验证后的计划或带 sheet、行号和原因的错误。上传的 XLSX 限 10 MiB、解压后限 64 MiB、最多 2048 个条目；完整 multipart 流在解析前也受限，不接受加密 XLSX。

`POST /api/workloads/generate` 接收 `{"map":地图JSON,"options":{"seed":42,"initial_count":2,"inbound_count":3}}`，返回真实可复现的计划和 Base64 编码 XLSX。options 可使用生成器的间隔、存储时间范围、库存率和端口权重；初始计划只包含货物 ID，货位仍由运行初始化优化计算。生成器单次初始及入库计数各限 100000；无真实运行时不会生成仿真指标。

## 已实现的场景保存

`GET /api/scenarios` 列出保存的场景；`POST /api/scenarios` 接收 `name` 与 `scenario`（地图、工作计划、config 和可选 algorithms），校验后存入档案目录的 `scenarios.sqlite3`；`GET /api/scenarios/{id}` 校验存储校验和并重新验证冻结场景哈希。保存输入不会随机分配初始货位或提前运行优化。`POST /api/runs` 同样接受 algorithms 中的初始/动态货位权重、优先级权重和搜索上限，由后端原有配置模型验证。

## 已实现的运行与历史接口

运行 `uv run --locked gridfleet serve --archive runs-data --port 8766`，服务只绑定 `127.0.0.1`。`GET /api/runs` 列出档案，`GET /api/runs/{id}` 与 `/report` 分别返回配置摘要及真实报告；`GET /api/runs/{id}/events?after=-1&limit=100` 按事件索引分页，可用 `search` 在实际事件字段和已记录载荷中不区分大小写地搜索，并对匹配项分页；`GET /api/runs/{id}/replay?time=秒` 重建指定时刻的记录状态，返回该快照的 `lastSeq` 和各车辆当时真实记录的已提交轨迹。响应为实际归档数据，读取前校验报告、事件轨迹文件和场景哈希。

`/ws/runs/{id}` 连接后发送时间 0 的 `SNAPSHOT`，客户端发送 `{"type":"SEEK","time":秒}` 后返回指定时刻的一致 `SNAPSHOT`；`seq` 为该时刻最后处理的事件索引（无事件时为 -1）。断线后重新连接和 SEEK 可恢复状态。已归档运行使用该 SEEK 回放协议。日志尚不包含所有内部事件载荷。

`GET /api/runs/{id}/scenario` 返回该运行的实际冻结地图、工作计划和配置，活动运行和已归档运行均可读取。实时快照的 `nextEventTime` 为下一事件的逻辑时间（没有下一事件时为 null）；仅用于限制显示插值的边界。`/ws/runs/{id}?mode=live` 明确订阅实时状态：终态发送最终快照并关闭；重连已完成运行时发送最终快照并关闭。默认已归档连接仍使用 SEEK 回放协议。

实时运行可通过 `POST /api/runs` 提交 JSON：`map` 为地图 JSON、`workload` 含 `inbound`、`outbound`、`initial` 数组（字段名与 Python 数据模型一致）、`config` 为可选配置。服务验证并冻结场景，完成真实优化初始化后返回 runId；`GET /api/live`、`GET /api/runs/{id}` 和 `/snapshot` 返回实时一致快照。每次仅允许一个活动运行。

`POST /api/runs/{id}/commands` 接收 `commandId` 和 `command`，支持 `start`、`pause`、`resume`、`stop`、`reset`、`step`、`headless`、`setSpeed`（后者附 `speed`，范围 0.1–1000）。同一 commandId 与内容幂等；同一 ID 不同内容被拒绝。命令在事件边界处理，长时间计算中先返回 `PENDING`，可用 `GET /api/runs/{id}/commands/{commandId}` 查询确认。倍速控制逻辑时钟推进的节奏；`headless` 不按展示时钟等待，仍按事件边界响应控制命令并定期发布真实快照，`setSpeed` 返回实时模式。两种模式不改变算法结果。终态自动归档。`reset` 在事件边界安全停止并保存旧运行，再使用同一冻结场景重新优化初始化，返回新的 `newRunId`；重复相同命令 ID 返回相同结果，进行中可轮询旧运行的命令状态。当前 Reset 仅适用于本服务进程创建的运行，历史归档可通过导出/重新创建场景使用。实时 `/ws/runs/{id}` 重连发送最新一致快照，包含真实运动轨迹和版本，不发送虚构插值；当前按事件边界发送快照，尚无增量事件流。

实时快照和新归档回放的 `trafficReservations` 是实际已提交预约区间，包含车辆、格子、开始时间和结束时间；`end: null` 表示无限期占用。旧归档未记录该信息时为 `null`，不能推断为无预约。归档按车辆预约版本保存区间，读取时验证范围与时间。

`GET /api/runs/{id}/heatmap` 对已归档运行按真实事件边界与解析运动曲线积分，返回每个栅格内车辆中心的累计停留秒数、总车辆秒数和最大值；静止车辆计入当前格，多个车辆的时间相加。只统计已记录运行，不将预约或预测部分当成已执行轨迹；零时长无样本返回空栅格。

事件分页中的 `detail` 仅在实际处理的事件有可验证的业务明细时出现：货物到达、释放、离场，车辆运动、取放货完成，以及充电完成和充电仓释放。明细包含实际货物、车辆、端口或预约版本；未标注的内部回调仍按原事件类型记录，不从快照推造事件。当前日志尚不包含全部内部事件载荷。

已归档运行可通过 `GET /api/runs/{id}/exports?format=json|csv|xlsx|png` 下载。JSON 包含真实报告和带校验的完整记录；CSV 以 ZIP 提供 metadata、summary、cargo、robots、events 五张表；Excel 提供同名工作表。表格保留 runId 和实际事件索引，文本按电子表格安全方式转义。PNG 图表直接使用真实出库计划、完成、失败和未完成计数；默认中文，可用 `lang=en` 切换英文，中文渲染需要系统中文字体。事件表仅有已记录字段。

## REST
| 方法 | 路径 | 语义 |
|---|---|---|
| GET/POST | /api/maps | 列表/新建 |
| GET/PUT | /api/maps/{id} | 读取/保存地图 |
| POST | /api/maps/validate | 验证地图 |
| GET/POST | /api/scenarios | 列表/保存场景 |
| GET/PUT | /api/scenarios/{id} | 读取/更新配置 |
| GET | /api/workloads/template | 下载Excel模板 |
| POST | /api/workloads/import | multipart Excel校验、归一化、返回错误行 |
| POST | /api/workloads/mock | 生成可复现计划与Excel |
| POST | /api/runs | 校验并创建冻结场景快照 |
| POST | /api/runs/{id}/commands | start/pause/resume/stop/reset/step/setSpeed/headless |
| GET | /api/runs/{id} | 状态及配置 |
| GET | /api/runs/{id}/snapshot | 当前一致快照和lastSeq |
| GET | /api/runs/{id}/events | 按seq/time/ID/type分页 |
| GET | /api/runs/{id}/report | 真实运行报告 |
| GET | /api/runs/{id}/replay | 按逻辑时间取回放快照与后续事件 |
| GET | /api/runs/{id}/exports?format=... | Excel/CSV/JSON/图表图片 |

单次运行产品形态允许历史多条记录，但不自动并行/批量实验。建议同一时间最多一个活跃运行，冲突命令给出明确错误。命令含 commandId，幂等，状态转换确认返回 actualState/seq；非法转换拒绝。Reset可创建新run以保留历史。导出文件名安全生成，限制上传大小与解析资源，防路径穿越/公式注入。

## 地图 JSON 示例
```json
{
  "schemaVersion": 1, "rows": 3, "cols": 5, "cellSizeMeters": 1,
  "grid": ["IAAAO", "ASSSA", "AACAA"],
  "facilities": [
    {"id":"IN-01","row":0,"col":0,"type":"INBOUND"},
    {"id":"OUT-01","row":0,"col":4,"type":"OUTBOUND"},
    {"id":"CH-01","row":2,"col":2,"type":"CHARGING"}
  ]
}
```
图例 S=STORAGE,A=AISLE,I=INBOUND,O=OUTBOUND,C=CHARGING,X=OBSTACLE。示例为小型调试地图，非默认30×50模板。grid 形状、字符和设施须一致，设施ID唯一。

## Excel
Inbound: CargoId, ArrivalTime, InboundPort；Outbound: CargoId, ReleaseTime, OutboundPort；InitialInventory: CargoId。时间秒，可非整数，列名与错误行号明确；ID字符串；初始货位不得由Excel指定，完整初始库存的优化分配结果另存。Mock生成器输入seed、到达量/间隔、端口分布、存储时长、初始库存数量/目标率；生成可关联的出库计划。无真实数据时不声称已导入。校验详见PRD。

## WebSocket
建议 /ws/runs/{id}，消息类型 SNAPSHOT、DELTA、EVENT、METRICS、STATUS、COMMAND_ACK、ERROR；统一 {schemaVersion,runId,seq,simTime,type,payload}。seq单调，初次/重连获取一致快照和基准序号；丢失或乱序后重新同步。Trajectory包含段起终位置/时间、速度函数参数与版本，失效版本不展示。DELTA仅表达真实变化；前端插值只用于画面。事件与高频展示状态分流，慢客户端不得阻塞核心，必要时丢弃显示帧并重同步，不能丢持久化关键事件。Headless无实时渲染帧要求。

当前实时连接还可能收到 `ACTIVITY` 消息：`payload.computing` 为 true 时，`elapsedSeconds` 是当前引擎事件批次已运行的真实墙钟秒数；批次结束或切换后发送 false 和 null。仅耗时至少 1 秒的批次报告，约每秒更新。消息的 `seq` 与 `simTime` 对应最近已发布的一致快照，并非该批次的中间业务状态；它不改变事件序列、不持久化，也不是完成率或性能预测。暂停、停止等命令仍在事件批次边界由单一写入线程处理。

## 持久化/回放/导出
Run保存 map/config/input hash/seed/algorithm version/initial layout/robot positions/events/trajectories/snapshots/report。回放按逻辑时间和seq恢复，不重新随机计算。Excel与CSV报告含订单级、车级、事件级及汇总，JSON含schemaVersion，图表PNG来自真实指标。统计分母、单位和终止状态随导出。没有样本则null/NA而不是伪造0。
