# API 与输入输出契约

所有接口本地使用，无账户/鉴权系统；建议默认绑定127.0.0.1。JSON字段命名与版本统一，错误返回 code/message/details/requestId，前端显示实际诊断。API路径和字段可在实现中细化并更新本文。

## 已实现的历史运行只读接口

运行 `uv run --locked gridfleet serve --archive runs-data --port 8766`，服务只绑定 `127.0.0.1`。`GET /api/runs` 列出档案，`GET /api/runs/{id}` 与 `/report` 分别返回配置摘要及真实报告；`GET /api/runs/{id}/events?after=-1&limit=100` 按事件索引分页；`GET /api/runs/{id}/replay?time=秒` 重建指定时刻的记录状态。响应为实际归档数据，读取前校验报告、事件轨迹文件和场景哈希。

`/ws/runs/{id}` 连接后发送时间 0 的 `SNAPSHOT`，客户端发送 `{"type":"SEEK","time":秒}` 后返回指定时刻的一致 `SNAPSHOT`；`seq` 为该时刻最后处理的事件索引（无事件时为 -1）。断线后重新连接和 SEEK 可恢复状态。该接口仅回放已归档运行，不提供实时运行、控制、状态增量或命令确认；日志也尚不包含所有内部事件载荷。以下其他接口仍为待实现契约。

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

## 持久化/回放/导出
Run保存 map/config/input hash/seed/algorithm version/initial layout/robot positions/events/trajectories/snapshots/report。回放按逻辑时间和seq恢复，不重新随机计算。Excel与CSV报告含订单级、车级、事件级及汇总，JSON含schemaVersion，图表PNG来自真实指标。统计分母、单位和终止状态随导出。没有样本则null/NA而不是伪造0。
