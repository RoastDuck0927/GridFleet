# 领域模型与不变量

坐标约定 row/col 从0起；世界平面 x=(col+0.5)*cellSize、z=(row+0.5)*cellSize（坐标变换由渲染层完成）；逻辑时间秒，能量 Wh，距离 m，速度 m/s。所有 ID 稳定唯一，状态变更伴事件。

| 对象 | 主要字段/语义 |
|---|---|
| Map/Cell | id, rows, cols, cellSize, type, facilityId；STORAGE/AISLE/INBOUND/OUTBOUND/CHARGING/OBSTACLE |
| Port | id, cell, type, externalQueue, capacity, processingTime, activeCargo |
| ChargingStation | id, cell, power, occupant, reservation |
| Cargo | id, arrivalTime, inboundPort, releaseTime, outboundPort, state, storageCell, carrierId |
| InboundOrder/OutboundOrder | id, cargoId, facility, release/arrival time, status, terminalReason |
| Inventory | cell→cargoId，实际静止库存 |
| StorageReservation | cell, cargoId, taskId, version, expectedDropTime；不是实际库存 |
| RobotSpec | 同构尺寸、速度、加减速、功率、容量、阈值 |
| Robot | id, position, velocity, energyWh, carrierCargoId, taskId, motionState, trajectoryVersion |
| Task | id, type, cargoId?, source, target, releaseTime, state, assignedRobot, priority, revision |
| CargoDependency | 当前阻挡/验证出库序列；不是永久固定唯一依赖图 |
| Path | 有序格子坐标，空间路线 |
| MotionSegment | 起止位置/时间、分段速度函数、加减速/匀速时间 |
| Trajectory | 连续运动、作业、等待动作序列，version |
| Reservation | resourceType/resourceId, robotId, taskId, trajectoryVersion, start/end time |
| Conflict | resource, time interval, participants, reason |
| Scenario | map, inputs, initial config, seed, algorithm/physical parameters |
| SimulationRun | immutable scenario snapshot, runId, status, logicalTime, sequence |
| SimulationEvent | time, sequence, type, entity IDs, payload, revision |
| Snapshot/RunReport | world projection, trajectory metadata, metrics, terminal reasons |

货物状态建议：EXTERNAL_QUEUE、AT_INBOUND、RESERVED（可作为属性）、CARRIED_INBOUND、STORED、CARRIED_OUTBOUND/CROSS_DOCK、AT_OUTBOUND、DEPARTED、REJECTED。一个货物只能位于一个合法位置或一辆车上；在途不能同时作为静止库存。顶升完成移除源位置、建立 carrier 关联；卸载完成清除 carrier、占用目标；两侧原子更新。出库口处理结束后 DEPARTED。初始库存从 STORED 开始。预留取消、拒绝、越库转换时清理旧预留，确保货物身份不丢失。

Task 状态 CREATED/READY/ASSIGNED/RUNNING/PAUSED/COMPLETED/REJECTED/FAILED/CANCELLED；取消空载分配返回 READY（不是业务取消），载货暂停保持原车。车辆运动状态与业务状态分离：IDLE、EMPTY_MOVE、LIFT、LOADED_MOVE、DROP、WAIT、REPOSITION、TO_CHARGE、CHARGING。顶升与卸载期间禁止中断原子动作。轨迹版本用于忽略已撤销事件；已执行及制动所需预约不可撤销。停住的车辆持续占用位置直至合法离开。车辆初始位置不能冲突或占用非法设施；静止库存与空载车可共享坐标。

Run 状态 CREATED/RUNNING/PAUSED/COMPLETED/STALLED/STOPPED/FAILED；COMPLETED表示计划均终态，不等于100%成功。安全失败与策略停滞区分。所有终态保留原因、时间和剩余货物/任务。

不变量：一格最多一件库存/预留（源/目标事务例外需精确定义）、一车一托盘、禁止移库、合法释放时间、无车体冲突、能量有界、合法端口资源占用、状态与预约一致、时钟单调、已提交事件幂等。检查失败不可继续假装正常。
