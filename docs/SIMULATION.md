# 仿真、运动学与参数

## 1. 混合仿真
独立离散事件队列（time, eventPriority, sequence），事件时钟单调、同时间确定性顺序。推荐优先完成已有运动/作业、释放资源及更新能源，再处理到达/释放/安全检查，最后统一调度；同时间新事件需处理至稳定，防零时间无限循环。逻辑时间从0开始，真实计算耗时单独统计。每次 advance 依据连续轨迹积分距离/能源与时间加权指标；无事件时检查终态、未来计划或停滞，不忙等。暂停冻结逻辑时钟；单步处理下一个时间点及其同时间事件；倍速只影响展示/节奏，Headless 不影响结果。取消轨迹时使用 version 忽略过期事件。前端渲染与实际逻辑时间解耦。

事件示例 INIT、CARGO_ARRIVED、PORT_READY、STORAGE_ASSIGNED/RELEASED、TASK_ASSIGNED/PAUSED/COMPLETED/REJECTED、LIFT_STARTED/COMPLETED、MOTION_STARTED/COMPLETED、DROP_STARTED/COMPLETED、OUTBOUND_RELEASED、CARGO_DEPARTED、BATTERY_LOW、CHARGE_STARTED/COMPLETED、PATH_CONFLICT/REPLANNED、DEADLOCK_DETECTED/RECOVERED、RUN_TERMINATED。每事件记录 time, seq, IDs, revision, payload；状态转换原子。事件日志与快照/轨迹支持精确回放，不能仅存动画采样。

## 2. 默认可配 Mock 参数
| 参数 | 默认值 |
|---|---:|
| cellSize | 1m |
| maxSpeed | 2m/s |
| acceleration/deceleration | 0.5/0.5m/s² |
| directionChangeTime | 1s |
| lift/dropTime | 2/2s |
| robotLength/Width/Height | 0.70/0.70/0.18m |
| palletLength/Width | 0.85/0.85m |
| palletClearance | 0.25m |
| cargoTotalHeight | 1.2m |
| liftHeight | 0.08m |
| safetyMargin (单侧) | 0.05m |
| batteryCapacity | 500Wh |
| initialSOC | 100% |
| empty/loadedPower | 100/150W |
| idlePower | 10W |
| lift/dropPower | 200W |
| chargingPower (有效) | 500W |
| chargeLow/Target | 20%/90% |
| energyReserve | 5% |
| storageCandidateBatch | 20 |
| deadlockWait | 10s |
| maxLocalRecoveryAttempts | 5 |
| initialAvoidRadius | 5 cells |

其他工程默认（非用户指定，须可配）：出库处理2s；入库外部队列默认不限制（可设容量）；正时间安全缓冲建议0.01s，浮点误差容差需单测；同一时间事件排序采用稳定ID/seq；加减速不等时使用一般公式。充电功率为净输入，待机/换向按待机模型；全部参数为实验假设，不对应真实设备。

## 3. 直线运动
四向不旋转。最大连续同向栅格段合并，换向、顶升、卸载、等待前停到零。对称加减速 a、最大速度 vmax、距离 d：临界距离 dc=vmax²/a；d≤dc 时 vpeak=√(da)，ta=td=vpeak/a，tc=0，T=2√(d/a)；否则 vpeak=vmax，ta=td=vmax/a，tc=(d−dc)/vmax，T=d/vmax+vmax/a。加速位移0.5at²，匀速 vpeak·t，减速 vpeak·t−0.5at²。对 a≠b 时 dc=vmax²/(2a)+vmax²/(2b)，vpeak=min(vmax,√(2d/(1/a+1/b)))，分别计算 ta=vpeak/a, td=vpeak/b, tc=max(0,(d−vpeak²/(2a)−vpeak²/(2b))/vpeak)。零距离特判，无除零。逆解位置到时间用于预约；严格单调段上求进入/离开阈值时刻。连续速度/位置在段边界一致。非零速度抢占用 v²/(2b) 制动距离，制动时间 v/b，必须保留可达安全停车空间。第一版可以提前承诺到下一安全停车点，不要求任意位置即时重规划。

MotionSegment记录起终点、起终时、a/b、peak、加/匀/减时长、起始速度、方向；position_at、velocity_at、occupancy_intervals。作业/等待也有明确时间与占用。前端使用同参数插值，不能用固定速度代替真实轨迹。

## 4. 能量与充电
E=功率W×时长s/3600；SOC=E_remaining/capacity，充电时间=所需Wh/有效功率×3600 秒。20%到90%按默认500Wh、500W需2520s。接单前安全预算，过程中持续监测；等待耗能必须计入。充电动作与仓预约一致；目标阈值达到可释放，提前结束须满足安全条件；空载出仓才释放占用。不可安全抵达充电仓时禁止继续消耗到负值并报告能源故障。

## 5. 结束与统计
计划全终态→COMPLETED（允许失败订单），无未来可推进事件且当前恢复策略失败→STALLED，用户停止→STOPPED，违反硬约束/异常→FAILED。若未来事件可解除等待不得早停；不要用固定时长代替结束。保留未完成任务、阻塞图、预约及能源诊断。指标按 PRD 定义，时均库存/利用率用时间积分，P95 报样本数；计算耗时为真实时钟指标不影响逻辑时间。全量任务分母与拒绝原因保留。
