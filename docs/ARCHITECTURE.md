# 系统架构

## 1. 分层
React/TypeScript/Vite + R3F/Three.js + Zustand + ECharts + Tailwind/shadcn（建议）通过 REST 和 WebSocket 接 FastAPI 应用服务。应用服务管理地图、场景、运行生命周期、回放与导出。独立 Python 仿真核心单写入者维护世界状态，中央调度器调用 StoragePlanner、TaskScheduler、DStarLitePlanner、TrafficManager、DeadlockManager、MotionEngine、EnergyManager、MetricsCollector。SQLite 保存元数据/结果，文件存储 Excel、地图 JSON、事件/轨迹/快照、导出物。仿真不依赖 FastAPI 或 Web 浏览器，CLI 可 Headless。

## 2. 进程和同步
单机模块化单体；仿真运行与 HTTP/WS I/O 分离，推荐单独线程或进程执行核心、消息队列传输命令和不可变快照；CPU 性能及 GIL 影响须测试，不共享可变世界对象。只有仿真引擎修改世界；调度、预约与业务状态提交原子化。UI 不做算法或自行决定完成/能耗。暂停、单步、停止通过命令在确定性边界确认。后端使用逻辑时间，前端插值只为显示。默认实时推送10–20Hz、渲染目标60FPS（不作未测性能承诺）；Headless 不渲染，计算按能力推进。WS 断线后重新取快照及事件序号，不改变仿真运行。

## 3. 工程建议
Python 3.12、uv、NumPy、SciPy linear_sum_assignment、OpenPyXL/Pandas、pytest；前端 pnpm、Vitest、Playwright、React Three Fiber/Drei；SQLite + 文件，无 Kafka/Redis/K8s。版本在实现时锁定并验证兼容。先纯 Python 正确性，剖析热点后再考虑 NumPy/Numba/native 扩展。

建议目录（后续 Agent 创建，不是现有代码）：
- backend/：domain, simulation, algorithms/{storage,assignment,dstar,traffic,deadlock}, motion, energy, persistence, api, cli。
- frontend/：map-editor, scene-config, simulation, replay, report, shared, i18n, assets。
- scenarios/：地图、输入模板及默认配置；tests/：unit/integration/e2e/fixtures；scripts/：本地启动、检查、导出。
- docs/：设计、决策、进度与实际验收证据。

## 4. 模块契约
StoragePlanner.allocate_initial / allocate_storage；StorageValidator.validate_temporal_reachability；TaskScheduler.dispatch；TaskPriorityPolicy.calculate_priority；TaskAssignmentPolicy.assign_tasks；DStarLitePlanner.plan/update_edges；TrafficManager.reserve/release/replan；DeadlockManager.detect/recover；MotionEngine.build_trajectory/position_at；EnergyManager.estimate_energy/schedule_charge；SimulationEngine.start/step/pause/reset；MetricsCollector.record/generate_report；ReplayEngine.seek/load_snapshot。名称为建议，语义与依赖边界不可丢失。

## 5. 持久化
SQLite 逻辑实体 map、scenario、run、run_metrics、artifact；记录 schemaVersion、runId、完整配置、输入哈希、随机种子、引擎/算法版本、起止逻辑时间、运行终态与原因。事件及轨迹文件按 runId 保存，可索引快照位置与事件序号；写临时文件后原子重命名，失败可诊断。运行配置在启动时冻结；编辑地图/参数不改变已开始运行。历史回放只读，重放事件和轨迹而非重新调度；不可复现/缺失记录需显式报错。避免将巨量帧快照全写 SQLite。默认不含数据库服务器。
