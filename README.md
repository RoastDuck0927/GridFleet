# GridFleet · 栅格车队

智能多机器人仓储调度与三维仿真平台（Intelligent Multi-Robot Warehouse Simulation）。

**状态：V1.0 需求基线已冻结；本仓库当前仅包含设计及开发交接材料，尚无可运行实现。**

GridFleet 面向算法研究，模拟带专用通道的托盘密集存储仓库。在完整 Excel 出入库计划、禁止移库、四向小车运动学及能源约束下，联合规划初始货位、动态入库货位、任务分配和无冲突交通，优先提高订单完成率、降低拒绝率，再优化出库效率、吞吐量和资源成本。

## 规格入口

- [AGENTS.md](AGENTS.md)：Coding Agent 工作契约。
- [PRD](docs/PRD.md)：冻结的产品与业务需求。
- [决策记录](docs/DECISIONS.md)：Q1–Q57 及后续修正。
- [系统架构](docs/ARCHITECTURE.md)、[领域模型](docs/DOMAIN_MODEL.md)、[算法](docs/ALGORITHMS.md)、[仿真](docs/SIMULATION.md)。
- [可视化](docs/VISUALIZATION.md)、[接口](docs/API.md)、[测试验收](docs/TESTING.md)。
- [实施路线](docs/ROADMAP.md)、[Agent 启动与交接](docs/HANDOFF.md)。

## 目标技术栈

Python 独立仿真核心 + FastAPI / WebSocket + SQLite / 本地文件；React / TypeScript / Three.js / React Three Fiber；默认中文的深色工业仿真工作台。单机运行，不需要登录，不使用微服务。

## 范围

单次完整仿真（可选择 Hungarian 或最近空闲车策略）、2D 地图编辑与 3D 实体仿真、Excel 导入及 Mock 生成、运行控制、历史回放与结果导出。无批量对照实验、消融实验、真实设备控制、货物移库。

当前阶段没有实现代码、安装命令或测试结果；性能与算法效果须在后续实现阶段验证。
