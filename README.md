# GridFleet · 栅格车队

智能多机器人仓储调度与三维仿真平台（Intelligent Multi-Robot Warehouse Simulation）。

**状态：V1.0 需求基线已冻结；M0/M1 已验收，核心算法和仿真集成进行中，完整仿真及 Web 尚不可运行。**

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

当前仅有 M0 工程基础；仿真及业务功能尚未实现，性能与算法效果须在后续实现阶段验证。

## 开发环境（M0）

需要 Python 3.12 和 [uv](https://docs.astral.sh/uv/)。在仓库根目录执行：

```bash
uv sync --locked --python 3.12
uv run --locked gridfleet --help
uv run --locked python -m unittest discover -s tests -v
```

当前 CLI 提供地图与 Excel 输入、初始库存优化及车辆初始化，尚不能运行仿真。各阶段进度、实际测试结果和限制见 [开发状态](docs/STATE.md)。


```bash
uv run --locked gridfleet map-default map.json
uv run --locked gridfleet map-validate map.json
uv run --locked gridfleet workload-template template.xlsx
uv run --locked gridfleet workload-generate map.json workload.xlsx --seed 42 --initial-count 2 --inbound-count 3
uv run --locked gridfleet workload-validate map.json workload.xlsx
uv run --locked gridfleet initialize map.json workload.xlsx initial.json --seed 42 --robots 2 --progress
```

`initialize` 只计算并验证初始状态，不执行仿真；结果包含实际优化评分、货物位置、虚拟出库证据和车辆位置。完整进度与限制见 STATE。
