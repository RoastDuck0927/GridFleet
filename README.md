# GridFleet · 栅格车队

智能多机器人仓储调度与三维仿真平台（Intelligent Multi-Robot Warehouse Simulation）。

**状态：V1.0 需求基线已冻结；M0–M3 已验收，M4 进行中。现有真实小场景二维与三维回放预览；完整三维工作台及默认规模仿真尚未验收。**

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

核心引擎已支持受限真实多车混合仿真；高密度交通恢复、完整工作台和规模验收仍在开发。

## 开发环境（M0）

需要 Python 3.12 和 [uv](https://docs.astral.sh/uv/)。在仓库根目录执行：

```bash
uv sync --locked --python 3.12
uv run --locked gridfleet --help
uv run --locked python -m unittest discover -s tests -v
```

CLI 支持真实混合仿真、归档和回放；默认规模性能与完整应用仍待验收。各阶段进度、实际测试结果和限制见 [开发状态](docs/STATE.md)。


```bash
uv run --locked gridfleet map-default map.json
uv run --locked gridfleet map-validate map.json
uv run --locked gridfleet workload-template template.xlsx
uv run --locked gridfleet workload-generate map.json workload.xlsx --seed 42 --initial-count 2 --inbound-count 3
uv run --locked gridfleet workload-validate map.json workload.xlsx
uv run --locked gridfleet initialize map.json workload.xlsx initial.json --seed 42 --robots 2 --progress
uv run --locked gridfleet simulate map.json workload.xlsx result.json --seed 42 --robots 2 --assignment hungarian
```

`initialize` 只计算并验证初始状态，不执行仿真；结果包含实际优化评分、货物位置、虚拟出库证据和车辆位置。`simulate` 运行真实混合车队并输出场景哈希、配置、优化布局、货物终态、未完成原因、实际能源和车辆指标；安全停滞会写入报告并以退出码 2 返回。当前调度仍可能保守停滞，默认规模尚未完成验收；完整进度与限制见 STATE。 受限备用避让搜索可通过 `simulate --recovery-fallback-attempts N` 配置，设为 0 关闭；它只在原有恢复耗尽后尝试，仍可能安全停滞。

可选地保存事件边界日志并查看指定逻辑时刻：

```bash
uv run --locked gridfleet simulate map.json workload.xlsx result.json --seed 42 --robots 2 --journal run.journal.json
uv run --locked gridfleet replay run.journal.json --time 120
```

日志包含已处理事件的时间和标识、可用的实际业务载荷、货物及端口状态变化、真实车辆轨迹和能源状态；读取时校验完整性和运动学。回放通过记录的运动曲线和实际功率计算车辆位置与电量。当前回放覆盖这些已记录字段，尚不包含全部内部状态；实时 WebSocket 和工作台已有增量实现，尚不代表 M5、M6 验收。

可将实际运行报告及包含完整冻结场景的事件轨迹存入本地 SQLite 索引和校验文件，并在新进程中查询：

```bash
uv run --locked gridfleet simulate map.json workload.xlsx result.json --seed 42 --robots 2 --archive runs-data
uv run --locked gridfleet archive-list runs-data
uv run --locked gridfleet archive-report runs-data RUN_ID
uv run --locked gridfleet archive-replay runs-data RUN_ID --time 120
```

安全停滞的运行同样存档并保留退出码 2；报告及单独日志路径须位于档案目录之外。读取时校验报告、日志和完整冻结场景的哈希。档案仍不包含全部内部事件载荷，不能替代完整实时服务或 M5 验收。

可导出真实归档的报告和事件（CSV 为包含多张表的 ZIP）：

```bash
uv run --locked gridfleet archive-export runs-data RUN_ID report.xlsx --format xlsx
uv run --locked gridfleet archive-export runs-data RUN_ID report.zip --format csv
uv run --locked gridfleet archive-export runs-data RUN_ID report.json --format json
uv run --locked gridfleet archive-export runs-data RUN_ID report.png --format png --language zh
```

PNG 图表默认中文，可用 `--language en` 切换英文；中文渲染需系统安装中文字体。

启动运行与档案 API（默认只监听服务器回环地址）：

```bash
uv run --locked gridfleet serve --archive runs-data --port 8766
```

接口包括地图校验、Excel 模板/导入、可复现工作计划生成、真实运行创建、事件边界控制、实时快照、历史记录和回放；详见 [API 文档](docs/API.md)。工作台已支持真实运行的基本控制、二维/三维展示和历史回放；地图编辑已支持新建、尺寸调整、设施命名、批量涂格、校验和 JSON 导出；完整图层和所有内部事件载荷尚未实现。

## 云端开发预览

开发预览回放真实完成的 8×12 混合任务，也可在页面选择 4、6、8、10、12 或 16 辆车和随机种子重新计算；展示实际车辆位置和库存时间线。界面是二维及 Three.js 三维采样回放，不代表完整三维工作台或默认规模验收。

```bash
OPENBLAS_NUM_THREADS=1 uv run --locked --offline python scripts/build_preview.py
OPENBLAS_NUM_THREADS=1 uv run --locked --offline python scripts/preview_server.py
```

在本地建立 `ssh -L 8765:127.0.0.1:8765 root@39.97.225.16`，然后访问 `http://127.0.0.1:8765/`。进度与限制见 [开发状态](docs/STATE.md)。

## 云端工作台

构建工作台后，由同一服务提供页面和 API：

```bash
cd frontend
npm ci
npm run build
cd ..
OPENBLAS_NUM_THREADS=1 uv run --locked gridfleet serve --archive runs-data --port 8791
```

当前云端工作目录为 `/root/GridFleet`；Node 18 的 npm CLI 位于 `/root/.local/lib/gridfleet-node/package/bin/npm-cli.js`，例如 `node /root/.local/lib/gridfleet-node/package/bin/npm-cli.js --prefix frontend run build`。现有工作台服务仅监听云端回环地址；本机建立 `ssh -L 8791:127.0.0.1:8791 root@39.97.225.16` 后访问 `http://127.0.0.1:8791/`。工作台显示真实运行和归档，可保存和加载经过验证的命名场景，选择 Hungarian 或最近空闲车；高级 JSON 使用 `backend/gridfleet/config.py` 中的 ScenarioConfig 字段，后端验证参数，界面的车辆数量、seed 和策略优先。二维和三维车辆、托盘轮廓采用实际冻结的物理尺寸，视图可分别显示真实货位预留、车辆已提交轨迹、指定时刻的实际时空预约及真实运行中心停留热力，三维视图可跟踪选中的车辆；高级算法 JSON 可配置货位权重、优先级权重和搜索限制；历史运行恢复其实际配置；工作台可查看真实完成率、响应时间、吞吐、库存和车辆资源明细；运行事件支持服务端全量搜索、分页并按事件时间跳转回放。日志中的内部事件明细仍不完整。生成工作计划支持按数量或库存率选择初始货物，默认目标为 60% 库存率、1000 件新增货物、30 辆车；高级生成参数支持 `interval_seconds`、`storage_seconds`、`storage_seconds_range`、`inbound_port_weights` 和 `outbound_port_weights`。模板和实际生成的 XLSX 可下载。默认规模仍未验收。地图编辑器的变更在通过服务端校验后应用，应用新地图会清除当前工作计划；界面能力与规模验收的限制见 STATE。

浏览器回归会创建并停止真实运行，必须使用隔离的测试服务与档案：

```bash
# 云端另起隔离服务
OPENBLAS_NUM_THREADS=1 uv run --locked gridfleet serve --archive /tmp/gridfleet-ui-test --port 8792
# 本机转发 8792，并在已安装 Python Playwright 和 Chromium 的环境执行
ssh root@39.97.225.16 cat /root/GridFleet/frontend/tests/browser_workbench.py | GRIDFLEET_BASE_URL=http://127.0.0.1:8792 GRIDFLEET_ALLOW_TEST_RUNS=1 python3 -
```

100×100 低负载真实仿真与独立安全检查可在云端执行 `OPENBLAS_NUM_THREADS=1 uv run --locked --offline python scripts/verify_100x100_smoke.py`；它支持 `--robots`、`--initial`、`--inbound` 和 `--seed`；当前是低密度样本，不代表压力性能验收。
