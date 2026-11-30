# 实际运行证据

本目录保存云端真实运行产生的原始 JSON，包含输入、结果及各产物自身记录的源码版本；并非一般规模验收或 M4–M7 完成证明。具体场景、局限和历史验收见 `docs/STATE.md`。

`verified/` 中为记录了干净源码快照且通过独立核验的产物。`development/` 保存源码工作树有未提交改动时生成的原始开发记录，保留供追溯，不能作为干净快照验收证据。

在仓库根目录执行：

```bash
uv run --locked python scripts/verify_initial_artifact.py evidence/verified/initial-538.json
uv run --locked python scripts/verify_serial_mixed_smoke.py evidence/verified/serial-mixed-smoke.json
uv run --locked python scripts/verify_fleet_initial_smoke.py evidence/verified/fleet-concurrent-smoke.json
uv run --locked python scripts/verify_fleet_initial_smoke.py evidence/verified/fleet-recovery-four.json
uv run --locked python scripts/verify_fleet_initial_smoke.py evidence/verified/fleet-repeated-charging.json
uv run --locked python scripts/verify_fleet_charging_smoke.py evidence/verified/fleet-repeated-charging.json
```

核验仅覆盖各文件记录的有限场景和脚本列出的不变量，不证明整个系统、任意场景或压力指标均通过。
