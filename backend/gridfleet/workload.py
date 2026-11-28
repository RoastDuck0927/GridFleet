"""Excel workload import and reproducible input generation."""
from __future__ import annotations
from dataclasses import dataclass
from math import isfinite
from pathlib import Path
import random
from typing import BinaryIO

from openpyxl import Workbook, load_workbook
from gridfleet.map import WarehouseMap

HEADERS = {"Inbound": ("CargoId", "ArrivalTime", "InboundPort"),
           "Outbound": ("CargoId", "ReleaseTime", "OutboundPort"),
           "InitialInventory": ("CargoId",)}

@dataclass(frozen=True)
class Issue:
    sheet: str
    row: int
    message: str

class WorkloadError(ValueError):
    def __init__(self, issues: list[Issue]):
        self.issues = tuple(issues)
        super().__init__("; ".join(f"{i.sheet}:{i.row}: {i.message}" for i in issues))

@dataclass(frozen=True)
class Inbound:
    cargo_id: str
    arrival_time: float
    inbound_port: str

@dataclass(frozen=True)
class Outbound:
    cargo_id: str
    release_time: float
    outbound_port: str

@dataclass(frozen=True)
class Workload:
    inbound: tuple[Inbound, ...]
    outbound: tuple[Outbound, ...]
    initial: tuple[str, ...]


def save_template(path: str | Path | BinaryIO, workload: Workload | None = None) -> None:
    wb = Workbook()
    wb.remove(wb.active)
    for name, headers in HEADERS.items():
        wb.create_sheet(name).append(headers)
    if workload:
        for item in workload.inbound:
            wb['Inbound'].append((item.cargo_id, item.arrival_time, item.inbound_port))
        for item in workload.outbound:
            wb['Outbound'].append((item.cargo_id, item.release_time, item.outbound_port))
        for item in workload.initial:
            wb['InitialInventory'].append((item,))
    wb.save(path)


def load_workload(path: str | Path | BinaryIO, warehouse_map: WarehouseMap) -> Workload:
    warehouse_map.validate()
    issues: list[Issue] = []
    try:
        wb = load_workbook(path, read_only=True, data_only=False)
    except Exception as exc:
        raise WorkloadError([Issue("<workbook>", 0, f"cannot open workbook: {exc}")]) from exc
    try:
        rows = {}
        for name, headers in HEADERS.items():
            if name not in wb.sheetnames:
                issues.append(Issue(name, 1, "missing sheet"))
                continue
            sheet = wb[name]
            it = sheet.iter_rows(values_only=True)
            actual = next(it, ())
            if tuple(actual) != headers:
                issues.append(Issue(name, 1, f"expected columns {headers}"))
                continue
            rows[name] = [(index, tuple(values)) for index, values in enumerate(it, 2)
                          if any(v is not None for v in values)]
        if issues:
            raise WorkloadError(issues)
        ports = {f.id: f.type for f in warehouse_map.facilities}
        seen = {name: set() for name in HEADERS}
        inbound, outbound, initial = [], [], []
        source_rows, outbound_rows = {}, {}
        for name in HEADERS:
            for rownum, values in rows[name]:
                if len(values) != len(HEADERS[name]):
                    issues.append(Issue(name, rownum, "unexpected number of cells"))
                    continue
                cid = values[0]
                if not isinstance(cid, str) or not cid.strip() or cid != cid.strip() or cid.startswith('='):
                    issues.append(Issue(name, rownum, "CargoId must be a nonempty trimmed literal string"))
                    continue
                if cid in seen[name]:
                    issues.append(Issue(name, rownum, f"duplicate CargoId {cid}"))
                    continue
                seen[name].add(cid)
                if name == 'Outbound':
                    outbound_rows[cid] = rownum
                else:
                    source_rows[cid] = (name, rownum)
                if name == 'InitialInventory':
                    initial.append(cid)
                    source_rows[cid] = (name, rownum)
                    continue
                t, port = values[1:]
                valid_time = not isinstance(t, bool) and isinstance(t, (int, float)) and isfinite(t) and t >= 0
                expected = 'INBOUND' if name == 'Inbound' else 'OUTBOUND'
                valid_port = isinstance(port, str) and ports.get(port) == expected
                if not valid_time:
                    issues.append(Issue(name, rownum, "time must be finite and nonnegative"))
                if not valid_port:
                    issues.append(Issue(name, rownum, f"unknown or wrong-type {expected} port: {port}"))
                if valid_time and valid_port:
                    if name == 'Inbound':
                        inbound.append(Inbound(cid, float(t), port))
                        source_rows[cid] = (name, rownum)
                    else:
                        outbound.append(Outbound(cid, float(t), port))
                        outbound_rows[cid] = rownum
        for cid in sorted(seen['Inbound'] & seen['InitialInventory']):
            name, row = source_rows.get(cid, ('InitialInventory', 0))
            issues.append(Issue(name, row, f"CargoId {cid} occurs in initial inventory and inbound"))
        source_ids = seen['Inbound'] | seen['InitialInventory']
        for cid in sorted(seen['Outbound'] - source_ids):
            issues.append(Issue('Outbound', outbound_rows.get(cid, 0), f"unknown CargoId {cid}"))
        for cid in sorted(source_ids - seen['Outbound']):
            name, row = source_rows.get(cid, ('<workbook>', 0))
            issues.append(Issue(name, row, f"CargoId {cid} has no outbound plan"))
        if issues:
            raise WorkloadError(issues)
        return Workload(tuple(inbound), tuple(outbound), tuple(initial))
    finally:
        wb.close()


def generate_workload(warehouse_map: WarehouseMap, *, seed: int, inbound_count: int,
                      initial_count: int | None = None, initial_storage_rate: float | None = None,
                      interval_seconds: float = 30.0, storage_seconds: float = 300.0,
                      storage_seconds_range: tuple[float, float] | None = None,
                      inbound_port_weights: dict[str, float] | None = None,
                      outbound_port_weights: dict[str, float] | None = None) -> Workload:
    warehouse_map.validate()
    if type(seed) is not int or type(inbound_count) is not int or inbound_count < 0:
        raise ValueError("seed must be integer and inbound_count nonnegative integer")
    if (initial_count is None) == (initial_storage_rate is None):
        raise ValueError("specify exactly one of initial_count or initial_storage_rate")
    if initial_storage_rate is not None:
        if isinstance(initial_storage_rate, bool) or not isinstance(initial_storage_rate, (int, float)) or not isfinite(initial_storage_rate) or not 0 <= initial_storage_rate <= 1:
            raise ValueError("initial_storage_rate must be finite and between 0 and 1")
        initial_count = int(sum(row.count('S') for row in warehouse_map.grid) * initial_storage_rate)
    if type(initial_count) is not int or initial_count < 0:
        raise ValueError("initial_count must be a nonnegative integer")
    if any(isinstance(x, bool) or not isinstance(x, (int, float)) or not isfinite(x) or x < 0
           for x in (interval_seconds, storage_seconds)):
        raise ValueError("interval and storage duration must be finite and nonnegative")
    if storage_seconds_range is not None:
        if not isinstance(storage_seconds_range, (tuple, list)) or len(storage_seconds_range) != 2:
            raise ValueError("storage_seconds_range must have two bounds")
        lo, hi = storage_seconds_range
        if any(isinstance(x, bool) or not isinstance(x, (int, float)) or not isfinite(x) or x < 0 for x in (lo, hi)) or lo > hi:
            raise ValueError("invalid storage duration range")
    else:
        lo = hi = storage_seconds
    rng = random.Random(seed)
    ins = sorted(f.id for f in warehouse_map.facilities if f.type == 'INBOUND')
    outs = sorted(f.id for f in warehouse_map.facilities if f.type == 'OUTBOUND')

    def weights(ports, values):
        if values is None:
            return [1.0] * len(ports)
        if not isinstance(values, dict) or set(values) != set(ports):
            raise ValueError("port weights must cover exactly the appropriate ports")
        result = [values[p] for p in ports]
        if any(isinstance(x, bool) or not isinstance(x, (int, float)) or not isfinite(x) or x < 0 for x in result) or not isfinite(sum(result)) or sum(result) <= 0:
            raise ValueError("port weights must be finite, nonnegative and have positive total")
        return result

    in_weights, out_weights = weights(ins, inbound_port_weights), weights(outs, outbound_port_weights)
    initial = tuple(f'I-{i:06}' for i in range(initial_count))
    inbound = tuple(Inbound(f'N-{i:06}', i * interval_seconds, rng.choices(ins, weights=in_weights, k=1)[0]) for i in range(inbound_count))
    def duration():
        return lo if lo == hi else rng.uniform(lo, hi)
    def out_port():
        return rng.choices(outs, weights=out_weights, k=1)[0]
    outbound = tuple(Outbound(cid, duration(), out_port()) for cid in initial) + tuple(
        Outbound(item.cargo_id, item.arrival_time + duration(), out_port()) for item in inbound)
    if any(not isfinite(o.release_time) for o in outbound) or any(not isfinite(i.arrival_time) for i in inbound):
        raise ValueError("generated time is not finite")
    return Workload(inbound, outbound, initial)
