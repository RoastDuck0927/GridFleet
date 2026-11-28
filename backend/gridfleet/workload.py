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


def generate_workload(warehouse_map: WarehouseMap, *, seed: int, initial_count: int,
                      inbound_count: int, interval_seconds: float = 30.0,
                      storage_seconds: float = 300.0) -> Workload:
    warehouse_map.validate()
    if type(seed) is not int or any(type(n) is not int or n < 0 for n in (initial_count, inbound_count)):
        raise ValueError("seed must be an integer and counts nonnegative integers")
    if any(isinstance(x, bool) or not isinstance(x, (int, float)) or not isfinite(x) or x < 0
           for x in (interval_seconds, storage_seconds)):
        raise ValueError("interval and storage duration must be finite and nonnegative")
    rng = random.Random(seed)
    ins = sorted(f.id for f in warehouse_map.facilities if f.type == 'INBOUND')
    outs = sorted(f.id for f in warehouse_map.facilities if f.type == 'OUTBOUND')
    initial = tuple(f'I-{i:06}' for i in range(initial_count))
    inbound = tuple(Inbound(f'N-{i:06}', i * interval_seconds, rng.choice(ins)) for i in range(inbound_count))
    outbound = tuple(Outbound(cid, storage_seconds, rng.choice(outs)) for cid in initial) + tuple(
        Outbound(item.cargo_id, item.arrival_time + storage_seconds, rng.choice(outs)) for item in inbound)
    if any(not isfinite(o.release_time) for o in outbound) or any(not isfinite(i.arrival_time) for i in inbound):
        raise ValueError("generated time is not finite")
    return Workload(inbound, outbound, initial)
