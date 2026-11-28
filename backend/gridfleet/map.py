"""Immutable static map and validation, independent of the simulation engine."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import json
import math

FACILITIES = {"I": "INBOUND", "O": "OUTBOUND", "C": "CHARGING"}
CELL_TYPES = set("SAIOCX")


class MapError(ValueError):
    pass


@dataclass(frozen=True)
class Facility:
    id: str
    row: int
    col: int
    type: str


@dataclass(frozen=True)
class WarehouseMap:
    rows: int
    cols: int
    cell_size_meters: float
    grid: tuple[str, ...]
    facilities: tuple[Facility, ...]
    schema_version: int = 1

    @classmethod
    def from_dict(cls, value: dict) -> WarehouseMap:
        try:
            if type(value["rows"]) is not int or type(value["cols"]) is not int:
                raise MapError("rows and cols must be integers")
            if type(value.get("schemaVersion")) is not int or value["schemaVersion"] != 1:
                raise MapError("unsupported schemaVersion")
            raw_size = value["cellSizeMeters"]
            if isinstance(raw_size, bool) or not isinstance(raw_size, (int, float)):
                raise MapError("cellSizeMeters must be numeric")
            if not isinstance(value["grid"], list) or not all(isinstance(row, str) for row in value["grid"]):
                raise MapError("grid must be an array of strings")
            if not isinstance(value["facilities"], list):
                raise MapError("facilities must be an array")
            fs = []
            for item in value["facilities"]:
                if type(item["row"]) is not int or type(item["col"]) is not int:
                    raise MapError("facility coordinates must be integers")
                fs.append(Facility(item["id"], item["row"], item["col"], item["type"]))
            result = cls(value["rows"], value["cols"], float(raw_size), tuple(value["grid"]), tuple(fs))
            result.validate()
            return result
        except (KeyError, TypeError, OverflowError) as exc:
            raise MapError(f"invalid map structure: {exc}") from exc

    @classmethod
    def from_json(cls, value: str) -> WarehouseMap:
        try:
            return cls.from_dict(json.loads(value))
        except (json.JSONDecodeError, TypeError) as exc:
            raise MapError(f"invalid JSON: {exc}") from exc

    def to_dict(self) -> dict:
        return {"schemaVersion": self.schema_version, "rows": self.rows, "cols": self.cols,
                "cellSizeMeters": self.cell_size_meters, "grid": list(self.grid),
                "facilities": [{"id": f.id, "row": f.row, "col": f.col, "type": f.type}
                               for f in self.facilities]}

    def to_json(self) -> str:
        return json.dumps(self.to_dict(), ensure_ascii=False, indent=2)

    def neighbors(self, row: int, col: int):
        for r, c in ((row - 1, col), (row, col - 1), (row, col + 1), (row + 1, col)):
            if 0 <= r < self.rows and 0 <= c < self.cols:
                yield r, c

    def validate(self) -> None:
        if type(self.rows) is not int or type(self.cols) is not int or self.rows <= 0 or self.cols <= 0:
            raise MapError("rows and cols must be positive integers")
        if not math.isfinite(self.cell_size_meters) or self.cell_size_meters <= 0:
            raise MapError("cellSizeMeters must be finite and positive")
        if len(self.grid) != self.rows or any(len(row) != self.cols for row in self.grid):
            raise MapError("grid dimensions do not match rows and cols")
        if any(cell not in CELL_TYPES for row in self.grid for cell in row):
            raise MapError("unknown cell type")
        ids, coords = set(), set()
        for f in self.facilities:
            if not isinstance(f.id, str) or not f.id.strip() or f.id != f.id.strip():
                raise MapError("facility ID must be a nonempty trimmed string")
            if f.id in ids or (f.row, f.col) in coords:
                raise MapError("duplicate facility ID or coordinate")
            if not (0 <= f.row < self.rows and 0 <= f.col < self.cols):
                raise MapError(f"facility {f.id} is outside grid")
            if FACILITIES.get(self.grid[f.row][f.col]) != f.type:
                raise MapError(f"facility {f.id} does not match grid")
            ids.add(f.id)
            coords.add((f.row, f.col))
        actual = {(r, c) for r, row in enumerate(self.grid) for c, cell in enumerate(row) if cell in FACILITIES}
        if coords != actual:
            raise MapError("every facility cell must have exactly one facility")
        if {f.type for f in self.facilities} != set(FACILITIES.values()):
            raise MapError("at least one inbound, outbound and charging facility required")
        # Facility cells are endpoints, not transit cells. All endpoints must share
        # an aisle/storage component in the empty static map.
        passable = {(r, c) for r, row in enumerate(self.grid) for c, cell in enumerate(row) if cell in "SA"}
        if not passable or not any("S" in row for row in self.grid):
            raise MapError("map requires storage and traversable cells")
        remaining = set(passable)
        while remaining:
            start = min(remaining)
            seen, queue = {start}, deque([start])
            remaining.remove(start)
            while queue:
                for pos in self.neighbors(*queue.popleft()):
                    if pos in remaining:
                        remaining.remove(pos)
                        seen.add(pos)
                        queue.append(pos)
            if all(any(n in seen for n in self.neighbors(f.row, f.col)) for f in self.facilities):
                return
        raise MapError("facilities have no common traversable component")


def default_map() -> WarehouseMap:
    """Return the documented 30x50 baseline template with dedicated aisles."""
    rows,cols=30,50
    grid=[['A' if r in (0,rows-1) or c in (0,cols-1) or r%5==0 or c%5==0 else 'S'
           for c in range(cols)] for r in range(rows)]
    grid[0][0]='I';grid[0][cols-1]='O';grid[rows-1][0]='C'
    return WarehouseMap.from_dict({'schemaVersion':1,'rows':rows,'cols':cols,'cellSizeMeters':1,
        'grid':[''.join(row) for row in grid],
        'facilities':[{'id':'IN-01','row':0,'col':0,'type':'INBOUND'},
                      {'id':'OUT-01','row':0,'col':cols-1,'type':'OUTBOUND'},
                      {'id':'CH-01','row':rows-1,'col':0,'type':'CHARGING'}]})
