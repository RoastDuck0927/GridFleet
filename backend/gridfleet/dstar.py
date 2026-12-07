"""Incremental D* Lite on a finite four-neighbour unit-cost grid."""
from functools import lru_cache
from heapq import heappop, heappush
from itertools import count
from math import inf

Cell = tuple[int, int]

@lru_cache(maxsize=32768)
def _grid_neighbors(rows,cols,cell):
    # Pure geometry only: obstacles and all mutable planner state are excluded.
    r,c=cell
    return tuple(n for n in ((r-1,c),(r,c-1),(r,c+1),(r+1,c))
                 if 0<=n[0]<rows and 0<=n[1]<cols)

class DStarLite:
    def __init__(self, rows: int, cols: int, start: Cell, goal: Cell, blocked=()):
        if type(rows) is not int or type(cols) is not int or rows <= 0 or cols <= 0:
            raise ValueError('invalid dimensions')
        self.rows, self.cols = rows, cols
        self._check(start); self._check(goal)
        self.start, self.last_start, self.goal = start, start, goal
        self.blocked = set(blocked)
        for cell in self.blocked: self._check(cell)
        self.g: dict[Cell,float] = {}
        self.rhs: dict[Cell,float] = {goal:0}
        self.km = 0
        self._heap = []
        self._active = {}
        self._counter = count()
        self.expansions = 0
        self.edge_updates = 0
        self._insert(goal)

    def _check(self, cell):
        if not isinstance(cell,tuple) or len(cell)!=2 or any(type(x) is not int for x in cell) or not (0<=cell[0]<self.rows and 0<=cell[1]<self.cols):
            raise ValueError(f'invalid cell {cell}')

    def _neighbors(self, cell):
        return iter(_grid_neighbors(self.rows,self.cols,tuple(cell)))

    @staticmethod
    def _heuristic(a,b): return abs(a[0]-b[0])+abs(a[1]-b[1])

    def _cost(self,a,b):
        return inf if a in self.blocked or b in self.blocked else 1

    def _key(self, cell):
        best=min(self.g.get(cell,inf),self.rhs.get(cell,inf))
        return (best+self._heuristic(self.start,cell)+self.km,best)

    def _insert(self,cell):
        key=self._key(cell); generation=next(self._counter)
        self._active[cell]=(key,generation)
        heappush(self._heap,(key,generation,cell))

    def _top(self):
        while self._heap:
            key,generation,cell=self._heap[0]
            if self._active.get(cell)==(key,generation): return key
            heappop(self._heap)
        return (inf,inf)

    def _pop(self):
        self._top(); key,generation,cell=heappop(self._heap)
        del self._active[cell]
        return key,cell

    def _update_vertex(self,cell):
        if cell != self.goal:
            # Unit edge costs permit comparing neighboring g values directly.
            # Blocked vertices and blocked neighbors retain infinite cost.
            best=inf
            if cell not in self.blocked:
                for neighbor in self._neighbors(cell):
                    if neighbor not in self.blocked:
                        value=self.g.get(neighbor,inf)
                        if value<best:best=value
            self.rhs[cell]=best+1
        self._active.pop(cell,None)
        if self.g.get(cell,inf) != self.rhs.get(cell,inf): self._insert(cell)

    def update_blocked(self, *, add=(), remove=()):
        add,remove=set(add),set(remove)
        if add & remove: raise ValueError('same cell added and removed')
        for cell in add|remove: self._check(cell)
        changed=(add-self.blocked)|(remove & self.blocked)
        self.blocked.update(add); self.blocked.difference_update(remove)
        affected=set(changed)
        for cell in changed: affected.update(self._neighbors(cell))
        # Before any expansion all non-goal values are infinity. Updating a
        # non-goal vertex can only record infinity, so avoid scanning its four
        # neighbors while preserving the same rhs and queue state.
        pristine=(not self.g and all(cell==self.goal or value==inf for cell,value in self.rhs.items())
                  and all(cell==self.goal for cell in self._active))
        for cell in sorted(affected):
            if pristine and cell!=self.goal:self.rhs[cell]=inf
            else:self._update_vertex(cell)
        self.edge_updates += len(changed)

    def move_start(self,start):
        self._check(start)
        self.km += self._heuristic(self.last_start,start)
        self.last_start=self.start=start

    def compute(self):
        while self._top() < self._key(self.start) or self.rhs.get(self.start,inf) != self.g.get(self.start,inf):
            if self._top() == (inf,inf): break
            old,u=self._pop(); new=self._key(u)
            self.expansions += 1
            if old < new:
                self._insert(u)
            elif self.g.get(u,inf) > self.rhs.get(u,inf):
                self.g[u]=self.rhs.get(u,inf)
                for p in self._neighbors(u): self._update_vertex(p)
            else:
                self.g[u]=inf; self._update_vertex(u)
                for p in self._neighbors(u): self._update_vertex(p)

    def path(self):
        self.compute()
        if self.start in self.blocked or self.goal in self.blocked or self.g.get(self.start,inf) == inf:
            return None
        result=[self.start]; seen={self.start}
        while result[-1] != self.goal:
            current=result[-1]
            choices=sorted((self._cost(current,n)+self.g.get(n,inf), n) for n in self._neighbors(current))
            if not choices or choices[0][0] == inf or choices[0][1] in seen:
                raise RuntimeError('inconsistent D* Lite path state')
            nxt=choices[0][1]; result.append(nxt); seen.add(nxt)
        return tuple(result)


@lru_cache(maxsize=32)
def _validate_immutable_navigation_map(warehouse_map):
    warehouse_map.validate()


def _navigation_map_is_immutable(warehouse_map):
    from gridfleet.map import Facility,WarehouseMap
    return (type(warehouse_map) is WarehouseMap and type(warehouse_map.grid) is tuple
            and all(type(row) is str for row in warehouse_map.grid)
            and type(warehouse_map.facilities) is tuple
            and all(type(f) is Facility and type(f.id) is str and type(f.type) is str
                    and type(f.row) is int and type(f.col) is int for f in warehouse_map.facilities)
            and type(warehouse_map.rows) is int and type(warehouse_map.cols) is int
            and type(warehouse_map.cell_size_meters) in (int,float) and type(warehouse_map.schema_version) is int)


@lru_cache(maxsize=64)
def _static_task_obstacles(warehouse_map,allowed_facilities):
    facilities={f.id:f for f in warehouse_map.facilities}
    allowed={(facilities[key].row,facilities[key].col) for key in allowed_facilities}
    return frozenset((r,c) for r,row in enumerate(warehouse_map.grid) for c,kind in enumerate(row)
                     if kind=="X" or (kind in "IOC" and (r,c) not in allowed))


def for_task(warehouse_map, start: Cell, goal: Cell, *, loaded: bool,
             inventory: set[Cell], allowed_facilities: frozenset[str] = frozenset(),
             handling_cargo_cell: Cell | None = None) -> DStarLite:
    """Construct one static navigation view; only task endpoints may be facilities."""
    immutable=_navigation_map_is_immutable(warehouse_map)
    if immutable:_validate_immutable_navigation_map(warehouse_map)
    else:warehouse_map.validate()
    facilities={f.id:f for f in warehouse_map.facilities}
    if not allowed_facilities <= set(facilities):
        raise ValueError('unknown facility')
    if any((facilities[id].row,facilities[id].col) not in (start,goal) for id in allowed_facilities):
        raise ValueError('facility permission must refer to a task endpoint')
    if handling_cargo_cell is not None and handling_cargo_cell not in (start,goal):
        raise ValueError('cargo exception must refer to a task endpoint')
    allowed_cells={(facilities[id].row,facilities[id].col) for id in allowed_facilities}
    standard_inventory=(not loaded or (type(inventory) in (set,frozenset) and all(
        type(cell) is tuple and len(cell)==2 and all(type(v) is int for v in cell)
        and 0<=cell[0]<warehouse_map.rows and 0<=cell[1]<warehouse_map.cols for cell in inventory)))
    if immutable and type(allowed_facilities) is frozenset and standard_inventory:
        blocked=set(_static_task_obstacles(warehouse_map,allowed_facilities))
        if loaded:blocked.update(cell for cell in inventory if cell!=handling_cargo_cell)
    else:
        # Preserve the legacy validation and membership semantics for unusual
        # caller inputs and map objects with mutable nested data.
        blocked=set()
        for r,row in enumerate(warehouse_map.grid):
            for c,kind in enumerate(row):
                cell=(r,c)
                if kind == "X" or (kind in "IOC" and cell not in allowed_cells) or (loaded and cell in inventory and cell != handling_cargo_cell):
                    blocked.add(cell)
    return DStarLite(warehouse_map.rows,warehouse_map.cols,start,goal,blocked)
