"""Conservative temporal inventory validation and bounded initial-layout search.

This is spatial feasibility evidence, not a traffic reservation or a proof
that the complete simulation can execute. No runtime inventory is moved here.
"""
from __future__ import annotations
from collections import deque
from bisect import insort
from dataclasses import dataclass
from math import isfinite
from typing import Callable

from gridfleet.map import WarehouseMap

Cell = tuple[int, int]

@dataclass(frozen=True)
class Stock:
    cargo_id: str
    cell: Cell
    release_time: float | None
    outbound_port: str | None

@dataclass(frozen=True)
class Removal:
    cargo_id: str
    release_time: float
    path: tuple[Cell, ...]

@dataclass(frozen=True)
class ValidationResult:
    valid: bool
    evidence: tuple[Removal, ...]
    reason: str
    explored: int

@dataclass(frozen=True)
class InitialCargo:
    cargo_id: str
    release_time: float
    outbound_port: str

@dataclass(frozen=True)
class LayoutResult:
    stocks: tuple[Stock, ...]
    score: float
    evidence: tuple[Removal, ...]
    explored_candidates: int
    score_breakdown: tuple[tuple[str, float], ...] = ()

@dataclass(frozen=True)
class InitialWeights:
    outbound: float = 0.30
    depth: float = 0.20
    blocking: float = 0.15
    traffic: float = 0.10

    def __post_init__(self):
        values = (self.outbound, self.depth, self.blocking, self.traffic)
        if any(isinstance(x, bool) or not isinstance(x, (int, float)) or not isfinite(x) or x < 0 for x in values) or not isfinite(sum(values)) or sum(values) <= 0:
            raise ValueError('weights must be finite, nonnegative and not all zero')

@dataclass(frozen=True)
class SearchProgress:
    completed: int
    total: int
    examined_candidates: int
    best_score: float

class PlanningError(ValueError):
    """Bounded strategy did not find a layout; this does not prove infeasibility."""


def _path(m: WarehouseMap, start: Cell, destination: Cell, occupied: set[Cell], *, neighbor_table=None) -> tuple[Cell, ...] | None:
    queue = deque([start])
    parents: dict[Cell, Cell | None] = {start: None}
    standard=type(m) is WarehouseMap
    while queue:
        p = queue.popleft()
        if p == destination:
            result = []
            while p is not None:
                result.append(p)
                p = parents[p]
            return tuple(reversed(result))
        row,col=p
        # Keep the map's documented neighbor order, avoiding a generator call
        # for every expanded cell on the standard immutable map.
        neighbors=(neighbor_table[p] if neighbor_table is not None else
                   ((row-1,col),(row,col-1),(row,col+1),(row+1,col)) if standard else m.neighbors(*p))
        for q in neighbors:
            r,c=q
            if (neighbor_table is None and standard and not (0<=r<m.rows and 0<=c<m.cols)) or q in parents or q in occupied:
                continue
            if q != destination and m.grid[r][c] not in 'SA':
                continue
            parents[q] = p
            queue.append(q)
    return None


def _storage_impact(m: WarehouseMap, source: Cell, occupied: set[Cell], *, neighbor_table=None):
    """Exact reachable storage and losses caused by deleting each vertex.

    Iterative DFS low-link values compute, for each candidate storage cell,
    the number of *other* storage cells disconnected from the source.
    """
    discovered={source:0};low={source:0};parent={source:None}
    subtree={source:0};loss={};clock=0
    def neighbors(node):
        adjacent=(m.neighbors(*node) if neighbor_table is None else neighbor_table[node])
        return (n for n in adjacent if n not in occupied and (n==source or m.grid[n[0]][n[1]] in 'SA'))
    stack=[(source,iter(neighbors(source)))]
    while stack:
        node,iterator=stack[-1]
        try:nxt=next(iterator)
        except StopIteration:
            stack.pop();p=parent[node]
            if p is not None:
                subtree[p]+=subtree[node]
                low[p]=min(low[p],low[node])
                if low[node]>=discovered[p]:loss[p]=loss.get(p,0)+subtree[node]
            continue
        if nxt not in discovered:
            clock+=1;discovered[nxt]=low[nxt]=clock;parent[nxt]=node
            subtree[nxt]=int(m.grid[nxt[0]][nxt[1]]=='S')
            stack.append((nxt,iter(neighbors(nxt))))
        elif nxt!=parent[node]:low[node]=min(low[node],discovered[nxt])
    reachable={node for node in discovered if m.grid[node[0]][node[1]]=='S'}
    return reachable,loss


def validate_temporal(m: WarehouseMap, stocks: tuple[Stock, ...], *, max_states: int = 10000) -> ValidationResult:
    m.validate()
    return _validate_temporal(m, stocks, max_states=max_states)


def _validate_temporal(m: WarehouseMap, stocks: tuple[Stock, ...], *, max_states: int = 10000) -> ValidationResult:
    # Internal callers validate the immutable map once before considering candidates.
    if type(max_states) is not int or max_states <= 0:
        raise ValueError('max_states must be positive')
    ids, cells = set(), set()
    outlets = {f.id: (f.row, f.col) for f in m.facilities if f.type == 'OUTBOUND'}
    for stock in stocks:
        if not isinstance(stock.cargo_id, str) or not stock.cargo_id or stock.cargo_id in ids:
            raise ValueError('duplicate or invalid cargo ID')
        if not isinstance(stock.cell, tuple) or len(stock.cell) != 2 or any(type(v) is not int for v in stock.cell):
            raise ValueError('invalid storage cell')
        r, c = stock.cell
        if not (0 <= r < m.rows and 0 <= c < m.cols) or m.grid[r][c] != 'S' or stock.cell in cells:
            raise ValueError('duplicate or invalid storage cell')
        if stock.release_time is None:
            if stock.outbound_port is not None:
                raise ValueError('permanent cargo cannot have outbound port')
        elif isinstance(stock.release_time, bool) or not isinstance(stock.release_time, (int,float)) or not isfinite(stock.release_time) or stock.release_time < 0 or stock.outbound_port not in outlets:
            raise ValueError('invalid release or outbound port')
        ids.add(stock.cargo_id); cells.add(stock.cell)
    # Each temporal search may visit hundreds of changing inventory states.
    # Only static ordered adjacency is shared; every BFS still sees its own
    # current occupancy and returns the same shortest-path tie order.
    neighbor_table=None
    if type(m) is WarehouseMap:
        neighbor_table={(r,c):tuple(m.neighbors(r,c)) for r,row in enumerate(m.grid)
                        for c,kind in enumerate(row) if kind == 'S' or kind == 'A'}
    indexed = {s.cargo_id: s for s in stocks}
    pending = frozenset(s.cargo_id for s in stocks if s.release_time is not None)
    permanent = {s.cell for s in stocks if s.release_time is None}
    # Keep one iterator per DFS depth instead of materializing a new pending
    # set and full evidence tuple for every sibling. Equal release times can
    # otherwise create hundreds of thousands of large copies at once.
    stack = [(pending, (), None)]
    visited = set()
    explored = 0
    while stack and explored < max_states:
        remaining, evidence, choices = stack[-1]
        if choices is None:
            if remaining in visited:
                stack.pop();continue
            visited.add(remaining);explored += 1
            if not remaining:
                return ValidationResult(True, evidence, "validated", explored)
            earliest=min(indexed[cid].release_time for cid in remaining)
            occupied=permanent | {indexed[cid].cell for cid in remaining}
            def paths(ordered,occupied_cells,earliest_release):
                for cid in ordered:
                    item=indexed[cid]
                    if item.release_time!=earliest_release:continue
                    route=_path(m,item.cell,outlets[item.outbound_port],occupied_cells-{item.cell},neighbor_table=neighbor_table)
                    if route is not None:yield cid,route
            choices=paths(sorted(remaining),occupied,earliest)
            stack[-1]=(remaining,evidence,choices)
        try:cid,route=next(choices)
        except StopIteration:
            stack.pop();continue
        item=indexed[cid]
        stack.append((remaining-{cid},evidence+(Removal(cid,item.release_time,route),),None))
    # Exhausted lazy frames are not pending branches. Probe the remaining
    # iterators to retain the eager search failure distinction at the limit.
    pending_branch=any(choices is None or next(choices,None) is not None for _,_,choices in reversed(stack))
    reason = "search limit reached" if pending_branch else "no release-ordered path found by validator"
    return ValidationResult(False, (), reason, explored)


def optimize_initial(m: WarehouseMap, cargos: tuple[InitialCargo, ...], *, beam_width: int = 8,
                     max_validator_states: int = 10000, weights: InitialWeights = InitialWeights(),
                     future_inbound_demand: dict[str, float] | None = None,
                     traffic_cost: dict[Cell, float] | None = None,
                     progress: Callable[[SearchProgress],None] | None = None) -> LayoutResult:
    """Bounded deterministic beam search over scored, validated partial layouts.

    Cost combines virtual-outbound distance, release-rank/depth mismatch,
    loss of accessible empty storage weighted by future inbound demand, and
    externally supplied normalized traffic cost. Initial placement has no
    fictitious inbound-trip cost; the remaining weights are renormalized.
    This bounded heuristic does not claim global optimality.
    """
    m.validate()
    if type(beam_width) is not int or beam_width <= 0:
        raise ValueError('beam_width must be positive')
    if progress is not None and not callable(progress):raise ValueError('progress must be callable')
    if type(max_validator_states) is not int or max_validator_states <= 0:
        raise ValueError('max_validator_states must be positive')
    outlets = {f.id for f in m.facilities if f.type == 'OUTBOUND'}
    ids = set()
    for item in cargos:
        if not isinstance(item.cargo_id, str) or not item.cargo_id or item.cargo_id in ids or isinstance(item.release_time, bool) or not isinstance(item.release_time,(int,float)) or not isfinite(item.release_time) or item.release_time < 0 or item.outbound_port not in outlets:
            raise ValueError('invalid or duplicate initial cargo')
        ids.add(item.cargo_id)
    cells = [(r,c) for r,row in enumerate(m.grid) for c,kind in enumerate(row) if kind == 'S']
    if len(cargos) > len(cells):
        raise PlanningError('insufficient storage cells for all specified cargo')
    aisles = [(r,c) for r,row in enumerate(m.grid) for c,kind in enumerate(row) if kind == 'A']
    if cargos and not aisles:
        raise PlanningError('depth scoring requires an aisle')
    # Graph distances over static storage and aisles, never over facility cells.
    depth = {}
    queue = deque(aisles)
    for pos in aisles: depth[pos] = 0
    while queue:
        pos = queue.popleft()
        for nxt in m.neighbors(*pos):
            if nxt not in depth and m.grid[nxt[0]][nxt[1]] in 'SA':
                depth[nxt] = depth[pos] + 1
                queue.append(nxt)
    cells = [cell for cell in cells if cell in depth]
    ordered = sorted(cargos, key=lambda x: (-x.release_time, x.cargo_id))
    time_values = sorted({x.release_time for x in cargos})
    ranks = {t: (i / max(1, len(time_values)-1)) for i,t in enumerate(time_values)}
    max_depth = max((depth[c] for c in cells), default=1) or 1
    max_distance = max(1, m.rows * m.cols)
    inbound_ports = {f.id: (f.row, f.col) for f in m.facilities if f.type == 'INBOUND'}
    demand = future_inbound_demand if future_inbound_demand is not None else {p:1.0 for p in inbound_ports}
    if not isinstance(demand, dict) or not set(demand) <= set(inbound_ports) or any(isinstance(v, bool) or not isinstance(v, (int,float)) or not isfinite(v) or v < 0 for v in demand.values()) or not isfinite(sum(demand.values())):
        raise ValueError('invalid future inbound demand')
    traffic = traffic_cost if traffic_cost is not None else {}
    if not isinstance(traffic, dict) or any(cell not in depth or isinstance(v, bool) or not isinstance(v, (int,float)) or not isfinite(v) or not 0 <= v <= 1 for cell,v in traffic.items()):
        raise ValueError('traffic cost must map traversable cells to values in [0,1]')
    if not isinstance(weights, InitialWeights):
        raise ValueError('weights must be InitialWeights')
    def accessible(source: Cell, occupied: set[Cell]) -> set[Cell]:
        seen = {source}
        queue = deque([source])
        while queue:
            current = queue.popleft()
            for nxt in m.neighbors(*current):
                if nxt not in seen and nxt not in occupied and m.grid[nxt[0]][nxt[1]] in 'SA':
                    seen.add(nxt); queue.append(nxt)
        return seen & set(cells)
    base = {port:accessible(pos, set()) for port,pos in inbound_ports.items()}
    # The map is immutable during this optimization. Reuse only its ordered
    # static adjacency; occupancy and low-link state remain per candidate.
    neighbor_table=None
    if type(m) is WarehouseMap:
        neighbor_table={(r,c):tuple(m.neighbors(r,c)) for r,row in enumerate(m.grid)
                        for c,kind in enumerate(row) if kind in "SA"}
        neighbor_table.update((pos,tuple(m.neighbors(*pos))) for pos in inbound_ports.values())
    weight_sum = weights.outbound + weights.depth + weights.blocking + weights.traffic
    def breakdown(proposed, evidence, summaries=None, added=None, totals=None, added_distance=None, baseline=None):
        if totals is None:
            distance=sum((len(ev.path)-1) / max_distance for ev in evidence) / len(proposed)
            mismatch=sum(abs(depth[s.cell] / max_depth-ranks[s.release_time]) for s in proposed) / len(proposed)
            congestion=sum(traffic.get(s.cell,0.0) for s in proposed) / len(proposed)
        else:
            current=proposed[-1]
            distance=(totals[0]+(len(evidence[0].path)-1 if added_distance is None else added_distance)/max_distance)/len(proposed)
            mismatch=(totals[1]+abs(depth[current.cell]/max_depth-ranks[current.release_time]))/len(proposed)
            congestion=(totals[2]+traffic.get(current.cell,0.0))/len(proposed)
        total_demand = sum(demand.values())
        blocked = 0.0
        if baseline is not None:
            for port,amount in demand.items():
                if amount==0:continue
                available,unreachable,impact=baseline[port]
                count=len(available)-(added in available)
                if count:
                    missing=len(unreachable)-(added in unreachable)+impact.get(added,0)
                    blocked += amount / total_demand * missing / count
        elif total_demand:
            occupied = {s.cell for s in proposed}
            for port, amount in demand.items():
                if amount == 0:continue
                available_before = base[port] - occupied
                if available_before:
                    if summaries is None:
                        missing=len(available_before-accessible(inbound_ports[port],occupied))
                    else:
                        reachable,impact=summaries[port]
                        missing=len(available_before-reachable)+impact.get(added,0)
                    blocked += amount / total_demand * missing / len(available_before)
        return (('outbound',distance), ('depth',mismatch), ('blocking',blocked), ('traffic',congestion))
    beam: list[tuple[float, tuple[Stock, ...], tuple[Removal, ...]]] = [(0.0, (), ())]
    examined = 0
    for completed,cargo in enumerate(ordered,1):
        next_beam = []
        for _, existing, previous_evidence in beam:
            used = {s.cell for s in existing}
            totals=(sum((len(ev.path)-1)/max_distance for ev in previous_evidence),
                    sum(abs(depth[item.cell]/max_depth-ranks[item.release_time]) for item in existing),
                    sum(traffic.get(item.cell,0.0) for item in existing))
            summaries={port:_storage_impact(m,pos,used,neighbor_table=neighbor_table) for port,pos in inbound_ports.items() if demand.get(port,0)>0}
            # The available and unreachable sets differ between candidates by
            # only their one newly occupied cell; compute them once per beam.
            baseline={port:(base[port]-used,(base[port]-used)-reachable,impact)
                      for port,(reachable,impact) in summaries.items()}
            # All existing cargo releases no earlier than the cargo currently
            # inserted. If it can leave first, the existing verified sequence
            # remains valid; a single reverse BFS supplies all such paths.
            facility=next(f for f in m.facilities if f.id==cargo.outbound_port)
            goal=(facility.row,facility.col)
            parent={goal:None};distance_to_goal={goal:0};queue=deque([goal])
            while queue:
                node=queue.popleft()
                for nxt in m.neighbors(*node):
                    if nxt in parent or nxt in used or m.grid[nxt[0]][nxt[1]] not in 'SA':continue
                    parent[nxt]=node;distance_to_goal[nxt]=distance_to_goal[node]+1;queue.append(nxt)
            has_equal_release=any(item.release_time==cargo.release_time for item in existing)
            for cell in cells:
                if cell in used:
                    continue
                examined += 1
                proposed = existing + (Stock(cargo.cargo_id, cell, cargo.release_time, cargo.outbound_port),)
                fast_totals=None
                if cell in parent:
                    fast_totals=totals
                    evidence=None
                elif has_equal_release:
                    # Equal-time goods can unblock one another in another order.
                    result=_validate_temporal(m,proposed,max_states=max_validator_states)
                    if not result.valid:continue
                    evidence=result.evidence
                else:
                    continue
                parts = dict(breakdown(proposed, evidence, summaries, cell, fast_totals, distance_to_goal[cell] if fast_totals is not None else None, baseline))
                score = (weights.outbound * parts['outbound'] + weights.depth * parts['depth'] +
                         weights.blocking * parts['blocking'] + weights.traffic * parts['traffic']) / weight_sum
                # Most candidates cannot enter the beam. Avoid building their
                # path evidence and deterministic tie key while preserving the
                # exact score and ordering used by the exhaustive comparison.
                if len(next_beam)>=beam_width and score>next_beam[-1][0]:continue
                tie = tuple(sorted((s.cargo_id, s.cell) for s in proposed))
                if len(next_beam)>=beam_width and (score,tie)>=(next_beam[-1][0],next_beam[-1][1]):continue
                if fast_totals is not None:
                    route=[];node=cell
                    while node is not None:
                        route.append(node);node=parent[node]
                    evidence=(Removal(cargo.cargo_id,cargo.release_time,tuple(route)),)+previous_evidence
                # Keep only the best beam entries as candidates arrive; the
                # ordering is exactly the same as sorting all candidates.
                insort(next_beam,(score,tie,proposed,evidence))
                if len(next_beam)>beam_width:next_beam.pop()
        if not next_beam:
            raise PlanningError(f'bounded initial-layout search found no complete candidate after {cargo.cargo_id}; not an infeasibility proof')
        beam = [(score, proposed, evidence) for score, _, proposed, evidence in next_beam[:beam_width]]
        if progress is not None:progress(SearchProgress(completed,len(ordered),examined,beam[0][0]))
    score, stocks, evidence = beam[0]
    parts = breakdown(stocks, evidence) if stocks else ()
    return LayoutResult(tuple(sorted(stocks, key=lambda s:s.cargo_id)), score, evidence, examined, parts)

@dataclass(frozen=True)
class ProtectedInbound:
    cargo_id: str
    inbound_port: str
    reserved_cell: Cell

@dataclass(frozen=True)
class AllocationResult:
    cell: Cell | None
    score: float | None
    inbound_path: tuple[Cell, ...]
    evidence: tuple[Removal, ...]
    checked: int
    reason: str
    score_breakdown: tuple[tuple[str,float], ...] = ()

@dataclass(frozen=True)
class DynamicWeights:
    inbound: float = .25
    outbound: float = .30
    depth: float = .20
    blocking: float = .15
    traffic: float = .10

    def __post_init__(self):
        values=(self.inbound,self.outbound,self.depth,self.blocking,self.traffic)
        if any(isinstance(v,bool) or not isinstance(v,(int,float)) or not isfinite(v) or v<0 for v in values) or not isfinite(sum(values)) or sum(values)<=0:
            raise ValueError('dynamic weights must be finite, nonnegative and not all zero')


def allocate_storage(m: WarehouseMap, cargo: InitialCargo, inbound_port: str,
                     projected: tuple[Stock, ...], *,
                     protected_inbounds: tuple[ProtectedInbound, ...] = (),
                     batch_size: int = 20, max_validator_states: int = 10000,
                     weights: DynamicWeights = DynamicWeights(),
                     future_inbound_demand: dict[str,float] | None = None,
                     traffic_cost: dict[Cell,float] | None = None,
                     origin: Cell | None = None, excluded_cells: frozenset[Cell] = frozenset()) -> AllocationResult:
    """Search all ranked candidates until one passes conservative static checks.

    `projected` includes actual inventory and pending reservations. The caller
    must atomically reserve the returned cell and independently coordinate
    continuous-time traffic; this function does not modify the world.
    """
    if type(batch_size) is not int or batch_size <= 0:
        raise ValueError('batch_size must be positive')
    m.validate()
    ports = {f.id: f for f in m.facilities}
    if inbound_port not in ports or ports[inbound_port].type != 'INBOUND':
        raise ValueError('invalid inbound port')
    if cargo.cargo_id in {s.cargo_id for s in projected}:
        raise ValueError('cargo is already in projected inventory')
    # Validate inputs, including duplicate cells and permanent-stock consistency,
    # without assuming the currently projected layout has a feasible sequence.
    baseline = _validate_temporal(m, projected, max_states=max_validator_states)
    if not baseline.valid:
        return AllocationResult(None, None, (), (), 0, 'projected inventory failed validation: ' + baseline.reason)
    port = ports[inbound_port]
    start = (port.row, port.col) if origin is None else origin
    if (not isinstance(start,tuple) or len(start)!=2 or any(type(x) is not int for x in start)
            or not (0<=start[0]<m.rows and 0<=start[1]<m.cols)
            or (m.grid[start[0]][start[1]] not in 'AS' and start!=(port.row,port.col))):
        raise ValueError('invalid inbound planning origin')
    if (not isinstance(excluded_cells,(set,frozenset)) or any(not isinstance(cell,tuple) or len(cell)!=2
            or any(type(x) is not int for x in cell) or not (0<=cell[0]<m.rows and 0<=cell[1]<m.cols)
            or m.grid[cell[0]][cell[1]]!='S' for cell in excluded_cells)):
        raise ValueError('invalid excluded storage cells')
    outlet = ports.get(cargo.outbound_port)
    if not outlet or outlet.type != 'OUTBOUND':
        raise ValueError('invalid outbound port')
    if isinstance(cargo.release_time, bool) or not isinstance(cargo.release_time, (int, float)) or not isfinite(cargo.release_time) or cargo.release_time < 0 or not isinstance(cargo.cargo_id, str) or not cargo.cargo_id:
        raise ValueError('invalid cargo')
    indexed = {s.cargo_id:s for s in projected}
    for prior in protected_inbounds:
        if prior.cargo_id not in indexed or indexed[prior.cargo_id].cell != prior.reserved_cell:
            raise ValueError('protected inbound must match projected reservation')
        facility = ports.get(prior.inbound_port)
        if not facility or facility.type != 'INBOUND':
            raise ValueError('protected inbound must reference an inbound port')
    occupied = {s.cell for s in projected}
    if start in occupied:raise ValueError('inbound planning origin is occupied')
    if not isinstance(weights,DynamicWeights):raise ValueError('invalid dynamic weights')
    inbound_ports={f.id:(f.row,f.col) for f in m.facilities if f.type=='INBOUND'}
    demand=future_inbound_demand if future_inbound_demand is not None else {p:1.0 for p in inbound_ports}
    if not isinstance(demand,dict) or not set(demand)<=set(inbound_ports) or any(isinstance(x,bool) or not isinstance(x,(int,float)) or not isfinite(x) or x<0 for x in demand.values()) or not isfinite(sum(demand.values())):
        raise ValueError('invalid future inbound demand')
    traffic=traffic_cost if traffic_cost is not None else {}
    if not isinstance(traffic,dict) or any(not isinstance(cell,tuple) or len(cell)!=2 or any(type(i) is not int for i in cell) or not (0<=cell[0]<m.rows and 0<=cell[1]<m.cols) or isinstance(v,bool) or not isinstance(v,(int,float)) or not isfinite(v) or not 0<=v<=1 for cell,v in traffic.items()):
        raise ValueError('invalid traffic cost')
    summaries={port:_storage_impact(m,pos,occupied) for port,pos in inbound_ports.items() if demand.get(port,0)>0}
    before={port:summary[0] for port,summary in summaries.items()}
    aisle=[(r,c) for r,row in enumerate(m.grid) for c,kind in enumerate(row) if kind=='A']
    depths={pos:0 for pos in aisle};q=deque(aisle)
    while q:
        node=q.popleft()
        for nxt in m.neighbors(*node):
            if nxt not in depths and m.grid[nxt[0]][nxt[1]] in 'SA':
                depths[nxt]=depths[node]+1;q.append(nxt)
    max_depth=max(depths.values(),default=1) or 1
    releases=sorted({s.release_time for s in projected if s.release_time is not None}|{cargo.release_time})
    release_rank=releases.index(cargo.release_time)/max(1,len(releases)-1)
    normalizer=max(1,m.rows*m.cols)
    weight_sum=weights.inbound+weights.outbound+weights.depth+weights.blocking+weights.traffic
    def search_tree(root, blocked):
        parents={root:None};queue=deque([root])
        while queue:
            node=queue.popleft()
            for nxt in m.neighbors(*node):
                if nxt in parents or nxt in blocked or m.grid[nxt[0]][nxt[1]] not in 'SA':continue
                parents[nxt]=node;queue.append(nxt)
        return parents
    incoming_tree=search_tree(start,occupied)
    outgoing_tree=search_tree((outlet.row,outlet.col),set())
    def backtrace(tree, cell):
        result=[]
        while cell is not None:
            result.append(cell);cell=tree[cell]
        return tuple(result)
    ranked = []
    for r, row in enumerate(m.grid):
        for c, kind in enumerate(row):
            cell = (r,c)
            if kind != 'S' or cell in occupied or cell in excluded_cells:
                continue
            if cell not in incoming_tree or cell not in outgoing_tree:
                continue
            in_path=tuple(reversed(backtrace(incoming_tree,cell)))
            # Empty-map output estimate is a ranking heuristic, not a rejection
            # based on present temporary blocking.
            out_path=backtrace(outgoing_tree,cell)
            if cell not in depths:continue
            block=0.0; total_demand=sum(demand.values())
            if total_demand:
                for id,amount in demand.items():
                    if amount==0:continue
                    previous=before[id]-{cell}
                    if previous:
                        block+=amount/total_demand*summaries[id][1].get(cell,0)/len(previous)
            parts=(('inbound',(len(in_path)-1)/normalizer),('outbound',(len(out_path)-1)/normalizer),
                   ('depth',abs(depths[cell]/max_depth-release_rank)),('blocking',block),('traffic',traffic.get(cell,0.0)))
            values=dict(parts)
            score=(weights.inbound*values['inbound']+weights.outbound*values['outbound']+weights.depth*values['depth']+
                   weights.blocking*values['blocking']+weights.traffic*values['traffic'])/weight_sum
            ranked.append((score, cell, in_path,parts))
    ranked.sort(key=lambda entry: (entry[0], entry[1]))
    # The already verified release sequence can sometimes be extended with
    # one real route. Earlier removals must not cross the new pallet; after
    # that pallet departs the original remaining evidence is unchanged.
    prefix=tuple(item for item in baseline.evidence if item.release_time<cargo.release_time)
    suffix=baseline.evidence[len(prefix):]
    earlier_paths={cell for item in prefix for cell in item.path}
    occupied_after_prefix=occupied-{indexed[item.cargo_id].cell for item in prefix}
    checked = 0
    search_limited = False
    for begin in range(0, len(ranked), batch_size):
        for score, cell, in_path, parts in ranked[begin:begin + batch_size]:
            checked += 1
            updated = projected + (Stock(cargo.cargo_id, cell, cargo.release_time, cargo.outbound_port),)
            future_occupied = occupied | {cell}
            safe = True
            for prior in protected_inbounds:
                f = ports[prior.inbound_port]
                if _path(m, (f.row,f.col), prior.reserved_cell, future_occupied - {prior.reserved_cell}) is None:
                    safe = False
                    break
            if not safe:
                continue
            safe_prefix=prefix
            if cell in earlier_paths:
                # Preserve the release order but repair any earlier route that
                # crosses the candidate. Every repair uses the actual remaining
                # pallets plus the new pallet; failure falls back to full search.
                blocked=set(occupied)|{cell};repaired=[]
                for item in prefix:
                    stock=indexed[item.cargo_id];blocked.remove(stock.cell)
                    if cell not in item.path:
                        repaired.append(item);continue
                    destination=ports[stock.outbound_port]
                    prior_route=_path(m,stock.cell,(destination.row,destination.col),blocked)
                    if prior_route is None:
                        safe_prefix=None;break
                    repaired.append(Removal(item.cargo_id,item.release_time,prior_route))
                if safe_prefix is not None:safe_prefix=tuple(repaired)
            if safe_prefix is not None:
                route=_path(m,cell,(outlet.row,outlet.col),occupied_after_prefix)
                if route is not None:
                    evidence=safe_prefix+(Removal(cargo.cargo_id,cargo.release_time,route),)+suffix
                    return AllocationResult(cell,score,in_path,evidence,checked,"validated candidate",parts)
            validation = _validate_temporal(m, updated, max_states=max_validator_states)
            if validation.valid:
                return AllocationResult(cell, score, in_path, validation.evidence, checked, 'validated candidate', parts)
            search_limited |= validation.reason == 'search limit reached'
    reason = ('validator search limit reached for at least one candidate' if search_limited else
              'no candidate passed conservative static validation; traffic availability was not evaluated')
    return AllocationResult(None, None, (), (), checked, reason)
