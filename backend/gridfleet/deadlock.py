"""Conservative wait-for cycle detection; recovery is a separate operation."""
from dataclasses import dataclass
from math import isfinite

@dataclass(frozen=True)
class WaitEdge:
    waiter: str
    holder: str
    since: float
    expected_release: float | None = None
    holder_version: int | None = None
    waiter_version: int | None = None


def edge_from_reservation_conflict(waiter,conflict,*,since):
    """Translate an actual vehicle reservation conflict into a wait edge.

    Static obstacles and stale proposals do not identify a vehicle holder and
    therefore cannot be represented as a vehicle-to-vehicle wait edge.
    """
    from gridfleet.reservations import ReservationConflict
    if (not isinstance(waiter,str) or not waiter or not isinstance(conflict,ReservationConflict)
            or not isinstance(conflict.holder,str) or not conflict.holder or conflict.holder==waiter
            or isinstance(since,bool) or not isinstance(since,(int,float)) or not isfinite(since) or since<0):
        raise ValueError('conflict does not identify a valid waiting vehicle and holder')
    return WaitEdge(waiter,conflict.holder,since,conflict.expected_release,conflict.holder_version,conflict.requester_version)


def current_reservation_edges(edges,table):
    """Discard observed waits whose real holder reservation has changed."""
    from gridfleet.reservations import ReservationTable
    if not isinstance(table,ReservationTable):raise ValueError('reservation table required')
    current=[]
    for edge in edges:
        if (not isinstance(edge,WaitEdge) or type(edge.holder_version) is not int or edge.holder_version<=0
                or type(edge.waiter_version) is not int or edge.waiter_version<=0):
            raise ValueError('versioned reservation wait edges required')
        holder=table.get(edge.holder);waiter=table.get(edge.waiter)
        if (holder is not None and holder.version==edge.holder_version and waiter is not None and waiter.version==edge.waiter_version
                and (edge.expected_release is None or edge.expected_release>table.now)):current.append(edge)
    return tuple(current)


def find_cycles(edges: tuple[WaitEdge,...], *, now: float, threshold: float = 10.0):
    if isinstance(now,bool) or isinstance(threshold,bool) or not isinstance(now,(int,float)) or not isinstance(threshold,(int,float)) or not isfinite(now) or not isfinite(threshold) or now<0 or threshold<0:
        raise ValueError('invalid deadlock clock or threshold')
    graph={}
    for e in edges:
        if not isinstance(e.waiter,str) or not e.waiter or not isinstance(e.holder,str) or not e.holder:
            raise ValueError('invalid wait edge')
        if isinstance(e.since,bool) or not isinstance(e.since,(int,float)) or not isfinite(e.since) or not 0<=e.since<=now:
            raise ValueError('invalid wait start')
        if e.expected_release is not None and (isinstance(e.expected_release,bool) or not isinstance(e.expected_release,(int,float)) or not isfinite(e.expected_release) or e.expected_release<0):
            raise ValueError('invalid expected release')
        if now-e.since<threshold or (e.expected_release is not None and e.expected_release>now):
            continue
        graph.setdefault(e.waiter,set()).add(e.holder);graph.setdefault(e.holder,set())
    # Iterative reachability is intentionally simple and bounded by input graph.
    # The intersection of forward and reverse reachability is one SCC.
    reverse={n:set() for n in graph}
    for u,neighbors in graph.items():
        for v in neighbors: reverse[v].add(u)
    def reach(start,adj):
        seen={start}; stack=[start]
        while stack:
            for nxt in adj[stack.pop()]:
                if nxt not in seen: seen.add(nxt);stack.append(nxt)
        return seen
    remaining=set(graph); cycles=[]
    while remaining:
        node=min(remaining); group=reach(node,graph)&reach(node,reverse)
        remaining-=group
        if len(group)>1 or node in graph[node]:cycles.append(tuple(sorted(group)))
    return tuple(sorted(cycles))

@dataclass(frozen=True)
class YieldResult:
    plan: object | None
    attempts: int
    reason: str


def try_safe_yield(*, robot_id, at, candidates, warehouse_map, inventory, loaded,
                   table, battery, config, to_charger_wh, waiting_wh, charger_reachable,
                   max_attempts=5):
    """Try bounded alternative parking reservations; no cargo transfer occurs.

    The caller must provide safe candidate cells and conservative charging and
    waiting budgets. A reserved yield is not itself proof of deadlock recovery.
    """
    from gridfleet.config import ScenarioConfig
    from gridfleet.dstar import for_task
    from gridfleet.energy import Battery, trajectory_energy
    from gridfleet.motion import build_trajectory
    from gridfleet.reservations import ReservationConflict, ReservationTable
    if not isinstance(table,ReservationTable) or not isinstance(battery,Battery) or not isinstance(config,ScenarioConfig):
        raise ValueError('invalid recovery components')
    if type(max_attempts) is not int or max_attempts<=0 or type(loaded) is not bool:
        raise ValueError('invalid recovery limits or load state')
    if table.warehouse_map!=warehouse_map or table.time_buffer<config.time_safety_buffer or battery.capacity_wh!=config.battery_capacity_wh or table.now!=at or table.half_row<config.robot_length/2+config.safety_margin or table.half_col<config.robot_width/2+config.safety_margin:
        raise ValueError('incompatible recovery components')
    old=table.get(robot_id)
    if old is None or old.trajectory.velocity_at(at)!=0:
        raise ValueError('yield requires an existing stopped robot')
    pos=old.trajectory.position_at(at);size=warehouse_map.cell_size_meters
    start=(round(pos[0]/size-.5),round(pos[1]/size-.5))
    if ((start[0]+.5)*size,(start[1]+.5)*size)!=pos:
        raise ValueError('yield requires a cell-centred stop')
    candidates=tuple(candidates)
    if any(not isinstance(c,tuple) or len(c)!=2 or any(type(v) is not int for v in c) for c in candidates):
        raise ValueError('invalid candidate')
    ordered=sorted(set(candidates),key=lambda c:(abs(c[0]-start[0])+abs(c[1]-start[1]),c))
    if loaded:
        half_row=max(config.robot_length,config.pallet_length)/2+config.safety_margin
        half_col=max(config.robot_width,config.pallet_width)/2+config.safety_margin
    else:
        half_row=config.robot_length/2+config.safety_margin
        half_col=config.robot_width/2+config.safety_margin
    static=set(inventory) if loaded else set()
    static.update((r,c) for r,row in enumerate(warehouse_map.grid) for c,k in enumerate(row) if k in 'XIOC')
    attempts=0
    for target in ordered:
        if attempts>=max_attempts:break
        attempts+=1
        if target==start or not (0<=target[0]<warehouse_map.rows and 0<=target[1]<warehouse_map.cols) or warehouse_map.grid[target[0]][target[1]] not in 'SA':continue
        planner=for_task(warehouse_map,start,target,loaded=loaded,inventory=inventory)
        path=planner.path()
        if path is None:continue
        trajectory=build_trajectory(path,cell_size=size,acceleration=config.acceleration,deceleration=config.deceleration,
                                    max_speed=config.max_speed,direction_change_time=config.direction_change_time,start_time=at)
        cost=trajectory_energy(trajectory,move_power_w=config.loaded_power if loaded else config.empty_power,
                               idle_power_w=config.idle_power)
        if not battery.can_accept(cost,to_charger_wh,waiting_wh,config.energy_reserve,charger_reachable=charger_reachable):continue
        try:
            plan=table.replace_at_stop(robot_id,trajectory,at,blocked_cells=static,half_row=half_row,half_col=half_col)
            return YieldResult(plan,attempts,'yield trajectory reserved; execution and cycle clearance not yet verified')
        except ReservationConflict:
            continue
    return YieldResult(None,attempts,'bounded recovery strategy found no safe yield; not an infeasibility proof')

class ReservationWaitTracker:
    """Track one currently blocked reservation request per vehicle.

    Observations must come from actual reservation conflicts at the shared
    table clock. A changed request, holder version or blocked cell restarts the
    wait; expired and stale edges are removed before cycle detection. Callers
    must identify changed task intents with request_id or clear the old wait.
    """
    def __init__(self,table,*,threshold=10.0):
        from gridfleet.reservations import ReservationTable
        if not isinstance(table,ReservationTable) or isinstance(threshold,bool) or not isinstance(threshold,(int,float)) or not isfinite(threshold) or threshold<0:
            raise ValueError('invalid reservation wait tracker')
        self.table=table;self.threshold=threshold;self._waits={};self._runner=None;self._callback=None
        self._timer_versions={};self._last_report=None
    def observe(self,waiter,conflict,*,at,request_id=None):
        if request_id is not None and (not isinstance(request_id,str) or not request_id):
            raise ValueError("request ID must be a nonempty string or None")
        if isinstance(at,bool) or not isinstance(at,(int,float)) or not isfinite(at) or at!=self.table.now:
            raise ValueError('observation must use the reservation clock')
        edge=edge_from_reservation_conflict(waiter,conflict,since=at)
        if not current_reservation_edges((edge,),self.table):raise ValueError('reservation conflict is stale or already released')
        if self._runner is not None:
            key='deadlock-wait:'+waiter
            if self._runner.engine.status not in ('CREATED','RUNNING','PAUSED'):raise ValueError('shared runner is no longer active')
            if key in self._runner.clock.meters or (waiter not in self._timer_versions and key in self._runner.engine.versions):
                raise ValueError('deadlock timer namespace already in use')
        previous=self._waits.get(waiter)
        if (previous is not None and previous[1]==conflict.cell and previous[0].holder==edge.holder
                and previous[0].holder_version==edge.holder_version and previous[0].waiter_version==edge.waiter_version
                and previous[2]==request_id):
            edge=WaitEdge(waiter,edge.holder,previous[0].since,edge.expected_release,edge.holder_version,edge.waiter_version)
        changed=previous is None or previous!=(edge,conflict.cell,request_id)
        self._waits[waiter]=(edge,conflict.cell,request_id)
        if changed:
            self._last_report=None;self._schedule(waiter,edge)
        return edge
    def _invalidate(self,waiter):
        if self._runner is not None and waiter in self._timer_versions:
            version=self._timer_versions[waiter]+1;self._timer_versions[waiter]=version
            self._runner.engine.set_version('deadlock-wait:'+waiter,version)
    def _schedule(self,waiter,edge):
        if self._runner is None:return
        key='deadlock-wait:'+waiter
        if waiter not in self._timer_versions and key in self._runner.engine.versions:
            raise ValueError('deadlock timer namespace already in use')
        version=self._timer_versions.get(waiter,0)+1;self._timer_versions[waiter]=version
        self._runner.engine.set_version(key,version)
        when=max(self.table.now,edge.since+self.threshold)
        def check(world,at,shared):
            active=self.edges();cycles=find_cycles(active,now=at,threshold=self.threshold)
            signature=(cycles,active)
            if cycles and signature!=self._last_report:
                self._last_report=signature;self._callback(world,at,shared,cycles)
        self._runner.schedule_action(when,20,check,entity=key,version=version)
    def bind_runner(self,runner,callback):
        from gridfleet.shared_execution import SharedExecution
        if (self._runner is not None or not isinstance(runner,SharedExecution) or runner.clock.table is not self.table
                or runner.engine.status not in ('CREATED','RUNNING','PAUSED') or not callable(callback)
                or getattr(runner,'_reservation_wait_tracker',None) is not None):
            raise ValueError('invalid shared runner or wait tracker binding')
        if runner.engine.time!=self.table.now or runner.clock.flow.time!=self.table.now:
            raise ValueError('shared runner and reservation clocks differ')
        self.edges()
        for waiter in self._waits:
            key='deadlock-wait:'+waiter
            if key in runner.clock.meters or key in runner.engine.versions:raise ValueError('deadlock timer namespace already in use')
        self._runner=runner;self._callback=callback;runner._reservation_wait_tracker=self
        runner.add_batch_finalizer(lambda world,at,shared:self.edges())
        for waiter,(edge,_,_) in tuple(self._waits.items()):self._schedule(waiter,edge)
    def clear(self,waiter):
        if self._waits.pop(waiter,None) is not None:self._invalidate(waiter);self._last_report=None
    def edges(self):
        for waiter,(edge,_,_) in tuple(self._waits.items()):
            if not current_reservation_edges((edge,),self.table):
                del self._waits[waiter];self._invalidate(waiter);self._last_report=None
        return tuple(self._waits[r][0] for r in sorted(self._waits))
    def cycles(self):
        return find_cycles(self.edges(),now=self.table.now,threshold=self.threshold)
