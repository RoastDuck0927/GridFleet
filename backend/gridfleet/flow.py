"""Single-writer cargo and port transitions; motion and traffic are external.

These operations only change business state after their caller has established
physical safety. They do not themselves schedule a robot or reserve a trajectory.
"""
from collections import deque
from dataclasses import dataclass
from math import isfinite
from functools import wraps

from gridfleet.map import WarehouseMap
from gridfleet.storage import Stock, ValidationResult, DynamicWeights
from gridfleet.workload import Workload


def _checked(operation):
    @wraps(operation)
    def run(self, *args, **kwargs):
        self.validate()
        result=operation(self, *args, **kwargs)
        self.validate()
        return result
    return run

@dataclass
class CargoRecord:
    cargo_id: str
    arrival_time: float | None
    inbound_port: str | None
    release_time: float
    outbound_port: str
    state: str
    cell: tuple[int, int] | None = None
    robot: str | None = None
    reserved_cell: tuple[int, int] | None = None
    pending_robot: str | None = None
    pending_until: float | None = None
    pending_plan_version: int | None = None
    pending_inbound_robot: str | None = None
    pending_inbound_until: float | None = None
    pending_inbound_version: int | None = None
    claimed_inbound_robot: str | None = None
    claimed_inbound_version: int | None = None
    claimed_inbound_direct: bool = False
    claimed_outbound_robot: str | None = None
    claimed_outbound_version: int | None = None
    pending_outbound_robot: str | None = None
    pending_outbound_until: float | None = None
    pending_outbound_version: int | None = None
    pending_delivery_until: float | None = None
    pending_delivery_version: int | None = None
    pending_drop_until: float | None = None
    pending_drop_version: int | None = None
    stored_at: float | None = None
    outbound_started: float | None = None
    departed_time: float | None = None
    reason: str | None = None


class StorageDropBlocked(ValueError):
    """A storage target is blocked by a failed safety revalidation."""


class CargoFlow:
    def __init__(self, warehouse_map: WarehouseMap, workload: Workload, initial: tuple[Stock, ...],
                 verification: ValidationResult, *, outbound_processing_time: float = 2.0,
                 inbound_queue_capacity: int | dict[str, int | None] | None = None,
                 storage_weights: DynamicWeights = DynamicWeights(), storage_candidate_batch: int = 20,
                 validator_max_states: int = 10000, future_inbound_demand: dict[str,float] | None = None):
        warehouse_map.validate()
        if isinstance(outbound_processing_time, bool) or not isinstance(outbound_processing_time, (int,float)) or not isfinite(outbound_processing_time) or outbound_processing_time < 0:
            raise ValueError('invalid outbound processing time')
        if not isinstance(inbound_queue_capacity,dict) and inbound_queue_capacity is not None and (type(inbound_queue_capacity) is not int or inbound_queue_capacity<0):
            raise ValueError('invalid inbound queue capacity')
        if not isinstance(storage_weights,DynamicWeights) or type(storage_candidate_batch) is not int or storage_candidate_batch<=0 or type(validator_max_states) is not int or validator_max_states<=0:
            raise ValueError('invalid storage planning configuration')
        # Do not trust a caller-supplied success flag alone; reproduce validation.
        from gridfleet.storage import validate_temporal
        checked = validate_temporal(warehouse_map, initial,max_states=validator_max_states)
        if not verification.valid or not checked.valid:
            raise ValueError('initial layout is not validated')
        in_map = {i.cargo_id:i for i in workload.inbound}
        out_map = {o.cargo_id:o for o in workload.outbound}
        initial_map = {s.cargo_id:s for s in initial}
        if len(in_map) != len(workload.inbound) or len(out_map) != len(workload.outbound) or len(initial_map) != len(initial):
            raise ValueError('duplicate cargo IDs')
        if len(set(workload.initial)) != len(workload.initial) or set(workload.initial) != set(initial_map) or set(in_map) & set(initial_map) or set(out_map) != set(in_map) | set(initial_map):
            raise ValueError('workload and initial layout cargo IDs disagree')
        facilities = {f.id:f.type for f in warehouse_map.facilities}
        for item in workload.inbound:
            if not isinstance(item.cargo_id,str) or not item.cargo_id or facilities.get(item.inbound_port) != 'INBOUND' or isinstance(item.arrival_time,bool) or not isinstance(item.arrival_time,(int,float)) or not isfinite(item.arrival_time) or item.arrival_time < 0:
                raise ValueError('invalid inbound order')
        for item in workload.outbound:
            if not isinstance(item.cargo_id,str) or not item.cargo_id or facilities.get(item.outbound_port) != 'OUTBOUND' or isinstance(item.release_time,bool) or not isinstance(item.release_time,(int,float)) or not isfinite(item.release_time) or item.release_time < 0:
                raise ValueError('invalid outbound order')
        for cid, stock in initial_map.items():
            order = out_map[cid]
            if stock.release_time != order.release_time or stock.outbound_port != order.outbound_port:
                raise ValueError('initial layout does not match outbound plan')
        self.map = warehouse_map
        self.processing_time = outbound_processing_time
        self.storage_weights=storage_weights;self.storage_candidate_batch=storage_candidate_batch
        self.validator_max_states=validator_max_states
        self.future_inbound_demand=None if future_inbound_demand is None else dict(future_inbound_demand)
        self._allocation_cache=None
        self.time = 0.0
        self.records = {}
        self.queues = {f.id:deque() for f in warehouse_map.facilities if f.type == 'INBOUND'}
        if isinstance(inbound_queue_capacity,dict):
            if not set(inbound_queue_capacity)<=set(self.queues) or any(v is not None and (type(v) is not int or v<0) for v in inbound_queue_capacity.values()):
                raise ValueError('invalid per-port queue capacity')
            self.queue_capacities={port:inbound_queue_capacity.get(port) for port in self.queues}
        else:
            self.queue_capacities={port:inbound_queue_capacity for port in self.queues}
        self.inbound_active = {p:None for p in self.queues}
        self.outbound_active = {f.id:None for f in warehouse_map.facilities if f.type == 'OUTBOUND'}
        self.inventory = {}
        self.reservations = {}
        self.carriers = {}
        self.busy_robots = {}
        self.outbound_claims = {}
        self.inbound_claims = {}
        self.charging_requests = {}
        self.charging_grants = {}
        self.charging_grant_versions = {}
        self.charging_robots = {}
        for cid, order in out_map.items():
            incoming = in_map.get(cid)
            stock = initial_map.get(cid)
            self.records[cid] = CargoRecord(cid, incoming.arrival_time if incoming else None,
                incoming.inbound_port if incoming else None, order.release_time, order.outbound_port,
                'STORED' if stock else 'NOT_ARRIVED', cell=stock.cell if stock else None)
            if stock:
                self.inventory[stock.cell] = cid

    def validate(self):
        """Check cargo conservation and consistency of every indexed resource."""
        states={'NOT_ARRIVED','EXTERNAL_QUEUE','AT_INBOUND','CARRIED_INBOUND',
                'STORED','CARRIED_OUTBOUND','AT_OUTBOUND','DEPARTED','REJECTED'}
        expected_inventory={}; expected_reservations={}; expected_carriers={}; expected_busy={}; expected_claims={}; expected_inbound_claims={}
        expected_inbound={key:None for key in self.inbound_active}
        expected_outbound={key:None for key in self.outbound_active}
        pending_delivery_ports=set()
        queued=[]
        for port,queue in self.queues.items():
            for cid in queue:
                item=self.records.get(cid)
                if item is None or item.state!='EXTERNAL_QUEUE' or item.inbound_port!=port:
                    raise ValueError('queue and cargo state disagree')
                queued.append(cid)
        queued_ids=set(queued)
        if len(queued)!=len(queued_ids):raise ValueError('cargo appears multiple times in queues')
        for cid,item in self.records.items():
            if item.cargo_id!=cid or item.state not in states:raise ValueError('invalid cargo record')
            if (item.state=='EXTERNAL_QUEUE') != (cid in queued_ids):raise ValueError('cargo missing from queue')
            if item.state=='AT_INBOUND':
                if item.inbound_port not in expected_inbound or expected_inbound[item.inbound_port] is not None:
                    raise ValueError('inbound resource duplicated')
                expected_inbound[item.inbound_port]=cid
            if item.state=='AT_OUTBOUND':
                if item.outbound_port not in expected_outbound or expected_outbound[item.outbound_port] is not None:
                    raise ValueError('outbound resource duplicated')
                if item.outbound_started is None or item.outbound_started<item.release_time:
                    raise ValueError('invalid outbound release')
                expected_outbound[item.outbound_port]=cid
            if item.state=='STORED':
                if item.cell is None or item.cell in expected_inventory:raise ValueError('duplicate or missing stock cell')
                r,c=item.cell
                if not (0<=r<self.map.rows and 0<=c<self.map.cols) or self.map.grid[r][c]!='S':raise ValueError('illegal stock cell')
                expected_inventory[item.cell]=cid
            elif item.cell is not None:raise ValueError('non-stored cargo has a stock cell')
            if item.state in ('CARRIED_INBOUND','CARRIED_OUTBOUND'):
                if not item.robot or item.robot in expected_carriers:raise ValueError('duplicate or missing carrier')
                expected_carriers[item.robot]=cid
            elif item.robot is not None:raise ValueError('non-carried cargo has a carrier')
            if item.reserved_cell is not None:
                if item.state not in ('AT_INBOUND','CARRIED_INBOUND') or item.reserved_cell in expected_reservations:
                    raise ValueError('invalid storage reservation')
                r,c=item.reserved_cell
                if not (0<=r<self.map.rows and 0<=c<self.map.cols) or self.map.grid[r][c]!='S':raise ValueError('illegal reservation cell')
                expected_reservations[item.reserved_cell]=cid
            pending=(item.pending_robot,item.pending_until,item.pending_plan_version)
            if (pending[0] is not None or pending[1] is not None or pending[2] is not None):
                if item.state!='AT_INBOUND' or (pending[0] is None or pending[1] is None or pending[2] is None) or item.reserved_cell is not None:
                    raise ValueError('invalid pending cross-dock lift')
                if item.pending_robot in expected_busy or item.pending_robot in expected_carriers:
                    raise ValueError('robot has conflicting operation')
                expected_busy[item.pending_robot]=cid
            inbound_pending=(item.pending_inbound_robot,item.pending_inbound_until,item.pending_inbound_version)
            if (inbound_pending[0] is not None or inbound_pending[1] is not None or inbound_pending[2] is not None):
                if item.state!='AT_INBOUND' or item.reserved_cell is None or (inbound_pending[0] is None or inbound_pending[1] is None or inbound_pending[2] is None):
                    raise ValueError('invalid pending inbound lift')
                if item.pending_inbound_robot in expected_busy or item.pending_inbound_robot in expected_carriers:
                    raise ValueError('robot has conflicting operation')
                expected_busy[item.pending_inbound_robot]=cid
            inbound_claim=(item.claimed_inbound_robot,item.claimed_inbound_version)
            if (inbound_claim[0] is not None or inbound_claim[1] is not None):
                if (item.state!="AT_INBOUND" or type(item.claimed_inbound_direct) is not bool
                        or (item.claimed_inbound_direct and self.time<item.release_time)
                        or (not item.claimed_inbound_direct and item.reserved_cell is None) or (inbound_claim[0] is None or inbound_claim[1] is None)
                        or not isinstance(item.claimed_inbound_robot,str) or not item.claimed_inbound_robot
                        or type(item.claimed_inbound_version) is not int or item.claimed_inbound_version<=0
                        or item.claimed_inbound_robot in expected_inbound_claims or item.pending_robot is not None or item.pending_inbound_robot is not None):
                    raise ValueError("invalid inbound cargo claim")
                expected_inbound_claims[item.claimed_inbound_robot]=cid
            elif item.claimed_inbound_direct:
                raise ValueError("direct inbound mode requires an active claim")
            claim=(item.claimed_outbound_robot,item.claimed_outbound_version)
            if (claim[0] is not None or claim[1] is not None):
                if item.state!='STORED' or (claim[0] is None or claim[1] is None) or item.claimed_outbound_robot in expected_claims:
                    raise ValueError('invalid outbound cargo claim')
                expected_claims[item.claimed_outbound_robot]=cid
            outbound_pending=(item.pending_outbound_robot,item.pending_outbound_until,item.pending_outbound_version)
            if (outbound_pending[0] is not None or outbound_pending[1] is not None or outbound_pending[2] is not None):
                if item.state!='STORED' or (outbound_pending[0] is None or outbound_pending[1] is None or outbound_pending[2] is None):
                    raise ValueError('invalid pending outbound lift')
                if item.pending_outbound_robot in expected_busy or item.pending_outbound_robot in expected_carriers:
                    raise ValueError('robot has conflicting operation')
                expected_busy[item.pending_outbound_robot]=cid
            delivery_pending=(item.pending_delivery_until,item.pending_delivery_version)
            if (delivery_pending[0] is not None or delivery_pending[1] is not None):
                if item.state!='CARRIED_OUTBOUND' or (delivery_pending[0] is None or delivery_pending[1] is None) or item.outbound_port in pending_delivery_ports or self.outbound_active[item.outbound_port] is not None:
                    raise ValueError('invalid pending outbound delivery')
                pending_delivery_ports.add(item.outbound_port)
            drop_pending=(item.pending_drop_until,item.pending_drop_version)
            if (drop_pending[0] is not None or drop_pending[1] is not None) and (item.state!='CARRIED_INBOUND' or (drop_pending[0] is None or drop_pending[1] is None)):
                raise ValueError('invalid pending storage drop')
            if item.state=='CARRIED_INBOUND' and item.reserved_cell is None:
                raise ValueError('inbound cargo lost its reservation')
            if item.stored_at is not None and (item.arrival_time is None or item.stored_at<item.arrival_time or item.stored_at>self.time):
                raise ValueError('invalid storage completion time')
            if item.state=='DEPARTED' and (item.departed_time is None or item.departed_time<item.release_time):
                raise ValueError('invalid departure time')
        if expected_inventory.keys() & expected_reservations.keys():raise ValueError('stock and reservation overlap')
        chargers={f.id for f in self.map.facilities if f.type=='CHARGING'}
        if any(not isinstance(robot,str) or not robot or station not in chargers for robot,station in self.charging_robots.items()) or len(set(self.charging_robots.values()))!=len(self.charging_robots):
            raise ValueError('invalid or duplicate charging occupancy')
        if any(not isinstance(robot,str) or not robot or station not in chargers for robot,station in self.charging_requests.items()):
            raise ValueError('invalid charging request')
        if set(self.charging_grant_versions)!=set(self.charging_grants) or any(type(v) is not int or v<=0 for v in self.charging_grant_versions.values()) or any(station not in chargers or self.charging_requests.get(robot)!=station for station,robot in self.charging_grants.items()) or len(set(self.charging_grants.values()))!=len(self.charging_grants) or set(self.charging_grants)&set(self.charging_robots.values()):
            raise ValueError('invalid charging approach grant')
        if set(self.charging_requests)&(set(expected_busy)|set(expected_carriers)|set(expected_claims)|set(expected_inbound_claims)|set(self.charging_robots)):
            raise ValueError('charging requester has conflicting ownership')
        if set(self.charging_robots)&(set(expected_busy)|set(expected_carriers)|set(expected_claims)|set(expected_inbound_claims)):
            raise ValueError('charging robot cannot carry cargo or perform lift')
        if (expected_inventory!=self.inventory or expected_reservations!=self.reservations or expected_carriers!=self.carriers or
                expected_inbound!=self.inbound_active or expected_outbound!=self.outbound_active or expected_busy!=self.busy_robots or
                expected_claims!=self.outbound_claims or expected_inbound_claims!=self.inbound_claims or
                set(expected_inbound_claims)&(set(expected_busy)|set(expected_carriers)|set(expected_claims)) or
                set(expected_claims)&(set(expected_busy)|set(expected_carriers)) or
                set(expected_busy)&set(expected_carriers)):
            raise ValueError('cargo indexes disagree with records')

    def _time(self, at: float):
        if isinstance(at,bool) or not isinstance(at,(int,float)) or not isfinite(at) or at < self.time:
            raise ValueError('time must be finite and monotonic')

    @_checked
    def advance_to(self, at: float):
        """Advance at an engine-controlled event boundary; no events are invented."""
        self._time(at);self.time=at

    @_checked
    def arrive(self, cargo_id: str, at: float):
        self._time(at); cargo = self.records[cargo_id]
        if cargo.state != 'NOT_ARRIVED' or at < cargo.arrival_time:
            raise ValueError('cargo is not eligible to arrive')
        queue=self.queues[cargo.inbound_port];capacity=self.queue_capacities[cargo.inbound_port]
        if capacity == 0 and self.inbound_active[cargo.inbound_port] is None and not queue:
            cargo.state='AT_INBOUND'; self.inbound_active[cargo.inbound_port]=cargo_id
        elif capacity is not None and len(queue)>=capacity:
            cargo.state='REJECTED'; cargo.reason='inbound queue capacity exceeded'
        else:
            cargo.state='EXTERNAL_QUEUE'; queue.append(cargo_id)
        self.time = at

    @_checked
    def admit(self, port: str, at: float) -> str:
        self._time(at)
        if port not in self.queues or self.inbound_active[port] is not None or not self.queues[port]:
            raise ValueError('inbound port unavailable or queue empty')
        cid = self.queues[port].popleft(); self.inbound_active[port] = cid
        self.records[cid].state = 'AT_INBOUND'; self.time = at
        return cid

    def _allocation(self, cargo: CargoRecord):
        from gridfleet.storage import InitialCargo, ProtectedInbound, allocate_storage
        # Until the traffic layer can account for a carried outbound pallet's
        # complete trajectory, it cannot be treated as already clear.
        if any(item.state in ('CARRIED_OUTBOUND', 'AT_OUTBOUND') or item.pending_robot is not None or item.pending_outbound_robot is not None for item in self.records.values()):
            raise ValueError('outbound occupancy is unresolved; retry when traffic is known')
        projected = []
        protected = []
        for item in self.records.values():
            cell = item.cell if item.state == 'STORED' else item.reserved_cell
            if cell is not None:
                projected.append(Stock(item.cargo_id, cell, item.release_time, item.outbound_port))
            if item.reserved_cell is not None:
                protected.append(ProtectedInbound(item.cargo_id, item.inbound_port, item.reserved_cell))
        item=InitialCargo(cargo.cargo_id,cargo.release_time,cargo.outbound_port)
        demand=None if self.future_inbound_demand is None else tuple(sorted(self.future_inbound_demand.items()))
        key=(self.map,item,cargo.inbound_port,tuple(projected),tuple(protected),self.storage_candidate_batch,
             self.validator_max_states,self.storage_weights,demand)
        if self._allocation_cache is not None and key in self._allocation_cache:
            self._allocation_cache.move_to_end(key)
            return self._allocation_cache[key]
        result=allocate_storage(self.map,item,cargo.inbound_port,tuple(projected),protected_inbounds=tuple(protected),
                                batch_size=self.storage_candidate_batch,max_validator_states=self.validator_max_states,
                                weights=self.storage_weights,future_inbound_demand=self.future_inbound_demand)
        if self._allocation_cache is not None:
            self._allocation_cache[key]=result
            if len(self._allocation_cache)>16:self._allocation_cache.popitem(last=False)
        return result

    def allocation_batch(self, cache=None):
        """Reuse identical optimizer inputs only within one synchronous preflight."""
        from contextlib import contextmanager
        from collections import OrderedDict
        if cache is not None and not isinstance(cache,OrderedDict):raise ValueError("invalid preflight cache")
        @contextmanager
        def batch():
            if self._allocation_cache is not None:raise ValueError("nested allocation batch")
            self._allocation_cache=OrderedDict() if cache is None else cache
            try:yield
            finally:self._allocation_cache=None
        return batch()

    @_checked
    def reserve(self, cargo_id: str, at: float):
        self._time(at); cargo = self.records[cargo_id]
        if cargo.state != 'AT_INBOUND' or cargo.reserved_cell is not None or cargo.pending_robot is not None:
            raise ValueError('cargo is not available for reservation')
        result = self._allocation(cargo)
        if result.cell is None:
            raise ValueError('reservation not committed: ' + result.reason)
        self.reservations[result.cell] = cargo_id; cargo.reserved_cell = result.cell; self.time = at
        return result

    @_checked
    def reject_if_no_storage(self, cargo_id: str, at: float):
        self._time(at); cargo = self.records[cargo_id]
        if cargo.state != 'AT_INBOUND' or cargo.reserved_cell is not None or cargo.pending_robot is not None:
            raise ValueError('only an unreserved inbound head may be rejected')
        if at >= cargo.release_time:
            raise ValueError('released cargo must first be considered for cross-docking')
        result = self._allocation(cargo)
        if result.cell is not None:
            raise ValueError('a validated storage candidate exists')
        if not result.reason.startswith('no candidate passed'):
            raise ValueError('cannot reject on validation failure or search limit: ' + result.reason)
        self.inbound_active[cargo.inbound_port] = None
        cargo.state = 'REJECTED'; cargo.reason = result.reason; self.time = at
        return result

    @_checked
    def lift_inbound(self, cargo_id: str, robot: str, at: float, *, cross_dock: bool = False):
        self._time(at); cargo = self.records[cargo_id]
        if cargo.state != 'AT_INBOUND' or cargo.pending_robot is not None or cargo.pending_inbound_robot is not None or cargo.claimed_inbound_robot is not None or not isinstance(robot,str) or not robot or robot in self.carriers or robot in self.busy_robots or robot in self.charging_robots or robot in self.outbound_claims or robot in self.inbound_claims or robot in self.charging_requests:
            raise ValueError('cargo or robot unavailable')
        if cross_dock and at < cargo.release_time:
            raise ValueError('cross-dock before release')
        if not cross_dock and cargo.reserved_cell is None:
            raise ValueError('storage reservation required')
        if cross_dock and cargo.reserved_cell is not None:
            raise ValueError('conversion requires a committed safe outbound plan; retain existing reservation')
        self.inbound_active[cargo.inbound_port] = None
        cargo.state = 'CARRIED_OUTBOUND' if cross_dock else 'CARRIED_INBOUND'
        cargo.robot = robot; self.carriers[robot] = cargo_id; self.time = at

    @_checked
    def begin_reserved_crossdock_lift(self, cargo_id, robot, at, *, trajectory, table, battery, config,
                                      to_charger_wh, waiting_wh, charger_reachable, allow_unreserved=False):
        """Reserve a released cargo's outbound plan before its atomic lift."""
        from gridfleet.config import ScenarioConfig
        from gridfleet.energy import Battery,energy_for
        from gridfleet.motion import Trajectory,validate_kinematics
        from gridfleet.reservations import ReservationTable
        self._time(at);cargo=self.records[cargo_id]
        if type(allow_unreserved) is not bool or cargo.state!='AT_INBOUND' or cargo.pending_robot is not None or cargo.pending_inbound_robot is not None or cargo.claimed_inbound_robot is not None or (cargo.reserved_cell is None and not allow_unreserved) or at<cargo.release_time:
            raise ValueError('cargo is not eligible for reserved cross-docking')
        if not isinstance(robot,str) or not robot or robot in self.carriers or robot in self.busy_robots or robot in self.charging_robots or robot in self.outbound_claims or robot in self.inbound_claims or robot in self.charging_requests:
            raise ValueError('robot is unavailable')
        if self.outbound_active[cargo.outbound_port] is not None:
            raise ValueError('outbound port is occupied')
        if not isinstance(trajectory,Trajectory) or not isinstance(table,ReservationTable) or not isinstance(battery,Battery) or not isinstance(config,ScenarioConfig):
            raise ValueError('invalid planning objects')
        if table.warehouse_map!=self.map or table.time_buffer<config.time_safety_buffer or battery.capacity_wh!=config.battery_capacity_wh or table.now!=at or table.half_row<config.robot_length/2+config.safety_margin or table.half_col<config.robot_width/2+config.safety_margin:
            raise ValueError('planning components or logical clock do not match scenario')
        source=next(f for f in self.map.facilities if f.id==cargo.inbound_port)
        outlet=next(f for f in self.map.facilities if f.id==cargo.outbound_port)
        size=self.map.cell_size_meters
        origin=((source.row+.5)*size,(source.col+.5)*size);goal=((outlet.row+.5)*size,(outlet.col+.5)*size)
        lift_end=at+config.lift_time
        if trajectory.start_time!=at or trajectory.initial!=origin or trajectory.position_at(trajectory.end_time)!=goal or not trajectory.segments or trajectory.segments[0].start_time<lift_end:
            raise ValueError('trajectory must hold at inbound during lift and end at outbound')
        validate_kinematics(trajectory,config)
        travel_wh=energy_for(max(config.loaded_power,config.idle_power),trajectory.end_time-at)
        operations_wh=energy_for(config.lift_drop_power,config.lift_time+config.drop_time)
        if not battery.can_accept(travel_wh+operations_wh,to_charger_wh,waiting_wh,config.energy_reserve,charger_reachable=charger_reachable):
            raise ValueError('energy budget does not permit cross-docking')
        blocked=set(self.inventory)|{cell for cell,owner in self.reservations.items() if owner!=cargo_id}
        allowed={(source.row,source.col),(outlet.row,outlet.col)}
        blocked.update((r,c) for r,row in enumerate(self.map.grid) for c,kind in enumerate(row)
                       if kind=='X' or (kind in 'IOC' and (r,c) not in allowed))
        half_row=max(config.robot_length,config.pallet_length)/2+config.safety_margin
        half_col=max(config.robot_width,config.pallet_width)/2+config.safety_margin
        plan=table.replace_at_stop(robot,trajectory,at,blocked_cells=blocked,half_row=half_row,half_col=half_col,locked_until=lift_end)
        if cargo.reserved_cell is not None:
            del self.reservations[cargo.reserved_cell];cargo.reserved_cell=None
        cargo.pending_robot=robot;cargo.pending_until=lift_end;cargo.pending_plan_version=plan.version
        self.busy_robots[robot]=cargo_id;self.time=at
        return plan

    @_checked
    def complete_reserved_crossdock_lift(self, cargo_id, at, *, table):
        from gridfleet.reservations import ReservationTable
        self._time(at);cargo=self.records[cargo_id]
        if not isinstance(table,ReservationTable) or cargo.state!='AT_INBOUND' or cargo.pending_robot is None or at!=cargo.pending_until or table.now!=at:
            raise ValueError('atomic lift is not ready to complete')
        robot=cargo.pending_robot;plan=table.get(robot)
        if plan is None or plan.version!=cargo.pending_plan_version:
            raise ValueError('committed outbound trajectory changed during lift')
        del self.busy_robots[robot];self.inbound_active[cargo.inbound_port]=None
        cargo.pending_robot=None;cargo.pending_until=None;cargo.pending_plan_version=None
        cargo.state='CARRIED_OUTBOUND';cargo.robot=robot;self.carriers[robot]=cargo_id;self.time=at

    @_checked
    def convert_carried_to_crossdock(self, cargo_id, at, *, trajectory, table, battery, config,
                                     to_charger_wh, waiting_wh, charger_reachable):
        """Replace a carried-inbound plan only after safe-stop reservation succeeds.

        Caller supplies a conservative post-delivery charging/waiting budget;
        this method calculates loaded travel energy from the real trajectory.
        """
        from gridfleet.energy import Battery, energy_for
        from gridfleet.motion import Trajectory, validate_kinematics
        from gridfleet.reservations import ReservationTable
        from gridfleet.config import ScenarioConfig
        self._time(at); cargo=self.records[cargo_id]
        if cargo.state != 'CARRIED_INBOUND' or cargo.pending_drop_until is not None or at < cargo.release_time or cargo.robot is None:
            raise ValueError('carried cargo is not eligible for cross-docking')
        if self.carriers.get(cargo.robot) != cargo_id or self.reservations.get(cargo.reserved_cell) != cargo_id:
            raise ValueError('cargo ownership or storage reservation inconsistent')
        if self.outbound_active[cargo.outbound_port] is not None:
            raise ValueError('outbound port is currently occupied')
        if not isinstance(trajectory,Trajectory) or not isinstance(table,ReservationTable) or not isinstance(battery,Battery) or not isinstance(config,ScenarioConfig):
            raise ValueError('invalid planning objects')
        if table.warehouse_map!=self.map or table.time_buffer < config.time_safety_buffer or table.now!=at or table.half_row<config.robot_length/2+config.safety_margin or table.half_col<config.robot_width/2+config.safety_margin:
            raise ValueError('reservation table does not match map, safety buffer or logical clock')
        if battery.capacity_wh != config.battery_capacity_wh:
            raise ValueError('battery capacity does not match robot configuration')
        validate_kinematics(trajectory,config)
        outlet=next(f for f in self.map.facilities if f.id == cargo.outbound_port)
        target=((outlet.row+.5)*self.map.cell_size_meters,(outlet.col+.5)*self.map.cell_size_meters)
        if trajectory.start_time != at or trajectory.position_at(trajectory.end_time) != target:
            raise ValueError('trajectory must start now and end at the correct outbound port')
        loaded_wh=energy_for(max(config.loaded_power,config.idle_power),trajectory.end_time-at)
        drop_wh=energy_for(config.lift_drop_power,config.drop_time)
        if not battery.can_accept(loaded_wh+drop_wh,to_charger_wh,waiting_wh,config.energy_reserve,charger_reachable=charger_reachable):
            raise ValueError('energy budget does not permit cross-docking')
        allowed={(outlet.row,outlet.col)}
        # The initial endpoint may be an inbound handoff but no other facility
        # may be traversed. Continuous envelope conflicts remain conservative.
        for f in self.map.facilities:
            center=((f.row+.5)*self.map.cell_size_meters,(f.col+.5)*self.map.cell_size_meters)
            if f.type == 'INBOUND' and center == trajectory.initial:
                allowed.add((f.row,f.col))
        blocked=set(self.inventory)
        blocked.update(cell for cell,owner in self.reservations.items() if owner != cargo_id)
        blocked.update((r,c) for r,row in enumerate(self.map.grid) for c,kind in enumerate(row)
                       if kind=='X' or (kind in 'IOC' and (r,c) not in allowed))
        half_row=max(config.robot_length,config.pallet_length)/2+config.safety_margin
        half_col=max(config.robot_width,config.pallet_width)/2+config.safety_margin
        plan=table.replace_at_stop(cargo.robot,trajectory,at,blocked_cells=blocked,
                                   half_row=half_row,half_col=half_col)
        del self.reservations[cargo.reserved_cell]
        cargo.reserved_cell=None; cargo.state='CARRIED_OUTBOUND'; self.time=at
        return plan

    @_checked
    def store(self, cargo_id: str, at: float):
        self._time(at); cargo = self.records[cargo_id]
        cell = cargo.reserved_cell
        if cargo.state != 'CARRIED_INBOUND' or cargo.pending_drop_until is not None or cell is None or self.reservations.get(cell) != cargo_id or cell in self.inventory:
            raise ValueError('cargo has no valid destination reservation')
        if any(item.state in ('CARRIED_OUTBOUND', 'AT_OUTBOUND') or item.pending_robot is not None or item.pending_outbound_robot is not None for item in self.records.values()):
            raise ValueError('outbound occupancy is unresolved; retry when traffic is known')
        from gridfleet.storage import _path, validate_temporal
        projected = []
        for item in self.records.values():
            dest = item.cell if item.state == 'STORED' else item.reserved_cell
            if dest is not None:
                projected.append(Stock(item.cargo_id, dest, item.release_time, item.outbound_port))
        checked = validate_temporal(self.map, tuple(projected),max_states=self.validator_max_states)
        if not checked.valid:
            raise StorageDropBlocked('unload revalidation failed: ' + checked.reason)
        occupied = {item.cell for item in projected}
        for item in self.records.values():
            if item.reserved_cell is not None and item.cargo_id != cargo_id:
                source = next(f for f in self.map.facilities if f.id == item.inbound_port)
                if _path(self.map, (source.row, source.col), item.reserved_cell, occupied - {item.reserved_cell}) is None:
                    raise StorageDropBlocked('unload would block a pending inbound path')
        del self.reservations[cell]; del self.carriers[cargo.robot]
        cargo.robot = None; cargo.reserved_cell = None; cargo.cell = cell
        cargo.state = 'STORED'; cargo.stored_at = at; self.inventory[cell] = cargo_id; self.time = at

    def ready_outbound(self, at: float):
        """Return released, statically reachable cargo and real paths.

        In-flight outbound cargo is conservatively treated as unresolved until
        its traffic and physical clearance are integrated by the simulator.
        """
        from gridfleet.storage import _path
        self.validate();self._time(at)
        if at!=self.time:raise ValueError('readiness must use current logical time')
        if any(item.state in ('CARRIED_OUTBOUND','AT_OUTBOUND') or item.pending_robot is not None or item.pending_outbound_robot is not None for item in self.records.values()):
            return ()
        result=[]
        for item in sorted(self.records.values(),key=lambda c:(c.release_time,c.cargo_id)):
            if item.state!='STORED' or item.pending_outbound_robot is not None or item.claimed_outbound_robot is not None or at<item.release_time:continue
            outlet=next(f for f in self.map.facilities if f.id==item.outbound_port)
            path=_path(self.map,item.cell,(outlet.row,outlet.col),set(self.inventory)-{item.cell})
            if path is not None:result.append((item.cargo_id,path))
        return tuple(result)

    @_checked
    def lift_outbound(self, cargo_id: str, robot: str, at: float):
        self._time(at); cargo = self.records[cargo_id]
        if cargo.state != 'STORED' or cargo.pending_outbound_robot is not None or cargo.claimed_outbound_robot is not None or at < cargo.release_time or not isinstance(robot,str) or not robot or robot in self.carriers or robot in self.busy_robots or robot in self.charging_robots or robot in self.outbound_claims or robot in self.inbound_claims or robot in self.charging_requests:
            raise ValueError('outbound cargo or robot not eligible')
        if self.inventory.get(cargo.cell) != cargo_id:
            raise ValueError('inventory inconsistent')
        from gridfleet.storage import _path
        outlet = next(f for f in self.map.facilities if f.id == cargo.outbound_port)
        if _path(self.map, cargo.cell, (outlet.row, outlet.col), set(self.inventory) - {cargo.cell}) is None:
            raise ValueError('stored cargo is spatially blocked')
        del self.inventory[cargo.cell]; cargo.cell = None; cargo.robot = robot
        cargo.state = 'CARRIED_OUTBOUND'; self.carriers[robot] = cargo_id; self.time = at

    @_checked
    def deliver(self, cargo_id: str, at: float):
        self._time(at); cargo = self.records[cargo_id]
        if cargo.state != 'CARRIED_OUTBOUND' or at < cargo.release_time or self.outbound_active[cargo.outbound_port] is not None or any(item.pending_delivery_until is not None and item.outbound_port==cargo.outbound_port for item in self.records.values()):
            raise ValueError('outbound port or cargo not eligible')
        del self.carriers[cargo.robot]; cargo.robot = None; cargo.state = 'AT_OUTBOUND'
        cargo.outbound_started = at; self.outbound_active[cargo.outbound_port] = cargo_id; self.time = at

    @_checked
    def depart(self, cargo_id: str, at: float):
        self._time(at); cargo = self.records[cargo_id]
        if cargo.state != 'AT_OUTBOUND' or at < cargo.outbound_started + self.processing_time:
            raise ValueError('outbound processing not complete')
        self.outbound_active[cargo.outbound_port] = None; cargo.state = 'DEPARTED'
        cargo.departed_time = at; self.time = at
