"""Scenario initialization with optimized inventory and safe robot placement."""
from dataclasses import dataclass
import random
from gridfleet.energy import Battery,EnergyMeter
from gridfleet.flow import CargoFlow
from gridfleet.inventory_time import InventoryTimeline,PalletInterval
from gridfleet.motion import build_trajectory
from gridfleet.reservations import ReservationConflict,ReservationTable
from gridfleet.scenario import Scenario
from gridfleet.storage import InitialCargo,LayoutResult,PlanningError,optimize_initial,validate_temporal
from gridfleet.world_clock import WorldClock

@dataclass
class InitializedWorld:
    scenario: Scenario
    layout: LayoutResult
    flow: CargoFlow
    reservations: ReservationTable
    robot_positions: dict[str,tuple[int,int]]
    meters: dict[str,EnergyMeter]
    inventory_timeline: InventoryTimeline
    clock: WorldClock

    @property
    def batteries(self):
        return {robot:meter.battery for robot,meter in self.meters.items()}


def initialize(scenario: Scenario, *, progress=None) -> InitializedWorld:
    if not isinstance(scenario,Scenario):raise ValueError('invalid scenario')
    verified=Scenario.create(scenario.warehouse_map,scenario.workload,scenario.config,scenario.algorithms)
    if verified.content_hash!=scenario.content_hash:
        raise ValueError('scenario fingerprint does not match validated inputs')
    scenario=verified
    m,w,conf,alg=scenario.warehouse_map,scenario.workload,scenario.config,scenario.algorithms
    # These IDs and release plans are the complete, validated input set.
    orders={item.cargo_id:item for item in w.outbound}
    initial=tuple(InitialCargo(cid,orders[cid].release_time,orders[cid].outbound_port) for cid in w.initial)
    demand={f.id:0.0 for f in m.facilities if f.type=='INBOUND'}
    for order in w.inbound:demand[order.inbound_port]+=1
    layout=optimize_initial(m,initial,beam_width=alg.initial_beam_width,max_validator_states=alg.validator_max_states,
                            weights=alg.initial_weights,future_inbound_demand=demand,progress=progress)
    verification=validate_temporal(m,layout.stocks,max_states=alg.validator_max_states)
    if not verification.valid or len(layout.stocks)!=len(w.initial):
        raise PlanningError('complete initial layout failed independent temporal revalidation: '+verification.reason)
    flow=CargoFlow(m,w,layout.stocks,verification,outbound_processing_time=conf.outbound_processing_time,
                   inbound_queue_capacity=conf.queue_capacities(demand),storage_weights=alg.dynamic_weights,
                   storage_candidate_batch=conf.storage_candidate_batch,validator_max_states=alg.validator_max_states,
                   future_inbound_demand=demand)
    table=ReservationTable(m.rows,m.cols,cell_size=m.cell_size_meters,
       half_row=conf.robot_length/2+conf.safety_margin,half_col=conf.robot_width/2+conf.safety_margin,
       time_buffer=conf.time_safety_buffer,warehouse_map=m)
    blocked={(r,c) for r,row in enumerate(m.grid) for c,k in enumerate(row) if k in 'XIOC'}
    choices=[(r,c) for r,row in enumerate(m.grid) for c,k in enumerate(row) if k in 'SA']
    random.Random(conf.seed).shuffle(choices)
    positions={};meters={}
    for cell in choices:
        if len(positions)>=conf.robot_count:break
        robot=f'R-{len(positions)+1:04}'
        stationary=build_trajectory([cell],cell_size=m.cell_size_meters,acceleration=conf.acceleration,
             deceleration=conf.deceleration,max_speed=conf.max_speed)
        try:table.commit(robot,stationary,blocked_cells=blocked)
        except (ValueError,ReservationConflict):continue
        positions[robot]=cell
        battery=Battery(conf.battery_capacity_wh,conf.battery_capacity_wh*conf.initial_soc)
        meters[robot]=EnergyMeter(battery,conf,robot_id=robot)
    if len(positions)!=conf.robot_count:
        raise PlanningError('seeded robot placement could not find enough safe cells; not an infeasibility proof')
    flow.validate()
    timeline=InventoryTimeline(m)
    for stock in layout.stocks:timeline.add(PalletInterval(stock.cargo_id,stock.cell,0))
    clock=WorldClock(flow,table,meters,timeline)
    return InitializedWorld(scenario,layout,flow,table,positions,meters,timeline,clock)
