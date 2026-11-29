"""Restricted autonomous outbound runner for one optimized initial pallet."""
from gridfleet.charging import ChargingCoordinator
from gridfleet.dstar import for_task
from gridfleet.energy import ChargingStation,charge_required,energy_for
from gridfleet.initialize import InitializedWorld
from gridfleet.motion import Trajectory
from gridfleet.motion_execution import MotionExecution
from gridfleet.operation_execution import OperationExecution
from gridfleet.shared_execution import SharedExecution
from gridfleet.single_order_dispatch import SingleOrderDispatcher
from gridfleet.workload_events import WorkloadEvents
from gridfleet.world_transactions import WorldTransactions

class SingleInitialDispatcher(SingleOrderDispatcher):
    def __init__(self,initialized: InitializedWorld):
        if not isinstance(initialized,InitializedWorld):raise ValueError('optimized initialized world required')
        world=initialized.clock;work=initialized.scenario.workload
        if work.inbound or len(work.initial)!=1 or len(work.outbound)!=1 or len(world.meters)!=1 or work.outbound[0].cargo_id!=work.initial[0]:
            raise ValueError('initial runner requires one initial pallet, one robot, and no inbound orders')
        if len(initialized.layout.stocks)!=1 or initialized.layout.stocks[0].cargo_id!=work.initial[0]:
            raise ValueError('optimized initial layout mismatch')
        self.clock=world;self.robot=next(iter(world.meters));self.cargo_id=work.initial[0]
        meter=world.meters[self.robot];self.config=meter.config
        if world.flow.time!=0 or meter.state!='IDLE' or self.robot in world.flow.charging_robots or self.robot in world.flow.carriers:
            raise ValueError('fresh idle initialized world required')
        self.floors={self.robot:self.config.energy_reserve*self.config.battery_capacity_wh}
        pos=world.table.get(self.robot).trajectory.position_at(0);size=world.flow.map.cell_size_meters
        start=(int(pos[0]//size),int(pos[1]//size));self._charger(start,0)
        needs_charge=charge_required(meter.battery,self.config.charge_low)
        self.runner=SharedExecution(world,[],minimums=self.floors,continue_after_lift=True)
        self.workload_events=WorkloadEvents(self.runner,work);self.tx=WorldTransactions(world)
        stations={f.id:ChargingStation(f.id,self.config.charging_power,warehouse_map=world.flow.map) for f in world.flow.map.facilities if f.type=='CHARGING'}
        self.charging=ChargingCoordinator(world.flow,world.table,world.meters,stations)
        self.runner.add_after_batch(self._dispatch)
        self._charge_budget=None;self._charging_phase=None;self._station_id=None;self._exit_budget=None;self._charge_check=None
        self.charge_sessions=[];self._charge_started=None
        if needs_charge:self.runner.schedule_action(0,20,self._start_charge)
        else:self.runner.schedule_action(0,20,lambda world,at,runner:None)
    def _dispatch(self,world,at,runner):
        cargo=world.flow.records[self.cargo_id];meter=world.meters[self.robot];c=self.config
        if self._charging_step(world,at,runner):return
        if self.robot in runner.members:return
        outlet=next(f for f in world.flow.map.facilities if f.id==cargo.outbound_port)
        if cargo.state=='STORED' and meter.state=='IDLE':
            if at<cargo.release_time:self._schedule_wait_charge(at,cargo.release_time,'STORED');return
            if charge_required(meter.battery,c.charge_low):raise ValueError('charging required before outbound')
            path=for_task(world.flow.map,cargo.cell,(outlet.row,outlet.col),loaded=True,inventory=set(world.flow.inventory),allowed_facilities=frozenset({outlet.id}),handling_cargo_cell=cargo.cell).path()
            if path is None:raise ValueError('initial cargo is not spatially reachable')
            move=self._build(path,at+c.lift_time);trajectory=Trajectory(move.segments,move.initial,at)
            self._charge_budget=self._charger((outlet.row,outlet.col),move.end_time+c.drop_time)
            size=world.flow.map.cell_size_meters;current=world.table.get(self.robot).trajectory.position_at(at)
            origin=((cargo.cell[0]+.5)*size,(cargo.cell[1]+.5)*size)
            if current!=origin:
                bound=energy_for(max(c.loaded_power,c.idle_power),trajectory.end_time-at)+energy_for(c.lift_drop_power,c.lift_time+c.drop_time)
                self.tx.plan_empty_trip(self.robot,cargo.cell,at,to_charger_wh=bound+self._charge_budget,waiting_wh=0,charger_reachable=True)
                runner.add(MotionExecution(world,self.robot,minimums=self.floors));return
            self.tx.begin_outbound_lift(self.cargo_id,self.robot,at,trajectory=trajectory,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True)
            runner.add(OperationExecution(self.tx,self.cargo_id,self.robot,minimums=self.floors,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True))
        elif cargo.state=='AT_OUTBOUND' and meter.state=='IDLE':
            self._schedule_wait_charge(at,cargo.outbound_started+world.flow.processing_time,'AT_OUTBOUND');return
        elif cargo.state=='CARRIED_OUTBOUND' and meter.state=='IDLE':
            self.tx.begin_delivery_drop(self.cargo_id,self.robot,at,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True)
            runner.add(OperationExecution(self.tx,self.cargo_id,self.robot,minimums=self.floors,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True))
