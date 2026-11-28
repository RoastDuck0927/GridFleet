"""Checked, single-writer cross-component world operations."""
from copy import deepcopy
from gridfleet.energy import energy_for,trajectory_energy
from gridfleet.occupancy import CellInterval
from gridfleet.motion import validate_kinematics
from gridfleet.world_clock import WorldClock

class WorldTransactions:
    def __init__(self,clock: WorldClock):
        if not isinstance(clock,WorldClock) or clock.inventory is None:
            raise ValueError('world transactions require a synchronized inventory timeline')
        self.clock=clock

    def complete_outbound_lift(self,cargo_id,robot,at,*,expected_version,to_charger_wh,waiting_wh,charger_reachable):
        """Complete an already timed lift and atomically remove static stock.

        All route and charger-budget inputs are checked conservatively. Future
        pallet insertions must separately check all committed loaded paths.
        """
        clock=self.clock;flow=clock.flow;table=clock.table;timeline=clock.inventory
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        if flow.time!=at or robot not in clock.meters:raise ValueError('world clock or robot mismatch')
        cargo=flow.records[cargo_id];meter=clock.meters[robot];config=meter.config
        if cargo.state!='STORED' or at<cargo.release_time or meter.state!='LIFT' or at-meter.state_since<config.lift_time:
            raise ValueError('cargo release or atomic lift duration not satisfied')
        plan=table.get(robot)
        if plan is None or plan.version!=expected_version or plan.locked_until<at or plan.effective_time>meter.state_since:
            raise ValueError('lift reservation is absent, stale or not protected for the full operation')
        size=flow.map.cell_size_meters;source=((cargo.cell[0]+.5)*size,(cargo.cell[1]+.5)*size)
        outlet=next(f for f in flow.map.facilities if f.id==cargo.outbound_port)
        target=((outlet.row+.5)*size,(outlet.col+.5)*size)
        trajectory=plan.trajectory
        validate_kinematics(trajectory,config)
        if trajectory.position_at(meter.state_since)!=source or trajectory.position_at(at)!=source or trajectory.velocity_at(at)!=0 or trajectory.position_at(trajectory.end_time)!=target:
            raise ValueError('lift or outbound trajectory has invalid endpoints')
        if any(s.start_time<at and s.end_time>meter.state_since for s in trajectory.segments):
            raise ValueError('trajectory moves during atomic lift')
        required_row=max(config.robot_length,config.pallet_length)/2+config.safety_margin
        required_col=max(config.robot_width,config.pallet_width)/2+config.safety_margin
        if plan.half_row<required_row or plan.half_col<required_col:raise ValueError('loaded envelope too small')
        # Work on copies until every stock, route and energy condition passes.
        trial_timeline=deepcopy(timeline);trial_timeline.close_on_pickup(cargo_id,at)
        future=tuple(CellInterval(x.cell,max(at,x.start),x.end) for x in plan.intervals if x.end>at)
        if trial_timeline.conflicts(future,loaded=True):raise ValueError('loaded trajectory intersects projected inventory')
        forbidden={(r,c) for r,row in enumerate(flow.map.grid) for c,k in enumerate(row)
                   if k=='X' or (k in 'IOC' and (r,c)!=(outlet.row,outlet.col))}
        if any(x.cell in forbidden for x in future):raise ValueError('loaded trajectory intersects restricted facility or obstacle')
        if flow.outbound_active[cargo.outbound_port] is not None:raise ValueError('outbound port currently occupied')
        moving_wh=trajectory_energy(trajectory,move_power_w=config.loaded_power,idle_power_w=config.idle_power,
                                    operation_power_w=config.lift_drop_power,operation_seconds=config.drop_time)
        if not meter.battery.can_accept(moving_wh,to_charger_wh,waiting_wh,config.energy_reserve,charger_reachable=charger_reachable):
            raise ValueError('energy budget does not permit outbound task')
        trial_flow=deepcopy(flow);trial_flow.lift_outbound(cargo_id,robot,at)
        # Single-writer commit: both operations were preflighted. Roll back if
        # an unexpected exception occurs during either assignment.
        old_flow=deepcopy(flow.__dict__);old_timeline=deepcopy(timeline.__dict__)
        try:
            flow.lift_outbound(cargo_id,robot,at);timeline.close_on_pickup(cargo_id,at)
            clock._check_inventory(at)
        except Exception:
            flow.__dict__.clear();flow.__dict__.update(old_flow)
            timeline.__dict__.clear();timeline.__dict__.update(old_timeline)
            raise
