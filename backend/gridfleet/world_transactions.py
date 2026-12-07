"""Checked, single-writer cross-component world operations."""
from copy import deepcopy
import weakref
from gridfleet.energy import energy_for,trajectory_energy
from gridfleet.flow import StorageDropBlocked
from gridfleet.occupancy import CellInterval
from gridfleet.motion import validate_kinematics
from gridfleet.world_clock import WorldClock

class WorldTransactions:
    def __init__(self,clock: WorldClock):
        if not isinstance(clock,WorldClock) or clock.inventory is None:
            raise ValueError('world transactions require a synchronized inventory timeline')
        self.clock=clock
        self._outbound_offers={};self._inbound_offers={}
        self._preflight_path_cache=None;self._preflight_planners=None
        from gridfleet.charger_cache import ChargerPathCache
        self._preflight_reuse=ChargerPathCache(group_size=7);self._preflight_inventory=None

    def preflight_path_batch(self):
        """Reuse fully keyed immutable spatial paths; planners stay batch-local."""
        from contextlib import contextmanager
        from collections import OrderedDict
        @contextmanager
        def batch():
            if self._preflight_path_cache is not None:raise ValueError("nested path preflight batch")
            self._preflight_path_cache=self._preflight_reuse;self._preflight_planners=OrderedDict()
            try:yield
            except BaseException:
                self._preflight_reuse.clear();self._preflight_inventory=None
                raise
            finally:self._preflight_path_cache=None;self._preflight_planners=None
        return batch()

    def _preflight_path(self,warehouse,start,goal,*,loaded,inventory,allowed,extra_blocked,handling=None):
        from gridfleet.dstar import for_task,_navigation_map_is_immutable
        cache=self._preflight_path_cache
        key=None
        if cache is not None and _navigation_map_is_immutable(warehouse):
            # Share an immutable snapshot across keys for the same inventory;
            # a content change always creates a new snapshot and invalidates
            # the key without retaining the mutable caller-owned set.
            if isinstance(inventory,(set,frozenset)):
                if self._preflight_inventory is None or self._preflight_inventory!=inventory:
                    self._preflight_inventory=frozenset(inventory)
                frozen_inventory=self._preflight_inventory
            else:frozen_inventory=frozenset(inventory)
            key=(warehouse,start,goal,loaded,frozen_inventory,allowed,handling,frozenset(extra_blocked))
            extra_blocked=key[7]
            if key in cache:
                cache.move_to_end(key)
                return cache[key]
            # Additional blocked cells must be validated even when a prior
            # shortest path can safely be reused without constructing D*.
            for cell in key[7]:
                if (not isinstance(cell,tuple) or len(cell)!=2 or any(type(v) is not int for v in cell)
                        or not (0<=cell[0]<warehouse.rows and 0<=cell[1]<warehouse.cols)):
                    raise ValueError(f'invalid cell {cell}')
            for old_key,old_path in cache.candidates(key[:7]):
                if not old_key[7]<=key[7]:continue
                if old_path is None or all(cell not in key[7] for cell in old_path):
                    cache[key]=old_path
                    if len(cache)>512:cache.popitem(last=False)
                    return old_path
        planners=self._preflight_planners if key is not None else None
        prefix=key[:7] if key is not None else None
        if planners is not None and prefix in planners and planners[prefix][3]<32:
            planner,static,previous,updates=planners[prefix]
            planner.update_blocked(add=key[7]-previous,remove=(previous-key[7])-static)
            planners[prefix]=(planner,static,key[7],updates+1);planners.move_to_end(prefix)
        else:
            planner=for_task(warehouse,start,goal,loaded=loaded,inventory=inventory,
                             allowed_facilities=allowed,handling_cargo_cell=handling)
            static=frozenset(planner.blocked);planner.update_blocked(add=extra_blocked)
            if planners is not None:
                planners[prefix]=(planner,static,key[7],0);planners.move_to_end(prefix)
                if len(planners)>64:planners.popitem(last=False)
        path=planner.path()
        if key is not None:
            cache[key]=path
            if len(cache)>512:cache.popitem(last=False)
        return path

    def begin_outbound_lift(self,cargo_id,robot,at,*,trajectory,to_charger_wh,waiting_wh,charger_reachable):
        """Commit a real outbound trajectory and lock the lift before starting."""
        from gridfleet.reservations import ReservationTable
        from gridfleet.motion import Trajectory
        clock=self.clock;flow=clock.flow;table=clock.table;timeline=clock.inventory
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        if any(item.pending_drop_until is not None for item in flow.records.values()):
            raise ValueError("storage drop in progress; outbound operation must wait")
        if flow.time!=at or robot not in clock.meters or not isinstance(trajectory,Trajectory):
            raise ValueError('world clock, robot or trajectory mismatch')
        cargo=flow.records[cargo_id];meter=clock.meters[robot];config=meter.config
        if cargo.state!='STORED' or cargo.pending_outbound_robot is not None or (cargo.claimed_outbound_robot is not None and cargo.claimed_outbound_robot!=robot) or at<cargo.release_time:
            raise ValueError('cargo is not released and available')
        if robot in flow.inbound_claims:raise ValueError('robot has an inbound claim')
        if robot in flow.outbound_claims and flow.outbound_claims[robot]!=cargo_id:raise ValueError('robot has another outbound claim')
        if cargo.claimed_outbound_robot is not None and (table.get(robot) is None or cargo.claimed_outbound_version!=table.get(robot).version):
            raise ValueError('outbound claim reservation is stale')
        if robot in flow.carriers or robot in flow.busy_robots or robot in flow.charging_robots or robot in flow.charging_requests or meter.state not in ('IDLE','WAIT'):
            raise ValueError('robot is not idle and empty')
        if flow.outbound_active[cargo.outbound_port] is not None:raise ValueError('outbound port currently occupied')
        validate_kinematics(trajectory,config)
        size=flow.map.cell_size_meters;source=((cargo.cell[0]+.5)*size,(cargo.cell[1]+.5)*size)
        outlet=next(f for f in flow.map.facilities if f.id==cargo.outbound_port)
        target=((outlet.row+.5)*size,(outlet.col+.5)*size);lift_end=at+config.lift_time
        if trajectory.start_time!=at or trajectory.initial!=source or trajectory.position_at(trajectory.end_time)!=target or not trajectory.segments or trajectory.segments[0].start_time<lift_end:
            raise ValueError('trajectory must wait for lift and end at outbound')
        if any(at<item.start<lift_end for item in timeline.intervals):
            raise ValueError('pending inventory event must be handled before planning lift')
        forbidden={(r,c) for r,row in enumerate(flow.map.grid) for c,k in enumerate(row)
                   if k=='X' or (k in 'IOC' and (r,c)!=(outlet.row,outlet.col))}
        half_row=max(config.robot_length,config.pallet_length)/2+config.safety_margin
        half_col=max(config.robot_width,config.pallet_width)/2+config.safety_margin
        proposal=table.propose_at_stop(robot,trajectory,at,blocked_cells=forbidden,half_row=half_row,
                                       half_col=half_col,locked_until=lift_end)
        trial=timeline.copy_for_projection();trial.advance_to(lift_end);trial.close_on_pickup(cargo_id,lift_end)
        future=tuple(CellInterval(x.cell,max(lift_end,x.start),x.end) for x in proposal.intervals if x.end>lift_end)
        if trial.conflicts(future,loaded=True):raise ValueError('loaded trajectory intersects projected inventory')
        battery_after_lift=meter.battery.consume(energy_for(config.lift_drop_power,config.lift_time))
        remaining=trajectory_energy(trajectory,move_power_w=config.loaded_power,idle_power_w=config.idle_power,
                                    operation_power_w=config.lift_drop_power,operation_seconds=config.drop_time)
        if not battery_after_lift.can_accept(remaining,to_charger_wh,waiting_wh,config.energy_reserve,charger_reachable=charger_reachable):
            raise ValueError('energy budget does not permit outbound task')
        old_plan=table.get(robot);old_flow=deepcopy(flow.__dict__);old_meter=deepcopy(meter.__dict__)
        try:
            plan=table.commit_proposal(proposal,blocked_cells=forbidden)
            if cargo.claimed_outbound_robot is not None:
                del flow.outbound_claims[robot];cargo.claimed_outbound_robot=None;cargo.claimed_outbound_version=None
            cargo.pending_outbound_robot=robot;cargo.pending_outbound_until=lift_end;cargo.pending_outbound_version=plan.version
            flow.busy_robots[robot]=cargo_id;meter.transition('LIFT',at);flow.validate()
            return plan
        except Exception:
            table._plans[robot]=old_plan
            flow.__dict__.clear();flow.__dict__.update(old_flow)
            meter.__dict__.clear();meter.__dict__.update(old_meter)
            raise

    def complete_outbound_lift(self,cargo_id,robot,at,*,expected_version,to_charger_wh,waiting_wh,charger_reachable):
        """Complete an already timed lift and atomically remove static stock.

        All route and charger-budget inputs are checked conservatively. Future
        pallet insertions must separately check all committed loaded paths.
        """
        clock=self.clock;flow=clock.flow;table=clock.table;timeline=clock.inventory
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        if flow.time!=at or robot not in clock.meters:raise ValueError('world clock or robot mismatch')
        cargo=flow.records[cargo_id];meter=clock.meters[robot];config=meter.config
        if cargo.state!='STORED' or at<cargo.release_time or meter.state!='LIFT' or at<meter.state_since+config.lift_time or cargo.pending_outbound_robot!=robot or cargo.pending_outbound_until!=at or cargo.pending_outbound_version!=expected_version:
            raise ValueError('cargo release or atomic lift duration not satisfied')
        plan=table.get(robot)
        if plan is None or plan.version!=expected_version or plan.locked_until<at or plan.effective_time>meter.state_since:
            raise ValueError('lift reservation is absent, stale or not protected for the full operation')
        size=flow.map.cell_size_meters;source=((cargo.cell[0]+.5)*size,(cargo.cell[1]+.5)*size)
        outlet=next(f for f in flow.map.facilities if f.id==cargo.outbound_port)
        target=((outlet.row+.5)*size,(outlet.col+.5)*size)
        trajectory=plan.trajectory
        validate_kinematics(trajectory,config)
        if trajectory.position_at(meter.state_since)!=source or trajectory.position_at(at)!=source or abs(trajectory.velocity_at(at))>1e-10 or trajectory.position_at(trajectory.end_time)!=target:
            raise ValueError('lift or outbound trajectory has invalid endpoints')
        if any(s.start_time<at and s.end_time>meter.state_since for s in trajectory.segments):
            raise ValueError('trajectory moves during atomic lift')
        required_row=max(config.robot_length,config.pallet_length)/2+config.safety_margin
        required_col=max(config.robot_width,config.pallet_width)/2+config.safety_margin
        if plan.half_row<required_row or plan.half_col<required_col:raise ValueError('loaded envelope too small')
        # Work on copies until every stock, route and energy condition passes.
        trial_timeline=timeline.copy_for_projection();trial_timeline.close_on_pickup(cargo_id,at)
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
        def clear_pending(target_flow):
            item=target_flow.records[cargo_id]
            item.pending_outbound_robot=None;item.pending_outbound_until=None;item.pending_outbound_version=None
            del target_flow.busy_robots[robot]
        trial_flow=deepcopy(flow);clear_pending(trial_flow);trial_flow.lift_outbound(cargo_id,robot,at)
        # Single-writer commit: both operations were preflighted. Roll back if
        # an unexpected exception occurs during either assignment.
        old_flow=deepcopy(flow.__dict__);old_timeline=deepcopy(timeline.__dict__)
        try:
            clear_pending(flow);flow.lift_outbound(cargo_id,robot,at);timeline.close_on_pickup(cargo_id,at)
            clock._check_inventory(at)
        except Exception:
            flow.__dict__.clear();flow.__dict__.update(old_flow)
            timeline.__dict__.clear();timeline.__dict__.update(old_timeline)
            raise

    def begin_storage_drop(self,cargo_id,robot,at,*,to_charger_wh,waiting_wh,charger_reachable):
        """Lock the loaded vehicle at its reserved slot for the full drop."""
        from gridfleet.motion import Trajectory
        from gridfleet.inventory_time import PalletInterval
        clock=self.clock;flow=clock.flow;table=clock.table;timeline=clock.inventory
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        if flow.time!=at or robot not in clock.meters:raise ValueError('world clock or robot mismatch')
        cargo=flow.records[cargo_id];meter=clock.meters[robot];config=meter.config
        if cargo.state!='CARRIED_INBOUND' or cargo.robot!=robot or flow.carriers.get(robot)!=cargo_id or cargo.reserved_cell is None or cargo.pending_drop_until is not None or meter.state not in ('IDLE','WAIT'):
            raise ValueError('cargo or robot is not ready for storage')
        size=flow.map.cell_size_meters;cell=cargo.reserved_cell
        target=((cell[0]+.5)*size,(cell[1]+.5)*size);finish=at+config.drop_time
        old_plan=table.get(robot)
        if old_plan is None or old_plan.trajectory.position_at(at)!=target or abs(old_plan.trajectory.velocity_at(at))>1e-10:
            raise ValueError('robot must stop at its reserved storage cell')
        trial_flow=deepcopy(flow);trial_flow.store(cargo_id,finish)
        trial_timeline=timeline.copy_for_projection();trial_timeline.add(PalletInterval(cargo_id,cell,finish))
        for other in table.robot_ids()-{robot}:
            if trial_timeline.conflicts(table.get(other).intervals,loaded=True):
                # Existing pallets may overlap an empty robot; only this new
                # pallet is relevant to the insertion check.
                if (cargo_id,cell) in trial_timeline.conflicts(table.get(other).intervals,loaded=True):
                    raise StorageDropBlocked('new pallet conflicts with an existing vehicle reservation')
        drop_wh=energy_for(config.lift_drop_power,config.drop_time)
        if not meter.battery.can_accept(drop_wh,to_charger_wh,waiting_wh,config.energy_reserve,charger_reachable=charger_reachable):
            raise ValueError('energy budget does not permit storage drop')
        half_row=max(config.robot_length,config.pallet_length)/2+config.safety_margin
        half_col=max(config.robot_width,config.pallet_width)/2+config.safety_margin
        proposal=table.propose_at_stop(robot,Trajectory((),target,at),at,half_row=half_row,half_col=half_col,locked_until=finish)
        old_meter=deepcopy(meter.__dict__);old_flow=deepcopy(flow.__dict__)
        try:
            plan=table.commit_proposal(proposal);meter.transition('DROP',at)
            cargo.pending_drop_until=finish;cargo.pending_drop_version=plan.version;flow.validate()
            return plan
        except Exception:
            table._plans[robot]=old_plan;meter.__dict__.clear();meter.__dict__.update(old_meter)
            flow.__dict__.clear();flow.__dict__.update(old_flow)
            raise

    def complete_storage_drop(self,cargo_id,robot,at,*,expected_version,to_charger_wh,waiting_wh,charger_reachable):
        """Atomically publish actual stationary inventory after a protected drop."""
        from gridfleet.inventory_time import PalletInterval
        clock=self.clock;flow=clock.flow;table=clock.table;timeline=clock.inventory
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        if flow.time!=at or robot not in clock.meters:raise ValueError('world clock or robot mismatch')
        cargo=flow.records[cargo_id];meter=clock.meters[robot];plan=table.get(robot);config=meter.config
        if cargo.state!='CARRIED_INBOUND' or cargo.robot!=robot or cargo.reserved_cell is None or meter.state!='DROP' or at!=meter.state_since+config.drop_time or cargo.pending_drop_until!=at or cargo.pending_drop_version!=expected_version:
            raise ValueError('storage drop is not complete')
        cell=cargo.reserved_cell;size=flow.map.cell_size_meters;target=((cell[0]+.5)*size,(cell[1]+.5)*size)
        if plan is None or plan.version!=expected_version or plan.locked_until<at or plan.effective_time>meter.state_since or plan.trajectory.position_at(at)!=target or any(s.start_time<at and s.end_time>meter.state_since for s in plan.trajectory.segments):
            raise ValueError('storage drop reservation is absent, stale or unprotected')
        if not meter.battery.can_accept(0,to_charger_wh,waiting_wh,config.energy_reserve,charger_reachable=charger_reachable):
            raise ValueError('energy budget does not permit completion')
        def clear_pending(target_flow):
            item=target_flow.records[cargo_id];item.pending_drop_until=None;item.pending_drop_version=None
        trial_flow=deepcopy(flow);clear_pending(trial_flow);trial_flow.store(cargo_id,at)
        trial_timeline=timeline.copy_for_projection();trial_timeline.add(PalletInterval(cargo_id,cell,at))
        for other in table.robot_ids()-{robot}:
            if (cargo_id,cell) in trial_timeline.conflicts(table.get(other).intervals,loaded=True):
                raise ValueError('new pallet conflicts with an existing vehicle reservation')
        old_flow=deepcopy(flow.__dict__);old_timeline=deepcopy(timeline.__dict__)
        try:
            clear_pending(flow);flow.store(cargo_id,at);timeline.add(PalletInterval(cargo_id,cell,at));clock._check_inventory(at)
        except Exception:
            flow.__dict__.clear();flow.__dict__.update(old_flow)
            timeline.__dict__.clear();timeline.__dict__.update(old_timeline)
            raise

    def begin_delivery_drop(self,cargo_id,robot,at,*,to_charger_wh,waiting_wh,charger_reachable):
        """Reserve an outbound handoff and hold the carrier during unloading."""
        from gridfleet.motion import Trajectory
        clock=self.clock;flow=clock.flow;table=clock.table
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        if flow.time!=at or robot not in clock.meters:raise ValueError('world clock or robot mismatch')
        cargo=flow.records[cargo_id];meter=clock.meters[robot];config=meter.config
        if cargo.state!='CARRIED_OUTBOUND' or cargo.robot!=robot or flow.carriers.get(robot)!=cargo_id or cargo.pending_delivery_until is not None or meter.state not in ('IDLE','WAIT'):
            raise ValueError('cargo or robot is not ready for delivery')
        finish=at+config.drop_time
        trial=deepcopy(flow);trial.deliver(cargo_id,finish)
        outlet=next(f for f in flow.map.facilities if f.id==cargo.outbound_port);size=flow.map.cell_size_meters
        target=((outlet.row+.5)*size,(outlet.col+.5)*size);old_plan=table.get(robot)
        if old_plan is None or old_plan.trajectory.position_at(at)!=target or abs(old_plan.trajectory.velocity_at(at))>1e-10:
            raise ValueError('robot must stop at the correct outbound port')
        drop_wh=energy_for(config.lift_drop_power,config.drop_time)
        if not meter.battery.can_accept(drop_wh,to_charger_wh,waiting_wh,config.energy_reserve,charger_reachable=charger_reachable):
            raise ValueError('energy budget does not permit delivery')
        half_row=max(config.robot_length,config.pallet_length)/2+config.safety_margin
        half_col=max(config.robot_width,config.pallet_width)/2+config.safety_margin
        proposal=table.propose_at_stop(robot,Trajectory((),target,at),at,half_row=half_row,half_col=half_col,locked_until=finish)
        old_meter=deepcopy(meter.__dict__);old_flow=deepcopy(flow.__dict__)
        try:
            plan=table.commit_proposal(proposal);meter.transition('DROP',at)
            cargo.pending_delivery_until=finish;cargo.pending_delivery_version=plan.version;flow.validate()
            return plan
        except Exception:
            table._plans[robot]=old_plan;meter.__dict__.clear();meter.__dict__.update(old_meter)
            flow.__dict__.clear();flow.__dict__.update(old_flow)
            raise

    def complete_delivery_drop(self,cargo_id,robot,at,*,expected_version,to_charger_wh,waiting_wh,charger_reachable):
        """Transfer cargo to its outbound port only after actual unloading."""
        clock=self.clock;flow=clock.flow;table=clock.table
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        if flow.time!=at or robot not in clock.meters:raise ValueError('world clock or robot mismatch')
        cargo=flow.records[cargo_id];meter=clock.meters[robot];plan=table.get(robot);config=meter.config
        if cargo.state!='CARRIED_OUTBOUND' or cargo.robot!=robot or meter.state!='DROP' or at!=meter.state_since+config.drop_time or cargo.pending_delivery_until!=at or cargo.pending_delivery_version!=expected_version:
            raise ValueError('delivery drop is not complete')
        outlet=next(f for f in flow.map.facilities if f.id==cargo.outbound_port);size=flow.map.cell_size_meters
        target=((outlet.row+.5)*size,(outlet.col+.5)*size)
        if plan is None or plan.version!=expected_version or plan.locked_until<at or plan.effective_time>meter.state_since or plan.trajectory.position_at(at)!=target or any(s.start_time<at and s.end_time>meter.state_since for s in plan.trajectory.segments):
            raise ValueError('delivery reservation is absent, stale or unprotected')
        if not meter.battery.can_accept(0,to_charger_wh,waiting_wh,config.energy_reserve,charger_reachable=charger_reachable):
            raise ValueError('energy budget does not permit completion')
        def clear_pending(target_flow):
            item=target_flow.records[cargo_id];item.pending_delivery_until=None;item.pending_delivery_version=None
        trial=deepcopy(flow);clear_pending(trial);trial.deliver(cargo_id,at)
        old_flow=deepcopy(flow.__dict__)
        try:
            clear_pending(flow);flow.deliver(cargo_id,at)
        except Exception:
            flow.__dict__.clear();flow.__dict__.update(old_flow)
            raise

    def begin_inbound_lift(self,cargo_id,robot,at,*,trajectory,to_charger_wh,waiting_wh,charger_reachable):
        """Reserve a loaded path before lifting inbound cargo for storage."""
        from gridfleet.motion import Trajectory
        clock=self.clock;flow=clock.flow;table=clock.table;timeline=clock.inventory
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        if flow.time!=at or robot not in clock.meters or not isinstance(trajectory,Trajectory):raise ValueError('world clock, robot or trajectory mismatch')
        cargo=flow.records[cargo_id];meter=clock.meters[robot];config=meter.config
        if cargo.state!='AT_INBOUND' or cargo.pending_robot is not None or cargo.pending_inbound_robot is not None or cargo.reserved_cell is None:
            raise ValueError('inbound cargo has no available storage reservation')
        if cargo.claimed_inbound_robot is not None and (cargo.claimed_inbound_robot!=robot or (table.get(robot) is None or table.get(robot).version!=cargo.claimed_inbound_version)):
            raise ValueError("inbound claim is owned by another robot or stale")
        if robot in flow.inbound_claims and flow.inbound_claims[robot]!=cargo_id:
            raise ValueError("robot has another inbound claim")
        if cargo.claimed_inbound_robot is not None and at>=cargo.release_time:
            raise ValueError("released cargo requires cross-dock reconsideration before lift")
        if robot in flow.carriers or robot in flow.busy_robots or robot in flow.charging_robots or robot in flow.outbound_claims or robot in flow.charging_requests or meter.state not in ('IDLE','WAIT'):
            raise ValueError('robot is not idle and empty')
        source=next(f for f in flow.map.facilities if f.id==cargo.inbound_port);size=flow.map.cell_size_meters
        origin=((source.row+.5)*size,(source.col+.5)*size);cell=cargo.reserved_cell
        target=((cell[0]+.5)*size,(cell[1]+.5)*size);finish=at+config.lift_time
        validate_kinematics(trajectory,config)
        if trajectory.start_time!=at or trajectory.initial!=origin or trajectory.position_at(trajectory.end_time)!=target or not trajectory.segments or trajectory.segments[0].start_time<finish:
            raise ValueError('trajectory must wait for lift and end at reserved storage')
        forbidden={(r,c) for r,row in enumerate(flow.map.grid) for c,k in enumerate(row) if k=='X' or (k in 'IOC' and (r,c)!=(source.row,source.col))}
        forbidden.update(cell for cell,owner in flow.reservations.items() if owner!=cargo_id)
        half_row=max(config.robot_length,config.pallet_length)/2+config.safety_margin
        half_col=max(config.robot_width,config.pallet_width)/2+config.safety_margin
        proposal=table.propose_at_stop(robot,trajectory,at,blocked_cells=forbidden,half_row=half_row,half_col=half_col,locked_until=finish)
        future=tuple(CellInterval(x.cell,max(finish,x.start),x.end) for x in proposal.intervals if x.end>finish)
        if timeline.conflicts(future,loaded=True):raise ValueError('loaded path intersects projected inventory')
        lift_wh=energy_for(config.lift_drop_power,config.lift_time)
        travel_wh=trajectory_energy(trajectory,move_power_w=config.loaded_power,idle_power_w=config.idle_power,operation_power_w=config.lift_drop_power,operation_seconds=config.drop_time)
        if not meter.battery.can_accept(lift_wh+travel_wh,to_charger_wh,waiting_wh,config.energy_reserve,charger_reachable=charger_reachable):
            raise ValueError('energy budget does not permit inbound task')
        old_plan=table.get(robot);old_flow=deepcopy(flow.__dict__);old_meter=deepcopy(meter.__dict__)
        try:
            plan=table.commit_proposal(proposal,blocked_cells=forbidden);meter.transition('LIFT',at)
            if cargo.claimed_inbound_robot is not None:
                del flow.inbound_claims[robot];cargo.claimed_inbound_robot=None;cargo.claimed_inbound_version=None
            cargo.pending_inbound_robot=robot;cargo.pending_inbound_until=finish;cargo.pending_inbound_version=plan.version
            flow.busy_robots[robot]=cargo_id;flow.validate()
            return plan
        except Exception:
            table._plans[robot]=old_plan;flow.__dict__.clear();flow.__dict__.update(old_flow)
            meter.__dict__.clear();meter.__dict__.update(old_meter)
            raise

    def complete_inbound_lift(self,cargo_id,robot,at,*,expected_version,to_charger_wh,waiting_wh,charger_reachable):
        """Complete protected inbound lift and transfer custody to the robot."""
        clock=self.clock;flow=clock.flow;table=clock.table;timeline=clock.inventory
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        if flow.time!=at or robot not in clock.meters:raise ValueError('world clock or robot mismatch')
        cargo=flow.records[cargo_id];meter=clock.meters[robot];plan=table.get(robot);config=meter.config
        if cargo.state!='AT_INBOUND' or cargo.pending_inbound_robot!=robot or cargo.pending_inbound_until!=at or cargo.pending_inbound_version!=expected_version or meter.state!='LIFT' or at!=meter.state_since+config.lift_time:
            raise ValueError('inbound lift is not complete')
        if plan is None or plan.version!=expected_version or plan.locked_until<at or plan.effective_time>meter.state_since:
            raise ValueError('inbound lift reservation is absent, stale or unprotected')
        future=tuple(CellInterval(x.cell,max(at,x.start),x.end) for x in plan.intervals if x.end>at)
        if timeline.conflicts(future,loaded=True):raise ValueError('loaded path intersects projected inventory')
        travel_wh=trajectory_energy(plan.trajectory,move_power_w=config.loaded_power,idle_power_w=config.idle_power,operation_power_w=config.lift_drop_power,operation_seconds=config.drop_time)
        if not meter.battery.can_accept(travel_wh,to_charger_wh,waiting_wh,config.energy_reserve,charger_reachable=charger_reachable):
            raise ValueError('energy budget does not permit inbound task')
        def clear_pending(target_flow):
            item=target_flow.records[cargo_id];item.pending_inbound_robot=None;item.pending_inbound_until=None;item.pending_inbound_version=None
            del target_flow.busy_robots[robot]
        trial=deepcopy(flow);clear_pending(trial);trial.lift_inbound(cargo_id,robot,at)
        old_flow=deepcopy(flow.__dict__)
        try:
            clear_pending(flow);flow.lift_inbound(cargo_id,robot,at)
        except Exception:
            flow.__dict__.clear();flow.__dict__.update(old_flow)
            raise

    def plan_empty_trip(self,robot,target,at,*,to_charger_wh,waiting_wh,charger_reachable,extra_blocked=frozenset(),charging_request_station=None):
        """Find and reserve a real empty-robot path at a safe stop."""
        from gridfleet.dstar import for_task
        from gridfleet.motion import build_trajectory
        clock=self.clock;flow=clock.flow;table=clock.table
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        if flow.time!=at or robot not in clock.meters:raise ValueError('world clock or robot mismatch')
        if not isinstance(target,tuple) or len(target)!=2 or any(type(v) is not int for v in target):raise ValueError('invalid destination')
        meter=clock.meters[robot];config=meter.config;old=table.get(robot);size=flow.map.cell_size_meters
        requested=flow.charging_requests.get(robot)
        if requested is not None:
            station=next((f for f in flow.map.facilities if f.id==requested and f.type=='CHARGING'),None)
            if requested!=charging_request_station or flow.charging_grants.get(requested)!=robot or old is None or flow.charging_grant_versions.get(requested)!=old.version+1 or station is None or target!=(station.row,station.col):raise ValueError('robot lacks the matching charging approach grant')
        elif charging_request_station is not None:raise ValueError('robot has no matching charging request')
        if robot in flow.carriers or robot in flow.busy_robots or robot in flow.charging_robots or robot in flow.outbound_claims or robot in flow.inbound_claims or meter.state not in ('IDLE','WAIT') or old is None:
            raise ValueError('robot is not idle and empty')
        if table.time_buffer<config.time_safety_buffer or table.half_row<config.robot_length/2+config.safety_margin or table.half_col<config.robot_width/2+config.safety_margin:
            raise ValueError('reservation safety envelope does not match scenario')
        pos=old.trajectory.position_at(at)
        start=(int(pos[0]//size),int(pos[1]//size))
        center=((start[0]+.5)*size,(start[1]+.5)*size)
        if any(abs(x-y)>1e-9 for x,y in zip(pos,center)) or abs(old.trajectory.velocity_at(at))>1e-10:
            raise ValueError('empty trip requires a stopped cell center')
        allowed=frozenset(f.id for f in flow.map.facilities if (f.row,f.col) in (start,target))
        if not isinstance(extra_blocked,(set,frozenset)) or any(not isinstance(cell,tuple) or len(cell)!=2 or any(type(v) is not int for v in cell) or not (0<=cell[0]<flow.map.rows and 0<=cell[1]<flow.map.cols) for cell in extra_blocked):
            raise ValueError('invalid additional blocked cells')
        planner=for_task(flow.map,start,target,loaded=False,inventory=set(flow.inventory),allowed_facilities=allowed)
        planner.update_blocked(add=extra_blocked)
        path=planner.path()
        if path is None:raise ValueError('no empty-robot path')
        trajectory=build_trajectory(path,cell_size=size,acceleration=config.acceleration,deceleration=config.deceleration,
                                    max_speed=config.max_speed,direction_change_time=config.direction_change_time,start_time=at)
        travel_wh=trajectory_energy(trajectory,move_power_w=config.empty_power,idle_power_w=config.idle_power)
        if not meter.battery.can_accept(travel_wh,to_charger_wh,waiting_wh,config.energy_reserve,charger_reachable=charger_reachable):
            raise ValueError('energy budget does not permit empty trip')
        permitted={(f.row,f.col) for f in flow.map.facilities if f.id in allowed}
        forbidden={(r,c) for r,row in enumerate(flow.map.grid) for c,k in enumerate(row) if k=='X' or (k in 'IOC' and (r,c) not in permitted)}
        forbidden.update(extra_blocked)
        proposal=table.propose_at_stop(robot,trajectory,at,blocked_cells=forbidden)
        return table.commit_proposal(proposal,blocked_cells=forbidden)

    def begin_crossdock_lift(self,cargo_id,robot,at,*,trajectory,to_charger_wh,waiting_wh,charger_reachable,allow_unreserved=False):
        """Coordinate a reserved inbound pallet's released cross-dock lift."""
        clock=self.clock;flow=clock.flow;table=clock.table;timeline=clock.inventory
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        if any(item.pending_drop_until is not None for item in flow.records.values()):
            raise ValueError("storage drop in progress; outbound operation must wait")
        if flow.time!=at or robot not in clock.meters:raise ValueError('world clock or robot mismatch')
        meter=clock.meters[robot]
        if meter.state not in ('IDLE','WAIT'):raise ValueError('robot is not idle')
        old_plan=table.get(robot);old_flow=deepcopy(flow.__dict__);old_meter=deepcopy(meter.__dict__)
        cargo=flow.records[cargo_id]
        if cargo.claimed_inbound_robot is not None and (cargo.claimed_inbound_robot!=robot or old_plan is None or old_plan.version!=cargo.claimed_inbound_version):
            raise ValueError("inbound claim is owned by another robot or stale")
        if robot in flow.inbound_claims and flow.inbound_claims[robot]!=cargo_id:
            raise ValueError("robot has another inbound claim")
        try:
            if cargo.claimed_inbound_robot is not None:
                if cargo.claimed_inbound_direct:allow_unreserved=True
                del flow.inbound_claims[robot];cargo.claimed_inbound_robot=None;cargo.claimed_inbound_version=None;cargo.claimed_inbound_direct=False
            plan=flow.begin_reserved_crossdock_lift(cargo_id,robot,at,trajectory=trajectory,table=table,
                battery=meter.battery,config=meter.config,to_charger_wh=to_charger_wh,waiting_wh=waiting_wh,charger_reachable=charger_reachable,allow_unreserved=allow_unreserved)
            finish=at+meter.config.lift_time
            future=tuple(CellInterval(x.cell,max(finish,x.start),x.end) for x in plan.intervals if x.end>finish)
            if timeline.conflicts(future,loaded=True):raise ValueError('cross-dock path intersects projected inventory')
            meter.transition('LIFT',at);flow.validate()
            return plan
        except Exception:
            if old_plan is not None:table._plans[robot]=old_plan
            flow.__dict__.clear();flow.__dict__.update(old_flow)
            meter.__dict__.clear();meter.__dict__.update(old_meter)
            raise

    def complete_crossdock_lift(self,cargo_id,robot,at,*,expected_version,to_charger_wh,waiting_wh,charger_reachable):
        """Complete a synchronized cross-dock lift after its protected event."""
        clock=self.clock;flow=clock.flow;table=clock.table;timeline=clock.inventory
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        if flow.time!=at or robot not in clock.meters:raise ValueError('world clock or robot mismatch')
        cargo=flow.records[cargo_id];meter=clock.meters[robot];plan=table.get(robot);config=meter.config
        if cargo.pending_robot!=robot or cargo.pending_until!=at or cargo.pending_plan_version!=expected_version or meter.state!='LIFT' or at!=meter.state_since+config.lift_time:
            raise ValueError('cross-dock lift is not complete')
        if plan is None or plan.version!=expected_version or plan.locked_until<at or plan.effective_time>meter.state_since:
            raise ValueError('cross-dock reservation is absent, stale or unprotected')
        future=tuple(CellInterval(x.cell,max(at,x.start),x.end) for x in plan.intervals if x.end>at)
        if timeline.conflicts(future,loaded=True):raise ValueError('cross-dock path intersects projected inventory')
        travel=trajectory_energy(plan.trajectory,move_power_w=config.loaded_power,idle_power_w=config.idle_power,operation_power_w=config.lift_drop_power,operation_seconds=config.drop_time)
        if not meter.battery.can_accept(travel,to_charger_wh,waiting_wh,config.energy_reserve,charger_reachable=charger_reachable):
            raise ValueError('energy budget does not permit cross-dock task')
        flow.complete_reserved_crossdock_lift(cargo_id,at,table=table)

    def retarget_carried_inbound(self,cargo_id,robot,at,*,cell,trajectory,to_charger_wh,waiting_wh,charger_reachable):
        """Atomically replace an unstored carrier's slot and loaded route.

        Candidate selection is external; this transaction independently checks
        the projected stock, other inbound routes, traffic and energy budgets.
        """
        from gridfleet.motion import Trajectory
        from gridfleet.inventory_time import PalletInterval
        clock=self.clock;flow=clock.flow;table=clock.table;timeline=clock.inventory
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        if flow.time!=at or robot not in clock.meters or not isinstance(trajectory,Trajectory):
            raise ValueError('world clock, robot or trajectory mismatch')
        cargo=flow.records[cargo_id];meter=clock.meters[robot];config=meter.config;old_plan=table.get(robot)
        if table.time_buffer<config.time_safety_buffer or table.half_row<config.robot_length/2+config.safety_margin or table.half_col<config.robot_width/2+config.safety_margin:
            raise ValueError('reservation safety envelope does not match scenario')
        if (cargo.state!='CARRIED_INBOUND' or cargo.robot!=robot or flow.carriers.get(robot)!=cargo_id
                or cargo.pending_drop_until is not None or cargo.reserved_cell is None
                or flow.reservations.get(cargo.reserved_cell)!=cargo_id or meter.state not in ('IDLE','WAIT') or old_plan is None):
            raise ValueError('carrier is not available for storage retargeting')
        if (not isinstance(cell,tuple) or len(cell)!=2 or any(type(x) is not int for x in cell)
                or not (0<=cell[0]<flow.map.rows and 0<=cell[1]<flow.map.cols) or flow.map.grid[cell[0]][cell[1]]!='S'
                or cell==cargo.reserved_cell or cell in flow.inventory or cell in flow.reservations):
            raise ValueError('new storage cell is not available')
        size=flow.map.cell_size_meters;target=((cell[0]+.5)*size,(cell[1]+.5)*size)
        validate_kinematics(trajectory,config)
        if trajectory.start_time!=at or trajectory.position_at(trajectory.end_time)!=target:
            raise ValueError('loaded trajectory must start now and end at new storage')
        travel=trajectory_energy(trajectory,move_power_w=config.loaded_power,idle_power_w=config.idle_power,
                                 operation_power_w=config.lift_drop_power,operation_seconds=config.drop_time)
        if not meter.battery.can_accept(travel,to_charger_wh,waiting_wh,config.energy_reserve,charger_reachable=charger_reachable):
            raise ValueError('energy budget does not permit storage retargeting')
        trial=deepcopy(flow);item=trial.records[cargo_id]
        del trial.reservations[item.reserved_cell];item.reserved_cell=cell;trial.reservations[cell]=cargo_id
        trial.validate();trial.store(cargo_id,trajectory.end_time+config.drop_time)
        forbidden={(r,c) for r,row in enumerate(flow.map.grid) for c,k in enumerate(row) if k=='X' or k in 'IOC'}
        start=old_plan.trajectory.position_at(at)
        for facility in flow.map.facilities:
            if facility.type=='INBOUND' and start==((facility.row+.5)*size,(facility.col+.5)*size):forbidden.discard((facility.row,facility.col))
        forbidden.update(place for place,owner in flow.reservations.items() if owner!=cargo_id)
        half_row=max(config.robot_length,config.pallet_length)/2+config.safety_margin
        half_col=max(config.robot_width,config.pallet_width)/2+config.safety_margin
        proposal=table.propose_at_stop(robot,trajectory,at,blocked_cells=forbidden,half_row=half_row,half_col=half_col)
        try:
            future=tuple(CellInterval(x.cell,max(at,x.start),x.end) for x in proposal.intervals if x.end>at)
            if timeline.conflicts(future,loaded=True):raise ValueError('retarget route intersects projected inventory')
            trial_timeline=timeline.copy_for_projection();trial_timeline.add(PalletInterval(cargo_id,cell,trajectory.end_time+config.drop_time))
            for other in table.robot_ids()-{robot}:
                if (cargo_id,cell) in trial_timeline.conflicts(table.get(other).intervals,loaded=True):
                    raise ValueError('new pallet conflicts with an existing vehicle reservation')
            old_flow=deepcopy(flow.__dict__)
            try:
                plan=table.commit_proposal(proposal,blocked_cells=forbidden)
                del flow.reservations[cargo.reserved_cell];cargo.reserved_cell=cell;flow.reservations[cell]=cargo_id
                flow.validate();clock._check_inventory(at)
                return plan
            except Exception:
                table._plans[robot]=old_plan;flow.__dict__.clear();flow.__dict__.update(old_flow)
                raise
        finally:table._pending.pop(id(proposal),None)

    def search_and_retarget_inbound(self,cargo_id,robot,at,*,waiting_wh,estimated_waits=None):
        """Search ranked storage candidates and atomically commit one safe route.

        Waiting energy is an explicit conservative budget supplied by the
        caller. Station wait estimates, when supplied, cover every charger;
        inability to find a candidate is not proof of infeasibility.
        """
        from gridfleet.storage import InitialCargo,Stock,ProtectedInbound,allocate_storage
        from gridfleet.dstar import for_task
        from gridfleet.motion import build_trajectory
        from gridfleet.occupancy import coverage
        clock=self.clock;flow=clock.flow;table=clock.table
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        if flow.time!=at or robot not in clock.meters:raise ValueError('world clock or robot mismatch')
        cargo=flow.records[cargo_id];meter=clock.meters[robot];config=meter.config;old=table.get(robot)
        if (cargo.state!='CARRIED_INBOUND' or cargo.robot!=robot or flow.carriers.get(robot)!=cargo_id
                or cargo.reserved_cell is None or cargo.pending_drop_until is not None or meter.state not in ('IDLE','WAIT') or old is None):
            raise ValueError('carrier is not available for storage retargeting')
        if any(item.state in ('CARRIED_OUTBOUND','AT_OUTBOUND') or item.pending_robot is not None or item.pending_outbound_robot is not None for item in flow.records.values()):
            raise ValueError('outbound occupancy is unresolved; retry when traffic is known')
        from math import isfinite
        stations={f.id:f for f in flow.map.facilities if f.type=='CHARGING'}
        occupied=set(flow.charging_robots.values())|set(flow.charging_requests.values())
        if occupied and estimated_waits is None:raise ValueError('charger waiting estimates required for occupied queues')
        waits={sid:0.0 for sid in stations} if estimated_waits is None else estimated_waits
        if (not isinstance(waits,dict) or set(waits)!=set(stations) or any(isinstance(value,bool) or not isinstance(value,(int,float)) or not isfinite(value) or value<0 for value in waits.values())
                or any(waits[sid]<=0 for sid in occupied)
                or isinstance(waiting_wh,bool) or not isinstance(waiting_wh,(int,float)) or not isfinite(waiting_wh) or waiting_wh<0):
            raise ValueError('invalid charger waiting estimates or energy budget')
        if occupied:
            from gridfleet.motion import MotionProfile
            step=MotionProfile.build(flow.map.cell_size_meters,config.acceleration,config.deceleration,config.max_speed).duration+config.direction_change_time
            service=2*flow.map.rows*flow.map.cols*step+config.charge_target*config.battery_capacity_wh/config.charging_power*3600
            for sid in occupied:
                count=sum(value==sid for value in flow.charging_requests.values())+sum(value==sid for value in flow.charging_robots.values())
                if waits[sid]+1e-9<count*service:
                    raise ValueError('charger wait estimate is below conservative queue service bound')
        size=flow.map.cell_size_meters;p=old.trajectory.position_at(at);start=(int(p[0]//size),int(p[1]//size))
        if p!=((start[0]+.5)*size,(start[1]+.5)*size) or abs(old.trajectory.velocity_at(at))>1e-10:
            raise ValueError('carrier must be stopped at a cell center')
        projected=[];protected=[]
        for item in flow.records.values():
            if item.cargo_id==cargo_id:continue
            cell=item.cell if item.state=='STORED' else item.reserved_cell
            if cell is not None:projected.append(Stock(item.cargo_id,cell,item.release_time,item.outbound_port))
            if item.reserved_cell is not None:protected.append(ProtectedInbound(item.cargo_id,item.inbound_port,item.reserved_cell))
        blocked_robots={interval.cell for other in table.robot_ids()-{robot} for interval in table.get(other).intervals if interval.end>at}
        def build(path,when):
            return build_trajectory(path,cell_size=size,acceleration=config.acceleration,deceleration=config.deceleration,
                                    max_speed=config.max_speed,direction_change_time=config.direction_change_time,start_time=when)
        excluded={cargo.reserved_cell};last_reason='no candidate considered'
        while True:
            choice=allocate_storage(flow.map,InitialCargo(cargo_id,cargo.release_time,cargo.outbound_port),cargo.inbound_port,tuple(projected),
                protected_inbounds=tuple(protected),batch_size=flow.storage_candidate_batch,max_validator_states=flow.validator_max_states,
                weights=flow.storage_weights,future_inbound_demand=flow.future_inbound_demand,origin=start,excluded_cells=excluded)
            if choice.cell is None:raise ValueError('retarget search found no safe candidate: '+last_reason+'; '+choice.reason)
            excluded.add(choice.cell)
            allowed=frozenset(f.id for f in flow.map.facilities if (f.row,f.col)==start)
            planner=for_task(flow.map,start,choice.cell,loaded=True,inventory=set(flow.inventory),allowed_facilities=allowed)
            planner.update_blocked(add=blocked_robots|{p.reserved_cell for p in protected});path=planner.path()
            if path is None:last_reason='loaded route unavailable';continue
            trajectory=build(path,at);chargers=[]
            for station in flow.map.facilities:
                if station.type!='CHARGING':continue
                goal=(station.row,station.col)
                planner=for_task(flow.map,choice.cell,goal,loaded=False,inventory=set(flow.inventory),allowed_facilities=frozenset({station.id}))
                planner.update_blocked(add=blocked_robots);charge_path=planner.path()
                if charge_path is None:continue
                charge=build(charge_path,trajectory.end_time+config.drop_time)
                try:
                    envelope=coverage(charge,flow.map.rows,flow.map.cols,cell_size=size,
                        half_row=config.robot_length/2+config.safety_margin,half_col=config.robot_width/2+config.safety_margin,
                        time_buffer=config.time_safety_buffer)
                except ValueError:continue
                if any(x.cell in blocked_robots for x in envelope):continue
                wh=trajectory_energy(charge,move_power_w=config.empty_power,idle_power_w=config.idle_power)
                if energy_for(config.idle_power,waits[station.id])>waiting_wh:continue
                inbound_wh=trajectory_energy(trajectory,move_power_w=config.loaded_power,idle_power_w=config.idle_power,
                    operation_power_w=config.lift_drop_power,operation_seconds=config.drop_time)
                remaining=meter.battery.remaining_wh-inbound_wh-wh-waiting_wh
                if remaining<config.energy_reserve*meter.battery.capacity_wh:continue
                charging=max(0,config.charge_target*meter.battery.capacity_wh-remaining)/config.charging_power*3600
                total=(charge.end_time-charge.start_time)+waits[station.id]+charging
                chargers.append((total,station.id,wh))
            if not chargers:last_reason='no protected charger route with sufficient waiting energy';continue
            _,station,wh=min(chargers)
            try:
                plan=self.retarget_carried_inbound(cargo_id,robot,at,cell=choice.cell,trajectory=trajectory,
                    to_charger_wh=wh,waiting_wh=waiting_wh,charger_reachable=True)
            except ValueError as exc:last_reason=str(exc);continue
            return choice,plan,station,wh

    def convert_carried_to_crossdock(self,cargo_id,robot,at,*,trajectory,to_charger_wh,waiting_wh,charger_reachable):
        """Atomically replace a stopped inbound carrier's route after release."""
        clock=self.clock;flow=clock.flow;table=clock.table;timeline=clock.inventory
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        if any(item.pending_drop_until is not None for item in flow.records.values()):
            raise ValueError("storage drop in progress; outbound operation must wait")
        if flow.time!=at or robot not in clock.meters:raise ValueError('world clock or robot mismatch')
        cargo=flow.records[cargo_id];meter=clock.meters[robot]
        if cargo.robot!=robot or meter.state not in ('IDLE','WAIT'):
            raise ValueError('carrier must be stopped and available')
        old_plan=table.get(robot);old_flow=deepcopy(flow.__dict__)
        try:
            plan=flow.convert_carried_to_crossdock(cargo_id,at,trajectory=trajectory,table=table,
                battery=meter.battery,config=meter.config,to_charger_wh=to_charger_wh,waiting_wh=waiting_wh,charger_reachable=charger_reachable)
            future=tuple(CellInterval(x.cell,max(at,x.start),x.end) for x in plan.intervals if x.end>at)
            if timeline.conflicts(future,loaded=True):raise ValueError('cross-dock path intersects projected inventory')
            return plan
        except Exception:
            if old_plan is not None:table._plans[robot]=old_plan
            flow.__dict__.clear();flow.__dict__.update(old_flow)
            raise

    def delay_carried_route_at_stop(self,robot,at,delay,*,to_charger_wh,waiting_wh,charger_reachable):
        """Atomically reserve a bounded wait and continuation for carried cargo.

        The cargo remains on the same robot and keeps its existing destination.
        Callers must replace stale execution events using the returned version.
        """
        from dataclasses import replace
        from math import isfinite
        from gridfleet.motion import Trajectory
        clock=self.clock;flow=clock.flow;table=clock.table;timeline=clock.inventory
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        if (flow.time!=at or robot not in clock.meters or robot not in flow.carriers
                or robot in flow.busy_robots or robot in flow.charging_robots
                or isinstance(delay,bool) or not isinstance(delay,(int,float)) or not isfinite(delay) or delay<=0):
            raise ValueError("bounded wait requires an available carrier and positive duration")
        cargo=flow.records[flow.carriers[robot]];meter=clock.meters[robot];config=meter.config;old=table.get(robot)
        if old is None or old.effective_time>at or old.locked_until>at or meter.state not in ("IDLE","WAIT") or abs(old.trajectory.velocity_at(at))>1e-10:
            raise ValueError("loaded wait requires an unlocked full stop")
        if any(segment.start_time<at<segment.end_time for segment in old.trajectory.segments):
            raise ValueError("cannot replace an active motion segment")
        if old.half_row<max(config.robot_length,config.pallet_length)/2+config.safety_margin or old.half_col<max(config.robot_width,config.pallet_width)/2+config.safety_margin:
            raise ValueError("carrier reservation has an inadequate loaded envelope")
        remaining=tuple(segment for segment in old.trajectory.segments if segment.end_time>at)
        if not remaining or any(segment.start_time<at for segment in remaining):
            raise ValueError("no remaining loaded route to delay")
        point=old.trajectory.position_at(at);size=flow.map.cell_size_meters
        start=(int(point[0]//size),int(point[1]//size))
        if cargo.state=="CARRIED_INBOUND" and cargo.reserved_cell is not None:
            target=cargo.reserved_cell
        elif cargo.state=="CARRIED_OUTBOUND":
            outlet=next(f for f in flow.map.facilities if f.id==cargo.outbound_port);target=(outlet.row,outlet.col)
        else:raise ValueError("carrier has no preserved destination")
        if old.trajectory.position_at(old.trajectory.end_time)!=((target[0]+.5)*size,(target[1]+.5)*size):
            raise ValueError("existing route does not reach the cargo destination")
        delayed=Trajectory(tuple(replace(segment,start_time=segment.start_time+delay) for segment in remaining),point,at)
        validate_kinematics(delayed,config)
        required=trajectory_energy(delayed,move_power_w=config.loaded_power,idle_power_w=config.idle_power,
                                   operation_power_w=config.lift_drop_power,operation_seconds=config.drop_time)
        if not meter.battery.can_accept(required,to_charger_wh,waiting_wh,config.energy_reserve,charger_reachable=charger_reachable):
            raise ValueError("energy budget does not permit loaded waiting and delivery")
        blocked=set(flow.inventory)|{cell for cell,owner in flow.reservations.items() if owner!=cargo.cargo_id}
        blocked.update((r,c) for r,row in enumerate(flow.map.grid) for c,kind in enumerate(row)
                       if kind=="X" or (kind in "IOC" and (r,c) not in (start,target)))
        proposal=table.propose_at_stop(robot,delayed,at,blocked_cells=blocked,half_row=old.half_row,half_col=old.half_col)
        future=tuple(CellInterval(x.cell,max(at,x.start),x.end) for x in proposal.intervals if x.end>at)
        if timeline.conflicts(future,loaded=True):raise ValueError("delayed loaded route intersects projected inventory")
        return table.commit_proposal(proposal,blocked_cells=blocked)

    def replan_carried_at_stop(self,robot,at,*,to_charger_wh,waiting_wh,charger_reachable,extra_blocked=frozenset()):
        """Reserve a D* Lite route to the unchanged destination at a real stop.

        The caller must protect other vehicles and supply conservative charger
        and waiting budgets; this transaction does not select those budgets.
        """
        from gridfleet.dstar import for_task
        from gridfleet.inventory_time import PalletInterval
        from gridfleet.motion import build_trajectory
        clock=self.clock;flow=clock.flow;table=clock.table;timeline=clock.inventory
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        if (flow.time!=at or robot not in clock.meters or robot not in flow.carriers
                or robot in flow.busy_robots or robot in flow.charging_robots):
            raise ValueError("loaded replan requires an available carrier")
        cargo=flow.records[flow.carriers[robot]];meter=clock.meters[robot];config=meter.config;old=table.get(robot)
        if (old is None or old.effective_time>at or old.locked_until>at or meter.state not in ("IDLE","WAIT")
                or abs(old.trajectory.velocity_at(at))>1e-10 or any(s.start_time<at<s.end_time for s in old.trajectory.segments)):
            raise ValueError("loaded replan requires an unlocked full stop")
        if cargo.pending_drop_until is not None or cargo.pending_delivery_until is not None:
            raise ValueError("atomic cargo operation prevents replanning")
        if old.half_row<max(config.robot_length,config.pallet_length)/2+config.safety_margin or old.half_col<max(config.robot_width,config.pallet_width)/2+config.safety_margin:
            raise ValueError("carrier reservation has an inadequate loaded envelope")
        size=flow.map.cell_size_meters;point=old.trajectory.position_at(at);start=(int(point[0]//size),int(point[1]//size))
        if point!=((start[0]+.5)*size,(start[1]+.5)*size):raise ValueError("loaded replan requires a cell-centered stop")
        if cargo.state=="CARRIED_INBOUND" and cargo.reserved_cell is not None:
            target=cargo.reserved_cell
            if flow.reservations.get(target)!=cargo.cargo_id:raise ValueError("inbound storage reservation is stale")
        elif cargo.state=="CARRIED_OUTBOUND":
            outlet=next(f for f in flow.map.facilities if f.id==cargo.outbound_port);target=(outlet.row,outlet.col)
            if flow.outbound_active[cargo.outbound_port] is not None:raise ValueError("outbound port is occupied")
        else:raise ValueError("carrier has no preserved destination")
        if old.trajectory.position_at(old.trajectory.end_time)!=((target[0]+.5)*size,(target[1]+.5)*size):
            raise ValueError("existing route does not reach the cargo destination")
        if (not isinstance(extra_blocked,(set,frozenset)) or any(not isinstance(cell,tuple) or len(cell)!=2
                or any(type(x) is not int for x in cell) or not (0<=cell[0]<flow.map.rows and 0<=cell[1]<flow.map.cols)
                for cell in extra_blocked)):
            raise ValueError("invalid additional blocked cells")
        allowed=frozenset(f.id for f in flow.map.facilities if (f.row,f.col) in (start,target))
        blocked=set(extra_blocked)|{cell for cell,owner in flow.reservations.items() if owner!=cargo.cargo_id}
        planner=for_task(flow.map,start,target,loaded=True,inventory=set(flow.inventory),allowed_facilities=allowed)
        planner.update_blocked(add=blocked);path=planner.path()
        if path is None or len(path)<2:raise ValueError("no safe loaded route to the unchanged destination")
        trajectory=build_trajectory(path,cell_size=size,acceleration=config.acceleration,deceleration=config.deceleration,
                                    max_speed=config.max_speed,direction_change_time=config.direction_change_time,start_time=at)
        required=trajectory_energy(trajectory,move_power_w=config.loaded_power,idle_power_w=config.idle_power,
                                   operation_power_w=config.lift_drop_power,operation_seconds=config.drop_time)
        if not meter.battery.can_accept(required,to_charger_wh,waiting_wh,config.energy_reserve,charger_reachable=charger_reachable):
            raise ValueError("energy budget does not permit loaded replanning")
        forbidden=set(flow.inventory)|blocked
        forbidden.update((r,c) for r,row in enumerate(flow.map.grid) for c,kind in enumerate(row)
                         if kind=="X" or (kind in "IOC" and (r,c) not in (start,target)))
        proposal=table.propose_at_stop(robot,trajectory,at,blocked_cells=forbidden,half_row=old.half_row,half_col=old.half_col)
        try:
            future=tuple(CellInterval(x.cell,max(at,x.start),x.end) for x in proposal.intervals if x.end>at)
            if timeline.conflicts(future,loaded=True):raise ValueError("replanned loaded route intersects projected inventory")
            if cargo.state=="CARRIED_INBOUND":
                trial=timeline.copy_for_projection();trial.add(PalletInterval(cargo.cargo_id,target,trajectory.end_time+config.drop_time))
                for other in table.robot_ids()-{robot}:
                    if (cargo.cargo_id,target) in trial.conflicts(table.get(other).intervals,loaded=True):
                        raise ValueError("replanned storage conflicts with another vehicle reservation")
            try:return table.commit_proposal(proposal,blocked_cells=forbidden)
            except Exception:
                table._plans[robot]=old
                raise
        finally:table._pending.pop(id(proposal),None)

    def stop_after_current_segment(self,robot,at,*,minimums):
        """Conservatively preempt at the next existing full stop.

        The original reservation remains committed while the vehicle completes
        its current segment. If the resulting indefinite stop is unsafe, no
        state changes are made. This is not an emergency-braking controller.
        """
        from gridfleet.motion import Trajectory
        clock=self.clock;flow=clock.flow;table=clock.table;timeline=clock.inventory
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        if flow.time!=at or robot not in clock.meters:raise ValueError('world clock or robot mismatch')
        meter=clock.meters[robot];old=table.get(robot)
        if old is None or at<old.locked_until or robot in flow.busy_robots or robot in flow.charging_robots:
            raise ValueError('operation lock or unavailable robot prevents preemption')
        loaded=robot in flow.carriers
        if meter.state!=('LOADED_MOVE' if loaded else 'EMPTY_MOVE'):
            raise ValueError('preemption requires the actual moving state')
        active=[s for s in old.trajectory.segments if s.start_time<=at<s.end_time]
        if len(active)!=1 or abs(old.trajectory.velocity_at(at))<=1e-10:
            raise ValueError('preemption requires nonzero motion within one segment')
        stop=active[0].end_time;point=old.trajectory.position_at(stop)
        proposal=table.propose_at_stop(robot,Trajectory((),point,stop),stop,half_row=old.half_row,half_col=old.half_col)
        future=tuple(CellInterval(x.cell,max(stop,x.start),x.end) for x in proposal.intervals if x.end>stop)
        if timeline.conflicts(future,loaded=loaded):raise ValueError('safe stop intersects projected inventory')
        clock.advance(at,stop,minimums=minimums)
        previous=table.get(robot);old_flow=deepcopy(flow.__dict__);old_meter=deepcopy(meter.__dict__)
        try:
            plan=table.commit_proposal(proposal);meter.transition('IDLE',stop)
            if robot in flow.outbound_claims:
                flow.records[flow.outbound_claims[robot]].claimed_outbound_version=plan.version
            if robot in flow.inbound_claims:
                flow.records[flow.inbound_claims[robot]].claimed_inbound_version=plan.version
            flow.validate();return plan
        except Exception:
            table._plans[robot]=previous;flow.__dict__.clear();flow.__dict__.update(old_flow)
            meter.__dict__.clear();meter.__dict__.update(old_meter)
            raise

    def propose_inbound_trip(self,cargo_id,robot,at,*,to_charger_wh,waiting_wh,charger_reachable,extra_blocked=frozenset(),crossdock=False):
        """Preflight a full optimized inbound path without assigning or reserving cargo.

        This is a feasibility proposal, not an inbound claim. A future dispatcher
        must atomically recheck and commit cargo and storage ownership before use.
        """
        from gridfleet.dstar import for_task
        from gridfleet.motion import Trajectory,build_trajectory
        clock=self.clock;flow=clock.flow;table=clock.table;timeline=clock.inventory
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        if flow.time!=at or robot not in clock.meters or cargo_id not in flow.records:
            raise ValueError("inbound proposal world, robot or cargo mismatch")
        cargo=flow.records[cargo_id];meter=clock.meters[robot];config=meter.config;old=table.get(robot)
        if table.time_buffer<config.time_safety_buffer or table.half_row<config.robot_length/2+config.safety_margin or table.half_col<config.robot_width/2+config.safety_margin:
            raise ValueError("reservation safety envelope does not match scenario")
        if type(crossdock) is not bool or cargo.state!="AT_INBOUND" or cargo.pending_robot is not None or cargo.pending_inbound_robot is not None or cargo.claimed_inbound_robot is not None:
            raise ValueError("cargo is unavailable for inbound proposal")
        if crossdock and at<cargo.release_time:
            raise ValueError("direct cross-dock requires released cargo")
        if not crossdock and at>=cargo.release_time:
            raise ValueError("cargo requires cross-dock consideration")
        if crossdock and (flow.outbound_active[cargo.outbound_port] is not None or any(x.pending_delivery_until is not None and x.outbound_port==cargo.outbound_port for x in flow.records.values())):
            raise ValueError("outbound port is unavailable")
        if old is None or robot in flow.carriers or robot in flow.busy_robots or robot in flow.charging_robots or robot in flow.outbound_claims or robot in flow.inbound_claims or robot in flow.charging_requests or meter.state not in ("IDLE","WAIT"):
            raise ValueError("robot is not idle and empty")
        if not isinstance(extra_blocked,(set,frozenset)) or any(not isinstance(cell,tuple) or len(cell)!=2 or any(type(v) is not int for v in cell) or not (0<=cell[0]<flow.map.rows and 0<=cell[1]<flow.map.cols) for cell in extra_blocked):
            raise ValueError("invalid additional blocked cells")
        allocation=None
        if crossdock:
            outlet=next(f for f in flow.map.facilities if f.id==cargo.outbound_port);target=(outlet.row,outlet.col)
        elif cargo.reserved_cell is None:
            allocation=flow._allocation(cargo)
            if allocation.cell is None:raise ValueError("storage optimization found no candidate: "+allocation.reason)
            target=allocation.cell
        else:target=cargo.reserved_cell
        source=next(f for f in flow.map.facilities if f.id==cargo.inbound_port);origin=(source.row,source.col)
        size=flow.map.cell_size_meters;position=old.trajectory.position_at(at);start=(int(position[0]//size),int(position[1]//size))
        if position!=((start[0]+.5)*size,(start[1]+.5)*size) or abs(old.trajectory.velocity_at(at))>1e-10:
            raise ValueError("robot must be stopped at a cell center")
        allowed=frozenset(f.id for f in flow.map.facilities if (f.row,f.col) in (start,origin))
        empty_path=self._preflight_path(flow.map,start,origin,loaded=False,inventory=set(flow.inventory),
                                        allowed=allowed,extra_blocked=extra_blocked)
        blocked_cargo=set(flow.inventory)|{cell for cell,owner in flow.reservations.items() if owner!=cargo_id}
        loaded_path=self._preflight_path(flow.map,origin,target,loaded=True,inventory=blocked_cargo,
                                        allowed=frozenset({source.id,cargo.outbound_port}) if crossdock else frozenset({source.id}),
                                        extra_blocked=extra_blocked)
        if empty_path is None or loaded_path is None:raise ValueError("empty or loaded path unavailable")
        def build(path,when):return build_trajectory(path,cell_size=size,acceleration=config.acceleration,deceleration=config.deceleration,max_speed=config.max_speed,direction_change_time=config.direction_change_time,start_time=when)
        approach=build(empty_path,at);pickup=approach.end_time+config.lift_time
        loaded_move=build(loaded_path,approach.end_time+max(config.lift_time,config.direction_change_time))
        trajectory=Trajectory(approach.segments+loaded_move.segments,approach.initial,at);validate_kinematics(trajectory,config)
        bound=trajectory_energy(trajectory,move_power_w=max(config.empty_power,config.loaded_power),idle_power_w=max(config.idle_power,config.lift_drop_power),operation_power_w=config.lift_drop_power,operation_seconds=config.drop_time)
        if crossdock:
            approach_wh=trajectory_energy(approach,move_power_w=config.empty_power,idle_power_w=config.idle_power)
            crossdock_wh=energy_for(max(config.loaded_power,config.idle_power),loaded_move.end_time-approach.end_time)+energy_for(config.lift_drop_power,config.lift_time+config.drop_time)
            bound=max(bound,approach_wh+crossdock_wh)
        if not meter.battery.can_accept(bound,to_charger_wh,waiting_wh,config.energy_reserve,charger_reachable=charger_reachable):
            raise ValueError("energy budget does not permit inbound trip")
        allowed_cells={(f.row,f.col) for f in flow.map.facilities if (f.row,f.col) in (start,origin,target)}
        forbidden={(r,c) for r,row in enumerate(flow.map.grid) for c,k in enumerate(row) if k=="X" or (k in "IOC" and (r,c) not in allowed_cells)}|set(extra_blocked)
        half_row=max(config.robot_length,config.pallet_length)/2+config.safety_margin
        half_col=max(config.robot_width,config.pallet_width)/2+config.safety_margin
        proposal=table.propose_at_stop(robot,trajectory,at,blocked_cells=forbidden,half_row=half_row,half_col=half_col)
        future=tuple(CellInterval(x.cell,max(pickup,x.start),x.end) for x in proposal.intervals if x.end>pickup)
        if timeline.conflicts(future,loaded=True):raise ValueError("loaded path intersects projected inventory")
        if any(x.cell in {cell for cell,owner in flow.reservations.items() if owner!=cargo_id} for x in future):
            raise ValueError("loaded path intersects another reserved storage cell")
        placement=trajectory.end_time+config.drop_time
        if not crossdock and any(interval.cell==target and interval.end>placement for other in table.robot_ids() if other!=robot for interval in table.get(other).intervals):
            raise ValueError("future storage conflicts with another vehicle reservation")
        key=id(proposal);owner=weakref.ref(self)
        def forget(ref):
            instance=owner()
            if instance is not None:instance._inbound_offers.pop(key,None)
        self._inbound_offers[key]=(weakref.ref(proposal,forget),cargo_id,robot,at,target,pickup,bound,to_charger_wh,waiting_wh,charger_reachable,crossdock)
        return proposal,allocation,target,approach.end_time,pickup,bound

    def commit_inbound_trip(self,proposal,at):
        """Atomically claim the inbound head, optimized cell and full route."""
        clock=self.clock;flow=clock.flow;table=clock.table;timeline=clock.inventory
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        offer=self._inbound_offers.get(id(proposal))
        if offer is None or offer[0]() is not proposal:raise ValueError("unknown inbound trip proposal")
        _,cid,robot,offered_at,target,pickup,bound,to_charger_wh,waiting_wh,reachable,crossdock=offer
        if at!=offered_at or flow.time!=at or robot not in clock.meters:raise ValueError("inbound trip proposal is stale")
        cargo=flow.records[cid];meter=clock.meters[robot]
        if (cargo.state!="AT_INBOUND" or cargo.claimed_inbound_robot is not None or cargo.pending_robot is not None
                or cargo.pending_inbound_robot is not None or (crossdock and at<cargo.release_time) or (not crossdock and at>=cargo.release_time)):
            raise ValueError("inbound cargo unavailable or requires cross-dock reconsideration")
        if (robot in flow.inbound_claims or robot in flow.outbound_claims or robot in flow.busy_robots or robot in flow.carriers
                or robot in flow.charging_robots or robot in flow.charging_requests or meter.state not in ("IDLE","WAIT")):
            raise ValueError("inbound robot is no longer available")
        if crossdock:
            if (cargo.reserved_cell is not None and flow.reservations.get(cargo.reserved_cell)!=cid) or flow.outbound_active[cargo.outbound_port] is not None or any(x.pending_delivery_until is not None and x.outbound_port==cargo.outbound_port for x in flow.records.values()):
                raise ValueError("cross-dock target or cargo reservation changed")
        elif cargo.reserved_cell is None:
            allocation=flow._allocation(cargo)
            if allocation.cell!=target:raise ValueError("optimized storage choice changed since proposal")
        elif cargo.reserved_cell!=target or flow.reservations.get(target)!=cid:
            raise ValueError("inbound storage reservation changed since proposal")
        if not meter.battery.can_accept(bound,to_charger_wh,waiting_wh,meter.config.energy_reserve,charger_reachable=reachable):
            raise ValueError("inbound energy budget changed")
        future=tuple(CellInterval(x.cell,max(pickup,x.start),x.end) for x in proposal.intervals if x.end>pickup)
        if timeline.conflicts(future,loaded=True):raise ValueError("inbound path now conflicts with inventory")
        if any(x.cell in {cell for cell,owner in flow.reservations.items() if owner!=cid} for x in future):
            raise ValueError("inbound path now conflicts with another storage reservation")
        placement=proposal.trajectory.end_time+meter.config.drop_time
        if not crossdock and any(interval.cell==target and interval.end>placement for other in table.robot_ids() if other!=robot for interval in table.get(other).intervals):
            raise ValueError("future storage now conflicts with another vehicle reservation")
        trial=deepcopy(flow);item=trial.records[cid]
        if not crossdock:item.reserved_cell=target;trial.reservations[target]=cid
        item.claimed_inbound_direct=crossdock
        item.claimed_inbound_robot=robot;item.claimed_inbound_version=proposal.expected_version+1
        trial.inbound_claims[robot]=cid;trial.validate()
        old_plan=table.get(robot);old_flow=deepcopy(flow.__dict__)
        try:
            plan=table.commit_proposal(proposal)
            if not crossdock:cargo.reserved_cell=target;flow.reservations[target]=cid
            cargo.claimed_inbound_direct=crossdock
            cargo.claimed_inbound_robot=robot;cargo.claimed_inbound_version=plan.version;flow.inbound_claims[robot]=cid
            flow.validate();self._inbound_offers.pop(id(proposal),None)
            return plan
        except Exception:
            if old_plan is not None:table._plans[robot]=old_plan
            flow.__dict__.clear();flow.__dict__.update(old_flow)
            raise

    def cancel_inbound_claim(self,cargo_id,robot,at,*,expected_version):
        """At a safe stop release an unpicked inbound head and its cell."""
        from gridfleet.motion import Trajectory
        clock=self.clock;flow=clock.flow;table=clock.table
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        if flow.time!=at or robot not in clock.meters:raise ValueError("world clock or robot mismatch")
        cargo=flow.records[cargo_id];meter=clock.meters[robot];old=table.get(robot)
        if (cargo.claimed_inbound_robot!=robot or flow.inbound_claims.get(robot)!=cargo_id or old is None
                or old.version!=expected_version or meter.state not in ("IDLE","WAIT")):
            raise ValueError("inbound claim is absent, stale or moving")
        if abs(old.trajectory.velocity_at(at))>1e-10:raise ValueError("inbound claim cancellation requires a full stop")
        point=old.trajectory.position_at(at)
        proposal=table.propose_at_stop(robot,Trajectory((),point,at),at,half_row=old.half_row,half_col=old.half_col)
        old_flow=deepcopy(flow.__dict__)
        try:
            plan=table.commit_proposal(proposal)
            del flow.inbound_claims[robot]
            if cargo.reserved_cell is not None:del flow.reservations[cargo.reserved_cell]
            cargo.claimed_inbound_robot=None;cargo.claimed_inbound_version=None;cargo.claimed_inbound_direct=False;cargo.reserved_cell=None
            flow.validate();return plan
        except Exception:
            table._plans[robot]=old;flow.__dict__.clear();flow.__dict__.update(old_flow)
            raise

    def propose_outbound_trip(self,cargo_id,robot,at,*,to_charger_wh,waiting_wh,charger_reachable,extra_blocked=frozenset()):
        """Preflight an entire empty-approach/lift/loaded-outbound trajectory.

        The returned proposal does not claim the cargo or start a task. A future
        multi-robot scheduler must commit the reservation and cargo claim in a
        single-writer transaction, and must still check charging availability.
        """
        from gridfleet.dstar import for_task
        from gridfleet.motion import Trajectory,build_trajectory
        clock=self.clock;flow=clock.flow;table=clock.table;timeline=clock.inventory
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        if flow.time!=at or robot not in clock.meters:raise ValueError('world clock or robot mismatch')
        cargo=flow.records[cargo_id];meter=clock.meters[robot];config=meter.config;old=table.get(robot)
        if table.time_buffer<config.time_safety_buffer or table.half_row<config.robot_length/2+config.safety_margin or table.half_col<config.robot_width/2+config.safety_margin:
            raise ValueError('reservation safety envelope does not match scenario')
        if cargo.state!='STORED' or cargo.pending_outbound_robot is not None or cargo.claimed_outbound_robot is not None or at<cargo.release_time:
            raise ValueError('cargo is not released and available')
        if old is None or robot in flow.carriers or robot in flow.busy_robots or robot in flow.charging_robots or robot in flow.outbound_claims or robot in flow.inbound_claims or robot in flow.charging_requests or meter.state not in ('IDLE','WAIT'):
            raise ValueError('robot is not idle and empty')
        if flow.outbound_active[cargo.outbound_port] is not None or any(x.pending_delivery_until is not None and x.outbound_port==cargo.outbound_port for x in flow.records.values()):
            raise ValueError('outbound port unavailable')
        if not isinstance(extra_blocked,(set,frozenset)) or any(not isinstance(cell,tuple) or len(cell)!=2 or any(type(v) is not int for v in cell) or not (0<=cell[0]<flow.map.rows and 0<=cell[1]<flow.map.cols) for cell in extra_blocked):
            raise ValueError('invalid additional blocked cells')
        size=flow.map.cell_size_meters;position=old.trajectory.position_at(at);start=(int(position[0]//size),int(position[1]//size))
        center=((start[0]+.5)*size,(start[1]+.5)*size)
        if position!=center or abs(old.trajectory.velocity_at(at))>1e-10:raise ValueError('robot must be stopped at a cell center')
        outlet=next(f for f in flow.map.facilities if f.id==cargo.outbound_port);target=(outlet.row,outlet.col)
        allowed_empty=frozenset(f.id for f in flow.map.facilities if (f.row,f.col) in (start,cargo.cell))
        empty_path=self._preflight_path(flow.map,start,cargo.cell,loaded=False,inventory=set(flow.inventory),
                                        allowed=allowed_empty,extra_blocked=extra_blocked)
        loaded_path=self._preflight_path(flow.map,cargo.cell,target,loaded=True,inventory=set(flow.inventory),
                                         allowed=frozenset({outlet.id}),extra_blocked=extra_blocked,handling=cargo.cell)
        if empty_path is None or loaded_path is None:raise ValueError('empty or loaded path unavailable')
        def build(path,when):return build_trajectory(path,cell_size=size,acceleration=config.acceleration,deceleration=config.deceleration,max_speed=config.max_speed,direction_change_time=config.direction_change_time,start_time=when)
        approach=build(empty_path,at);pickup=approach.end_time+config.lift_time
        loaded_move=build(loaded_path,approach.end_time+max(config.lift_time,config.direction_change_time))
        trajectory=Trajectory(approach.segments+loaded_move.segments,approach.initial,at);validate_kinematics(trajectory,config)
        bound=trajectory_energy(trajectory,move_power_w=max(config.empty_power,config.loaded_power),idle_power_w=max(config.idle_power,config.lift_drop_power),operation_power_w=config.lift_drop_power,operation_seconds=config.drop_time)
        if not meter.battery.can_accept(bound,to_charger_wh,waiting_wh,config.energy_reserve,charger_reachable=charger_reachable):raise ValueError('energy budget does not permit outbound trip')
        allowed_cells={(f.row,f.col) for f in flow.map.facilities if (f.row,f.col) in (start,target)}
        forbidden={(r,c) for r,row in enumerate(flow.map.grid) for c,k in enumerate(row) if k=='X' or (k in 'IOC' and (r,c) not in allowed_cells)}
        forbidden.update(extra_blocked)
        half_row=max(config.robot_length,config.pallet_length)/2+config.safety_margin
        half_col=max(config.robot_width,config.pallet_width)/2+config.safety_margin
        proposal=table.propose_at_stop(robot,trajectory,at,blocked_cells=forbidden,half_row=half_row,half_col=half_col)
        future=tuple(CellInterval(x.cell,max(pickup,x.start),x.end) for x in proposal.intervals if x.end>pickup)
        if timeline.conflicts_after_pickup(future,cargo_id,pickup):raise ValueError('loaded path intersects projected inventory')
        key=id(proposal);owner=weakref.ref(self)
        def forget(ref):
            instance=owner()
            if instance is not None:instance._outbound_offers.pop(key,None)
        self._outbound_offers[key]=(weakref.ref(proposal,forget),cargo_id,robot,at,cargo.cell,pickup,bound,to_charger_wh,waiting_wh,charger_reachable)
        return proposal,approach.end_time,pickup,bound

    def commit_outbound_trip(self,proposal,at):
        """Atomically claim one stationary cargo and its full vehicle proposal."""
        clock=self.clock;flow=clock.flow;table=clock.table;timeline=clock.inventory
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        offer=self._outbound_offers.get(id(proposal))
        if offer is None or offer[0]() is not proposal:raise ValueError('unknown outbound trip proposal')
        _,cargo_id,robot,offered_at,cell,pickup,bound,to_charger_wh,waiting_wh,reachable=offer
        if at!=offered_at or flow.time!=at or robot not in clock.meters:raise ValueError('outbound trip proposal is stale')
        cargo=flow.records[cargo_id];meter=clock.meters[robot]
        if cargo.state!='STORED' or cargo.cell!=cell or cargo.claimed_outbound_robot is not None or cargo.pending_outbound_robot is not None or at<cargo.release_time:
            raise ValueError('outbound cargo is no longer available')
        if robot in flow.outbound_claims or robot in flow.inbound_claims or robot in flow.busy_robots or robot in flow.carriers or robot in flow.charging_robots or robot in flow.charging_requests or meter.state not in ('IDLE','WAIT'):
            raise ValueError('outbound robot is no longer available')
        if flow.outbound_active[cargo.outbound_port] is not None or any(x.pending_delivery_until is not None and x.outbound_port==cargo.outbound_port for x in flow.records.values()):
            raise ValueError('outbound port is no longer available')
        if not meter.battery.can_accept(bound,to_charger_wh,waiting_wh,meter.config.energy_reserve,charger_reachable=reachable):
            raise ValueError('outbound energy budget changed')
        projected=timeline.copy_for_projection();projected.advance_to(pickup);projected.close_on_pickup(cargo_id,pickup)
        future=tuple(CellInterval(x.cell,max(pickup,x.start),x.end) for x in proposal.intervals if x.end>pickup)
        if projected.conflicts(future,loaded=True):raise ValueError('outbound path now conflicts with inventory')
        old_plan=table.get(robot);old_flow=deepcopy(flow.__dict__)
        try:
            plan=table.commit_proposal(proposal)
            cargo.claimed_outbound_robot=robot;cargo.claimed_outbound_version=plan.version;flow.outbound_claims[robot]=cargo_id
            flow.validate();self._outbound_offers.pop(id(proposal),None)
            return plan
        except Exception:
            if old_plan is not None:table._plans[robot]=old_plan
            flow.__dict__.clear();flow.__dict__.update(old_flow)
            raise

    def cancel_outbound_claim(self,cargo_id,robot,at,*,expected_version):
        """Release an unpicked claim only at a safe, continuously reserved stop."""
        from gridfleet.motion import Trajectory
        clock=self.clock;flow=clock.flow;table=clock.table
        clock._check_clocks(at);clock._check_inventory(at);flow.validate()
        if flow.time!=at or robot not in clock.meters:raise ValueError('world clock or robot mismatch')
        cargo=flow.records[cargo_id];meter=clock.meters[robot];old=table.get(robot)
        if cargo.claimed_outbound_robot!=robot or flow.outbound_claims.get(robot)!=cargo_id or old is None or old.version!=expected_version or meter.state not in ('IDLE','WAIT'):
            raise ValueError('outbound claim is absent, stale or moving')
        if abs(old.trajectory.velocity_at(at))>1e-10:raise ValueError('outbound claim cancellation requires a full stop')
        point=old.trajectory.position_at(at)
        proposal=table.propose_at_stop(robot,Trajectory((),point,at),at,half_row=old.half_row,half_col=old.half_col)
        old_flow=deepcopy(flow.__dict__)
        try:
            plan=table.commit_proposal(proposal)
            del flow.outbound_claims[robot];cargo.claimed_outbound_robot=None;cargo.claimed_outbound_version=None
            flow.validate();return plan
        except Exception:
            table._plans[robot]=old;flow.__dict__.clear();flow.__dict__.update(old_flow)
            raise
