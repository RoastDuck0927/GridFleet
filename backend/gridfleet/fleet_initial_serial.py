"""Restricted fleet selection: one initial-stock task active at a time.

This is a safety-first integration step, not concurrent fleet dispatch. Idle
vehicles are stationary obstacles. Automatic charging and relocation of idle
blockers are deliberately not provided by this runner.
"""
from gridfleet.assignment import FeasibleEdge,WaitingTask,fair_hungarian,fair_nearest
from gridfleet.dstar import for_task
from gridfleet.energy import charge_required,energy_for,trajectory_energy
from gridfleet.initialize import InitializedWorld
from gridfleet.motion import Trajectory,build_trajectory
from gridfleet.motion_execution import MotionExecution
from gridfleet.operation_execution import OperationExecution
from gridfleet.priority import task_priority
from gridfleet.serial_initial_dispatch import SerialInitialDispatcher
from gridfleet.shared_execution import SharedExecution
from gridfleet.workload_events import WorkloadEvents
from gridfleet.world_transactions import WorldTransactions

class FleetInitialSerialDispatcher:
    def __init__(self,initialized: InitializedWorld,*,allow_low_soc=False,allow_inbound=False):
        if not isinstance(initialized,InitializedWorld):raise ValueError('optimized initialized world required')
        world=initialized.clock;scenario=initialized.scenario;work=scenario.workload
        if type(allow_inbound) is not bool or (work.inbound and not allow_inbound) or (not work.initial and not (allow_inbound and work.inbound)) or not world.meters or {x.cargo_id for x in initialized.layout.stocks}!=set(work.initial):
            raise ValueError('runner requires optimized initial inventory or explicitly enabled inbound orders')
        if type(allow_low_soc) is not bool or world.flow.time!=0 or any(m.state!='IDLE' or (not allow_low_soc and charge_required(m.battery,m.config.charge_low)) for m in world.meters.values()):
            raise ValueError('fresh, idle, adequately charged robots required')
        self.clock=world;self.config=scenario.config;self.weights=scenario.algorithms.priority_weights
        self.robots=tuple(sorted(world.meters));self.floors={r:(m.config.energy_reserve if allow_low_soc else max(m.config.energy_reserve,m.config.charge_low))*m.battery.capacity_wh for r,m in world.meters.items()}
        self.runner=SharedExecution(world,[],minimums=self.floors,continue_after_lift=True)
        self.workload_events=WorkloadEvents(self.runner,work);self.tx=WorldTransactions(world)
        self.active=None;self.assignments=[];self.paths={r:[] for r in self.robots}
        self.initial_positions={r:world.table.get(r).trajectory.initial for r in self.robots}
        self.runner.add_after_batch(self._dispatch)
        self.runner.schedule_action(0,20,lambda world,at,runner:None)
    def _cell(self,robot,at):
        plan=self.clock.table.get(robot);size=self.clock.flow.map.cell_size_meters
        p=plan.trajectory.position_at(at);cell=(int(p[0]//size),int(p[1]//size))
        center=((cell[0]+.5)*size,(cell[1]+.5)*size)
        if p!=center or abs(plan.trajectory.velocity_at(at))>1e-10:raise ValueError('idle robot must occupy a stopped cell center')
        return cell
    def _blocked(self,robot,at):return {self._cell(other,at) for other in self.robots if other!=robot}
    def _path(self,start,target,*,loaded,inventory,blocked,allowed,handling=None):
        planner=for_task(self.clock.flow.map,start,target,loaded=loaded,inventory=inventory,allowed_facilities=allowed,handling_cargo_cell=handling)
        planner.update_blocked(add=blocked)
        return planner.path()
    def _build(self,path,at):
        c=self.config
        return build_trajectory(path,cell_size=self.clock.flow.map.cell_size_meters,acceleration=c.acceleration,deceleration=c.deceleration,
              max_speed=c.max_speed,direction_change_time=c.direction_change_time,start_time=at)
    def _charger_energy(self,robot,start,at,blocked):
        c=self.config;choices=[]
        for station in self.clock.flow.map.facilities:
            if station.type!='CHARGING':continue
            goal=(station.row,station.col)
            allowed=frozenset(f.id for f in self.clock.flow.map.facilities if (f.row,f.col) in (start,goal))
            path=self._path(start,goal,loaded=False,inventory=set(self.clock.flow.inventory),blocked=blocked,allowed=allowed)
            if path is None:continue
            tr=self._build(path,at);wh=trajectory_energy(tr,move_power_w=c.empty_power,idle_power_w=c.idle_power)
            choices.append((wh,station.id))
        return None if not choices else min(choices)[0]
    def _candidate(self,robot,cargo,at):
        c=self.config;flow=self.clock.flow;blocked=self._blocked(robot,at);start=self._cell(robot,at)
        outlet=next(f for f in flow.map.facilities if f.id==cargo.outbound_port);goal=(outlet.row,outlet.col)
        allowed=frozenset(f.id for f in flow.map.facilities if (f.row,f.col) in (start,cargo.cell))
        empty=self._path(start,cargo.cell,loaded=False,inventory=set(flow.inventory),blocked=blocked,allowed=allowed)
        loaded=self._path(cargo.cell,goal,loaded=True,inventory=set(flow.inventory),blocked=blocked,allowed=frozenset({outlet.id}),handling=cargo.cell)
        if empty is None or loaded is None:return None
        approach=self._build(empty,at);move=self._build(loaded,approach.end_time+c.lift_time)
        charger=self._charger_energy(robot,goal,move.end_time+c.drop_time,blocked)
        if charger is None:return None
        empty_wh=trajectory_energy(approach,move_power_w=c.empty_power,idle_power_w=c.idle_power)
        loaded_wh=trajectory_energy(move,move_power_w=c.loaded_power,idle_power_w=c.idle_power)
        task_wh=empty_wh+loaded_wh+energy_for(c.lift_drop_power,c.lift_time+c.drop_time)+energy_for(c.idle_power,flow.processing_time+c.lift_time)
        reserve=max(c.energy_reserve,c.charge_low)
        if not self.clock.meters[robot].battery.can_accept(task_wh,charger,0,reserve,charger_reachable=True):return None
        # While this task executes, every other robot remains stationary. It
        # must retain enough energy both to wait and to reach a charger after
        # the active vehicle stops at its outbound port.
        finish=move.end_time+c.drop_time+flow.processing_time
        for other in self.robots:
            if other==robot:continue
            other_start=self._cell(other,at)
            post_blocked={self._cell(r,at) for r in self.robots if r not in (robot,other)}|{goal}
            other_charger=self._charger_energy(other,other_start,finish,post_blocked)
            if other_charger is None:return None
            wait_wh=energy_for(c.idle_power,finish-at)
            safety=max(self.floors[other],c.energy_reserve*self.clock.meters[other].battery.capacity_wh+other_charger)
            if self.clock.meters[other].battery.remaining_wh<wait_wh+safety:return None
        return approach,move,charger,task_wh
    def _choose(self,at,ready):
        flow=self.clock.flow;total=sum(row.count('S') for row in flow.map.grid);tasks=[];edges=[];candidates={}
        for cid,_ in ready:
            cargo=flow.records[cid]
            score=task_priority(kind='OUTBOUND',wait_seconds=at-cargo.release_time,queue_length=0,
                inventory_fraction=len(flow.inventory)/total,unblocks=SerialInitialDispatcher._unblocks(self,flow,cargo),weights=self.weights)
            tasks.append(WaitingTask(cid,score.points,at-cargo.release_time))
            for robot in self.robots:
                candidate=self._candidate(robot,cargo,at)
                if candidate is not None:
                    candidates[(robot,cid)]=candidate;edges.append(FeasibleEdge(robot,cid,candidate[1].end_time-at+self.config.drop_time))
        if not edges:return None
        if self.config.assignment=='nearest':matching=fair_nearest(self.robots,tuple(tasks),tuple(edges))
        else:matching=fair_hungarian(self.robots,tuple(tasks),tuple(edges))
        if not matching:return None
        scores={t.id:(t.wait_seconds,t.priority) for t in tasks}
        robot,cid=min(matching,key=lambda pair:(0 if scores[pair[1]][0]>=300 else 1,
            -scores[pair[1]][0] if scores[pair[1]][0]>=300 else 0,-scores[pair[1]][1],pair[1],pair[0]))
        return robot,cid,candidates[(robot,cid)]
    def _check_safe_wait(self,at,deadline):
        for robot in self.robots:
            meter=self.clock.meters[robot];start=self._cell(robot,at);blocked=self._blocked(robot,at)
            charger=self._charger_energy(robot,start,at,blocked)
            if charger is None:raise ValueError('idle robot has no safe charger route; charging recovery unavailable')
            minimum=max(self.floors[robot],meter.config.energy_reserve*meter.battery.capacity_wh+charger)
            if meter.battery.remaining_wh<minimum+energy_for(meter.config.idle_power,deadline-at):
                raise ValueError('idle robot requires charging before next release; charging unavailable')
    def _dispatch(self,world,at,runner):
        if runner.members:return
        if self.active is not None and world.flow.records[self.active[1]].state=='DEPARTED':self.active=None
        carried=next((item for item in world.flow.records.values() if item.state=='CARRIED_OUTBOUND'),None)
        if carried is not None:
            if self.active is None or carried.robot!=self.active[0] or carried.cargo_id!=self.active[1]:raise ValueError('active carrier mismatch')
            robot,cid,charger=self.active
            self.tx.begin_delivery_drop(cid,robot,at,to_charger_wh=charger,waiting_wh=0,charger_reachable=True)
            runner.add(OperationExecution(self.tx,cid,robot,minimums=self.floors,to_charger_wh=charger,waiting_wh=0,charger_reachable=True));return
        if any(item.state=='AT_OUTBOUND' for item in world.flow.records.values()):return
        remaining=[item for item in world.flow.records.values() if item.state=='STORED']
        if not remaining:return
        if self.active is not None:
            robot,cid,old_charger=self.active;cargo=world.flow.records[cid]
            candidate=self._candidate(robot,cargo,at)
            if candidate is None:raise ValueError('active task no longer has a safe route and energy budget')
        else:
            ready=world.flow.ready_outbound(at)
            if not ready:
                future=[item.release_time for item in remaining if item.release_time>at]
                if future:self._check_safe_wait(at,min(future));return
                runner.engine.stall('no released initial cargo is physically reachable');return
            chosen=self._choose(at,ready)
            if chosen is None:
                future=[item.release_time for item in remaining if item.release_time>at]
                if future:self._check_safe_wait(at,min(future));return
                runner.engine.stall('no safe task-robot edge; charging or blocker recovery is not implemented');return
            robot,cid,candidate=chosen;cargo=world.flow.records[cid]
            self.assignments.append((at,robot,cid))
        approach,move,charger,task_wh=candidate;self.active=(robot,cid,charger)
        pos=world.table.get(robot).trajectory.position_at(at);size=world.flow.map.cell_size_meters
        origin=((cargo.cell[0]+.5)*size,(cargo.cell[1]+.5)*size)
        if pos!=origin:
            empty_wh=trajectory_energy(approach,move_power_w=self.config.empty_power,idle_power_w=self.config.idle_power)
            plan=self.tx.plan_empty_trip(robot,cargo.cell,at,to_charger_wh=task_wh-empty_wh+charger,waiting_wh=0,charger_reachable=True,extra_blocked=self._blocked(robot,at))
            self.paths[robot].append(plan.trajectory)
            runner.add(MotionExecution(world,robot,minimums=self.floors));return
        plan=self.tx.begin_outbound_lift(cid,robot,at,trajectory=Trajectory(move.segments,move.initial,at),to_charger_wh=charger,waiting_wh=0,charger_reachable=True)
        self.paths[robot].append(plan.trajectory)
        runner.add(OperationExecution(self.tx,cid,robot,minimums=self.floors,to_charger_wh=charger,waiting_wh=0,charger_reachable=True))
    def run(self):
        engine=self.runner.engine
        if engine.status=='CREATED':engine.start()
        if engine.status!='RUNNING':raise ValueError('execution is not running')
        while engine.status=='RUNNING' and engine.next_time is not None:engine.step()
        if engine.status=='RUNNING':
            if all(item.state in ('DEPARTED','REJECTED') for item in self.clock.flow.records.values()):engine.finish(all_terminal=True)
            else:engine.stall('initial orders are not terminal and no future event remains')
        return engine.status
