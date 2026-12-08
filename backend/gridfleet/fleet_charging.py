"""Restricted automatic multi-robot charging jobs on a shared event clock.

Only the supplied empty, stopped robots are scheduled here; job dispatch and
idle-blocker recovery remain outside this runner.
"""
from gridfleet.charging import ChargingCoordinator
from gridfleet.charging_queue import ChargingQueue
from gridfleet.dstar import for_task
from gridfleet.energy import ChargingStation,choose_charger_route,trajectory_energy
from gridfleet.motion import MotionProfile,build_trajectory
from gridfleet.motion_execution import MotionExecution
from gridfleet.shared_execution import SharedExecution
from gridfleet.world_transactions import WorldTransactions

class FleetChargingRunner:
    def __init__(self,clock,robots,*,runner=None):
        if not isinstance(robots,(tuple,list)) or not robots or len(set(robots))!=len(robots) or not set(robots)<=set(clock.meters):
            raise ValueError('nonempty distinct registered charging robots required')
        self.clock=clock;self.robots=tuple(sorted(robots));self.phase={r:'NEW' for r in self.robots};self.sessions=[];self._started={}
        self.paths={r:[] for r in self.robots};self.initial_positions={r:clock.table.get(r).trajectory.position_at(clock.flow.time) for r in self.robots}
        self.floors={r:m.config.energy_reserve*m.battery.capacity_wh for r,m in clock.meters.items()}
        if runner is not None and (not isinstance(runner,SharedExecution) or runner.clock is not clock or runner.engine.status not in ('CREATED','RUNNING','PAUSED')):
            raise ValueError('active shared runner for this world required')
        self.runner=SharedExecution(clock,[],minimums=self.floors) if runner is None else runner
        stations={f.id:ChargingStation(f.id,next(iter(clock.meters.values())).config.charging_power,warehouse_map=clock.flow.map)
                  for f in clock.flow.map.facilities if f.type=='CHARGING'}
        if not stations:raise ValueError('no charging stations')
        self.coordinator=ChargingCoordinator(clock.flow,clock.table,clock.meters,stations)
        self.queue=ChargingQueue(WorldTransactions(clock),self.coordinator)
        self.queue.bind_runner(self.runner,base_minimums=self.floors)
        self.runner.add_after_batch(self._dispatch);self.runner.schedule_action(clock.flow.time,20,lambda world,at,shared:None)
    def add_robots(self,robots,at):
        from math import isfinite
        if (not isinstance(robots,(tuple,list)) or not robots or len(set(robots))!=len(robots)
                or not set(robots)<=set(self.clock.meters) or isinstance(at,bool) or not isinstance(at,(int,float))
                or not isfinite(at) or at!=self.runner.engine.time or at!=self.clock.flow.time
                or self.runner.engine.status not in ('CREATED','RUNNING','PAUSED')):
            raise ValueError('invalid charging job addition')
        flow=self.clock.flow
        for robot in robots:
            if robot in self.phase and self.phase[robot]!='DONE':raise ValueError('robot already has a charging job')
            if (robot in self.runner.members or robot in flow.carriers or robot in flow.busy_robots or
                    robot in flow.outbound_claims or robot in flow.inbound_claims or robot in flow.charging_requests or robot in flow.charging_robots):
                raise ValueError('charging job requires an available empty robot')
            self._cell(robot,at)
        for robot in robots:
            if robot not in self.phase:
                self.paths[robot]=[];self.initial_positions[robot]=self.clock.table.get(robot).trajectory.position_at(at)
            self.phase[robot]='NEW'
        self.robots=tuple(sorted(self.phase));self.runner.schedule_action(at,20,lambda world,time,shared:None)
    def _cell(self,robot,at):
        plan=self.clock.table.get(robot);p=plan.trajectory.position_at(at);size=self.clock.flow.map.cell_size_meters
        cell=(int(p[0]//size),int(p[1]//size));center=((cell[0]+.5)*size,(cell[1]+.5)*size)
        if p!=center or abs(plan.trajectory.velocity_at(at))>1e-10:raise ValueError('charging robot must be stopped at a cell center')
        return cell
    def _waits(self,robot):
        # Upper bound: each outstanding vehicle may travel a simple path,
        # charge from empty to target, and traverse a simple exit path.
        c=self.clock.meters[robot].config;size=self.clock.flow.map.cell_size_meters
        step=MotionProfile.build(size,c.acceleration,c.deceleration,c.max_speed).duration+c.direction_change_time
        travel_bound=2*self.clock.flow.map.rows*self.clock.flow.map.cols*step
        service=travel_bound+c.charge_target*c.battery_capacity_wh/c.charging_power*3600
        return {sid:service*(len(self.queue.queues[sid])+(1 if sid in self.queue.grants or station.occupant is not None else 0))
                for sid,station in self.coordinator.stations.items()}
    def _request(self,robot,at):
        meter=self.clock.meters[robot];start=self._cell(robot,at)
        waits=self._waits(robot)
        choice=choose_charger_route(self.clock.flow.map,start,meter.battery,meter.config,start_time=at,estimated_waits=waits)
        if choice is None:
            queues={sid:len(self.queue.queues[sid]) for sid in sorted(self.queue.queues)}
            raise ValueError('no charger safely reachable with conservative waiting energy: '
                f'robot={robot}, time={at:.6f}, cell={start}, remaining_wh={meter.battery.remaining_wh:.6f}, '
                f'reserve_wh={meter.config.energy_reserve*meter.battery.capacity_wh:.6f}, '
                f'queue_lengths={queues}, estimated_wait_seconds={dict(sorted(waits.items()))}')
        self.queue.request(robot,choice.station_id,at);self.phase[robot]='WAITING'
    def _exit_options(self,station,robot,at):
        from gridfleet.occupancy import coverage
        c=self.clock.meters[robot].config;flow=self.clock.flow;size=flow.map.cell_size_meters;r,col=station.cell;options=[]
        queued=tuple(self.queue.queues[station.id])
        # While a queue exists, examine a bounded set of more distant parking
        # cells and retain routes for waiters and already charged vehicles.
        radius=min(5,max(2,c.initial_avoid_radius)) if queued else 1
        protected=tuple(x for x in self.robots if x!=robot and (x in queued or self.phase[x]=='DONE'))
        def build(path,start):
            return build_trajectory(path,cell_size=size,acceleration=c.acceleration,deceleration=c.deceleration,
                max_speed=c.max_speed,direction_change_time=c.direction_change_time,start_time=start)
        cells=((a,b) for a in range(max(0,r-radius),min(flow.map.rows,r+radius+1))
               for b in range(max(0,col-radius),min(flow.map.cols,col+radius+1))
               if 1<=abs(a-r)+abs(b-col)<=radius)
        for cell in sorted(cells):
            if flow.map.grid[cell[0]][cell[1]] not in 'AS':continue
            ret=for_task(flow.map,cell,station.cell,loaded=False,inventory=set(flow.inventory),allowed_facilities=frozenset({station.id})).path()
            if ret is None:continue
            wh=trajectory_energy(build(ret,at),move_power_w=c.empty_power,idle_power_w=c.idle_power)
            if queued and self.phase[robot]=='PREPARE_EXIT':
                out=for_task(flow.map,station.cell,cell,loaded=False,inventory=set(flow.inventory),allowed_facilities=frozenset({station.id})).path()
                if out is None:continue
                tr=build(out,at)
                intervals=coverage(tr,flow.map.rows,flow.map.cols,cell_size=size,half_row=c.robot_length/2+c.safety_margin,
                    half_col=c.robot_width/2+c.safety_margin,time_buffer=c.time_safety_buffer)
                times=sorted({at}|{x.end_time for x in tr.segments}|{x.start_time for x in tr.segments});safe=True
                for when in times:
                    for waiter in protected:
                        pos=self.clock.table.get(waiter).trajectory.position_at(at);start=(int(pos[0]//size),int(pos[1]//size))
                        allowed=frozenset(f.id for f in flow.map.facilities if (f.row,f.col) in (start,station.cell));blocked=set()
                        for other in self.clock.table.robot_ids()-{waiter,robot}:
                            plan=self.clock.table.get(other)
                            if abs(plan.trajectory.velocity_at(when))<=1e-10:
                                blocked.update(i.cell for i in plan.intervals if i.start<=when<i.end and i.cell!=station.cell)
                        if abs(tr.velocity_at(when))<=1e-10:
                            blocked.update(i.cell for i in intervals if i.start<=when<i.end and i.cell!=station.cell)
                        planner=for_task(flow.map,start,station.cell,loaded=False,inventory=set(flow.inventory),allowed_facilities=allowed)
                        planner.update_blocked(add=blocked);path=planner.path()
                        if path is None:safe=False;break
                        swept=coverage(build(path,when),flow.map.rows,flow.map.cols,cell_size=size,
                            half_row=c.robot_length/2+c.safety_margin,half_col=c.robot_width/2+c.safety_margin,time_buffer=c.time_safety_buffer)
                        if any(i.cell in blocked for i in swept):safe=False;break
                    if not safe:break
                if not safe:continue
            options.append((wh,cell))
        if not queued:return sorted(options)
        return sorted(options,key=lambda item:(abs(item[1][0]-r)+abs(item[1][1]-col)==1,item[0],item[1]))
    def _dispatch(self,world,at,runner):
        # A batch of new requests has no established FIFO order yet. Give the
        # lowest remaining energy above reserve first access to that queue;
        # existing requests are never overtaken and every request still passes
        # the full conservative route and waiting-energy check.
        pending=(r for r in self.robots if self.phase[r]=='NEW')
        for robot in sorted(pending,key=lambda r:(world.meters[r].battery.remaining_wh
                -world.meters[r].config.energy_reserve*world.meters[r].battery.capacity_wh,r)):
            self._request(robot,at)
        # Finish an authorized approach by transferring its grant to actual
        # physical station occupancy, then schedule real power integration.
        for station_id,robot in sorted(tuple(self.queue.grants.items())):
            if robot in runner.members:continue
            station=self.coordinator.stations[station_id];self.queue.arrive(robot,station_id,at)
            options=self._exit_options(station,robot,at)
            if not options:raise ValueError('charging station has no safe exit candidate')
            wh,_=options[0];meter=world.meters[robot];c=meter.config
            budget=dict(task_wh=0,to_charger_wh=wh,waiting_wh=0,reserve_fraction=c.energy_reserve,charger_reachable=True)
            self.coordinator.schedule_charge(runner,robot,station_id,at,target_soc=c.charge_target,exit_budget=budget)
            self._started[robot]=(station_id,at,meter.battery.remaining_wh);self.phase[robot]='CHARGING'
        for robot in self.robots:
            if self.phase[robot]!='CHARGING' or world.meters[robot].state=='CHARGING':continue
            station_id,started,before=self._started[robot];station=self.coordinator.stations[station_id];meter=world.meters[robot];c=meter.config
            self.sessions.append((robot,station_id,started,at,before,meter.battery.remaining_wh));self.phase[robot]='PREPARE_EXIT'
        for robot in self.robots:
            if self.phase[robot]!='PREPARE_EXIT':continue
            station_id,_,_=self._started[robot];station=self.coordinator.stations[station_id];c=world.meters[robot].config
            for wh,target in self._exit_options(station,robot,at):
                budget=dict(task_wh=0,to_charger_wh=wh,waiting_wh=0,reserve_fraction=c.energy_reserve,charger_reachable=True)
                try:plan,clearance=self.coordinator.plan_exit(robot,station_id,target,at,exit_budget=budget)
                except ValueError:continue
                self.phase[robot]='EXITING';self.paths[robot].append(plan.trajectory)
                runner.add(MotionExecution(world,robot,minimums=runner.minimums))
                def clear(current,when,shared,r=robot,sid=station_id,b=budget):self.coordinator.release_after_exit(r,sid,when,exit_budget=b)
                runner.schedule_action(clearance,0,clear,event_kind='CHARGE_STATION_RELEASED',
                    event_payload={'robotId':robot,'stationId':station_id});break
        newly_done=False
        for robot in self.robots:
            if self.phase[robot]=='EXITING' and robot not in runner.members and robot not in world.flow.charging_robots:
                self.phase[robot]='DONE';newly_done=True
        if newly_done:runner.schedule_action(at,30,lambda current,when,shared:None)
        for station_id in sorted(self.coordinator.stations):
            if not self.queue.queues[station_id] or station_id in self.queue.grants or self.coordinator.stations[station_id].occupant is not None:continue
            try:robot,plan=self.queue.grant_next(station_id,at)
            except ValueError:continue
            self.phase[robot]='APPROACHING';self.paths[robot].append(plan.trajectory);runner.add(MotionExecution(world,robot,minimums=runner.minimums))
        if any(state!='DONE' for state in self.phase.values()) and not runner.members and runner.engine.next_time is None:
            runner.engine.stall('charging queue cannot make progress without blocker or energy recovery')
    def run(self):
        engine=self.runner.engine
        if engine.status=='CREATED':engine.start()
        if engine.status!='RUNNING':raise ValueError('execution is not running')
        while engine.status=='RUNNING' and engine.next_time is not None:engine.step()
        if engine.status=='RUNNING':
            if all(state=='DONE' for state in self.phase.values()):engine.finish(all_terminal=True)
            else:engine.stall('charging jobs remain unfinished')
        return engine.status
