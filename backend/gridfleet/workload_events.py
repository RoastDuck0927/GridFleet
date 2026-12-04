"""Schedule real workload arrivals and release notifications on one clock."""
from gridfleet.shared_execution import SharedExecution
from gridfleet.workload import Workload

class WorkloadEvents:
    def __init__(self,runner: SharedExecution,workload: Workload):
        if not isinstance(runner,SharedExecution) or not isinstance(workload,Workload) or runner.engine.status!='CREATED' or runner.clock.flow.time!=0:
            raise ValueError('fresh time-zero runner and workload required')
        if getattr(runner,'_workload_events',None) is not None:raise ValueError('workload events already installed')
        flow=runner.clock.flow
        if len({item.cargo_id for item in workload.inbound})!=len(workload.inbound) or len({item.cargo_id for item in workload.outbound})!=len(workload.outbound):
            raise ValueError('duplicate cargo IDs')
        if {'release:'+item.cargo_id for item in workload.outbound} & set(runner.clock.meters):
            raise ValueError('robot ID conflicts with internal release event namespace')
        if set(flow.records)!={item.cargo_id for item in workload.outbound}:
            raise ValueError('workload and cargo state disagree')
        for item in workload.inbound:
            cargo=flow.records.get(item.cargo_id)
            if cargo is None or cargo.state!='NOT_ARRIVED' or (cargo.arrival_time,cargo.inbound_port)!=(item.arrival_time,item.inbound_port):
                raise ValueError('inbound workload mismatch')
        if {item.cargo_id for item in workload.inbound}!={cid for cid,cargo in flow.records.items() if cargo.arrival_time is not None}:
            raise ValueError('inbound workload incomplete')
        for item in workload.outbound:
            cargo=flow.records[item.cargo_id]
            if (cargo.release_time,cargo.outbound_port)!=(item.release_time,item.outbound_port):raise ValueError('outbound workload mismatch')
        if len(set(workload.initial))!=len(workload.initial) or set(workload.initial)!={cid for cid,cargo in flow.records.items() if cargo.arrival_time is None}:
            raise ValueError('initial workload mismatch')
        self.runner=runner;self.events=[];self._departures=set();runner._workload_events=self
        runner.add_after_batch(self._after_batch);runner.add_batch_finalizer(self._cancel_terminal)
        # Stable input order breaks ties; releases happen before same-time
        # arrivals and after previously scheduled operation completions.
        for item in workload.outbound:
            key='release:'+item.cargo_id;runner.engine.set_version(key,1)
            runner.schedule_action(item.release_time,10,lambda world,at,run,cid=item.cargo_id:self._release(world,at,cid),entity=key,version=1,
                event_kind='RELEASE',event_payload={'cargoId':item.cargo_id,'outboundPort':item.outbound_port})
        for item in workload.inbound:
            runner.schedule_action(item.arrival_time,11,lambda world,at,run,cid=item.cargo_id:self._arrive(world,at,cid),
                event_kind='ARRIVE',event_payload={'cargoId':item.cargo_id,'inboundPort':item.inbound_port})
    def _cancel_terminal(self,world,at,runner):
        for cid,cargo in world.flow.records.items():
            if cargo.state in ('REJECTED','DEPARTED'):
                key='release:'+cid
                if runner.engine.versions.get(key)==1:runner.engine.set_version(key,2)
    def _after_batch(self,world,at,runner):
        self._admit(world,at,runner)
        for cargo_id in world.flow.outbound_active.values():
            if cargo_id is not None and cargo_id not in self._departures:
                cargo=world.flow.records[cargo_id];when=cargo.outbound_started+world.flow.processing_time
                self._departures.add(cargo_id)
                runner.schedule_action(when,0,lambda current,time,run,cid=cargo_id:self._depart(current,time,cid),
                    event_kind='DEPART',event_payload={'cargoId':cargo_id,'outboundPort':cargo.outbound_port})
    def _depart(self,world,at,cargo_id):
        world.flow.depart(cargo_id,at);self.events.append((at,'DEPART',cargo_id))
    def _admit(self,world,at,runner):
        for port in sorted(world.flow.queues):
            if world.flow.inbound_active[port] is None and world.flow.queues[port]:
                cid=world.flow.admit(port,at);self.events.append((at,'ADMIT',cid))
    def _arrive(self,world,at,cargo_id):
        world.flow.arrive(cargo_id,at);self.events.append((at,'ARRIVE',cargo_id))
        # Zero-capacity ports admit directly without an external queue.
        if world.flow.records[cargo_id].state=="AT_INBOUND":self.events.append((at,"ADMIT",cargo_id))
        self._admit(world,at,self.runner)
    def _release(self,world,at,cargo_id):
        if at<world.flow.records[cargo_id].release_time:raise ValueError('early release notification')
        self.events.append((at,'RELEASE',cargo_id))
