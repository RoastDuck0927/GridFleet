"""Event-driven completion of an already started protected cargo operation."""
from gridfleet.events import EventEngine
from gridfleet.world_transactions import WorldTransactions

class OperationExecution:
    def __init__(self,transactions: WorldTransactions,cargo_id: str,robot: str,*,minimums: dict[str,float],to_charger_wh: float,waiting_wh: float,charger_reachable: bool):
        if not isinstance(transactions,WorldTransactions):raise ValueError('world transactions required')
        clock=transactions.clock;flow=clock.flow;now=flow.time
        clock._check_clocks(now);clock._check_inventory(now);flow.validate()
        if robot not in clock.meters or not isinstance(minimums,dict) or set(minimums)!=set(clock.meters):
            raise ValueError('robot and every energy floor are required')
        cargo=flow.records[cargo_id]
        options=[]
        if cargo.pending_robot==robot:options.append(('CROSSDOCK_LIFT',cargo.pending_until,cargo.pending_plan_version))
        if cargo.pending_inbound_robot==robot:options.append(('INBOUND_LIFT',cargo.pending_inbound_until,cargo.pending_inbound_version))
        if cargo.pending_outbound_robot==robot:options.append(('OUTBOUND_LIFT',cargo.pending_outbound_until,cargo.pending_outbound_version))
        if cargo.robot==robot and cargo.pending_drop_until is not None:options.append(('STORAGE_DROP',cargo.pending_drop_until,cargo.pending_drop_version))
        if cargo.robot==robot and cargo.pending_delivery_until is not None:options.append(('DELIVERY_DROP',cargo.pending_delivery_until,cargo.pending_delivery_version))
        if len(options)!=1:raise ValueError('exactly one protected cargo operation required')
        kind,finish,version=options[0];plan=clock.table.get(robot)
        if finish<now or plan is None or plan.version!=version:raise ValueError('operation deadline or reservation invalid')
        self.transactions=transactions;self.clock=clock;self.cargo_id=cargo_id;self.robot=robot;self.version=version
        self.minimums=dict(minimums);self.budget=dict(to_charger_wh=to_charger_wh,waiting_wh=waiting_wh,charger_reachable=charger_reachable)
        self.engine=EventEngine(self._handle,advance=self._advance);self.engine.time=now
        self.engine.set_version(robot,version);self.engine.schedule(finish,0,kind,entity=robot,version=version)
    def _advance(self,before,after):
        self.clock.advance(before,after,minimums=self.minimums)
    def _handle(self,event,engine):
        methods={'CROSSDOCK_LIFT':self.transactions.complete_crossdock_lift,'INBOUND_LIFT':self.transactions.complete_inbound_lift,'OUTBOUND_LIFT':self.transactions.complete_outbound_lift,
                 'STORAGE_DROP':self.transactions.complete_storage_drop,'DELIVERY_DROP':self.transactions.complete_delivery_drop}
        methods[event.kind](self.cargo_id,self.robot,event.time,expected_version=self.version,**self.budget)
        self.clock.meters[self.robot].transition('IDLE',event.time)
    def run(self):
        if self.engine.status=='CREATED':self.engine.start()
        if self.engine.status!='RUNNING':raise ValueError('operation execution is not running')
        while self.engine.status=='RUNNING' and self.engine.next_time is not None:self.engine.step()
        if self.engine.status=='RUNNING':self.engine.finish(all_terminal=True)
        return self.clock.flow.time
