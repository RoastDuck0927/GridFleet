type CargoReport={planned_outbound:number;completed_outbound:number;failed_outbound:number;unfinished_outbound:number;outbound_completion_rate:number|null;planned_inbound:number;rejected_inbound:number;inbound_rejection_rate:number|null;completed_crossdock:number;mean_outbound_response_s:number|null;p95_outbound_response_s:number|null;outbound_response_samples:number;mean_inbound_response_s:number|null;p95_inbound_response_s:number|null;inbound_response_samples:number};
type RobotReport={robot_id:string;consumed_wh:number;charged_wh:number;remaining_wh:number;total_distance_m:number|null;productive_utilization:number|null;waiting_fraction:number|null};
export type Report={status:{status:string;logical_seconds:number;cargo:CargoReport};performance:{completed_per_hour:number|null;makespan_seconds:number|null;inventory:{mean_count:number|null;peak_count:number}|null};robots:RobotReport[]};
type Props={report:Report;lang:'zh'|'en'};
const number=(value:number|null|undefined,digits=1)=>value==null||!Number.isFinite(value)?'—':value.toFixed(digits);
const percent=(value:number|null|undefined)=>value==null||!Number.isFinite(value)?'—':`${(value*100).toFixed(1)}%`;
export function ReportPanel({report,lang}:Props){
 const zh=lang==='zh';const cargo=report.status.cargo;const metrics=report.performance;
 return <section className="panel report-panel"><div className="panel-title"><div><span className="section-kicker">RUN ANALYSIS</span><h2>{zh?'运行统计':'Run analysis'}</h2></div><span className="section-number">04</span></div>
  <div className="report-metrics">
   <div><span>{zh?'出库完成率':'Outbound completion'}</span><strong>{percent(cargo.outbound_completion_rate)}</strong><small>{cargo.completed_outbound} / {cargo.planned_outbound}</small></div>
   <div><span>{zh?'入库拒绝率':'Inbound rejection'}</span><strong>{percent(cargo.inbound_rejection_rate)}</strong><small>{cargo.rejected_inbound} / {cargo.planned_inbound}</small></div>
   <div><span>{zh?'出库响应均值 / P95':'Outbound response mean / P95'}</span><strong>{number(cargo.mean_outbound_response_s)} / {number(cargo.p95_outbound_response_s)} <small>s</small></strong><small>{zh?'样本':'Samples'}: {cargo.outbound_response_samples}</small></div>
   <div><span>{zh?'入库响应均值 / P95':'Inbound response mean / P95'}</span><strong>{number(cargo.mean_inbound_response_s)} / {number(cargo.p95_inbound_response_s)} <small>s</small></strong><small>{zh?'样本':'Samples'}: {cargo.inbound_response_samples}</small></div>
   <div><span>{zh?'完成吞吐量':'Completed throughput'}</span><strong>{number(metrics.completed_per_hour)} <small>/ h</small></strong><small>{zh?'按逻辑时间':'Per simulation time'}</small></div>
   <div><span>{zh?'平均 / 峰值库存':'Mean / peak inventory'}</span><strong>{number(metrics.inventory?.mean_count)} / {metrics.inventory?.peak_count??'—'}</strong><small>{zh?'件':'pallets'}</small></div>
  </div>
  <p className="report-caption">{zh?'原始出库计划':'Planned outbound'}: {cargo.planned_outbound} · {zh?'失败':'Failed'}: {cargo.failed_outbound} · {zh?'未完成':'Unfinished'}: {cargo.unfinished_outbound} · {zh?'越库完成':'Cross-docked'}: {cargo.completed_crossdock}</p>
  <details className="report-robots"><summary>{zh?'车辆资源明细':'Vehicle resources'} ({report.robots.length})</summary><div className="table-scroll"><table><thead><tr><th>{zh?'车辆':'Vehicle'}</th><th>{zh?'耗电':'Consumed'} (Wh)</th><th>{zh?'充电':'Charged'} (Wh)</th><th>{zh?'剩余':'Remaining'} (Wh)</th><th>{zh?'行驶':'Distance'} (m)</th><th>{zh?'有效利用率':'Utilization'}</th><th>{zh?'等待比例':'Waiting'}</th></tr></thead><tbody>{report.robots.map(robot=><tr key={robot.robot_id}><td>{robot.robot_id}</td><td>{number(robot.consumed_wh)}</td><td>{number(robot.charged_wh)}</td><td>{number(robot.remaining_wh)}</td><td>{number(robot.total_distance_m)}</td><td>{percent(robot.productive_utilization)}</td><td>{percent(robot.waiting_fraction)}</td></tr>)}</tbody></table></div></details>
 </section>;
}
