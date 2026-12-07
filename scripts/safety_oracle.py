"""Independent checks over actual, processed simulation events."""
from collections import Counter


def early_outbound_lifts_and_conversions(flow,meters,events,conversions):
    """Return actual outbound lifts/conversions started before cargo release.

    Lift events record completion, so compare with release plus the configured
    lift duration. Conversions are committed at their recorded event time.
    Missing identities are an error, not a silently omitted safety check.
    """
    violations=[];observed=set()
    for event in events:
        if event.kind not in ("OUTBOUND_LIFT","CROSSDOCK_LIFT"):continue
        try:
            detail=event.payload.details
            cargo_id=detail["payload"]["cargoId"]
            robot_id=detail["payload"]["robotId"]
            if detail["kind"]!=event.kind or robot_id!=event.entity:raise ValueError("event identity mismatch")
            release=flow.records[cargo_id].release_time
            duration=meters[robot_id].config.lift_time
        except (AttributeError,KeyError,TypeError) as exc:
            raise ValueError("outbound lift event lacks verifiable identities") from exc
        observed.add(cargo_id)
        if event.time<release+duration:
            violations.append((event.kind,cargo_id,robot_id,event.time))
    for at,robot_id,cargo_id,_ in conversions:
        try:release=flow.records[cargo_id].release_time
        except (AttributeError,KeyError,TypeError) as exc:
            raise ValueError("conversion lacks verifiable cargo") from exc
        observed.add(cargo_id)
        if at<release:violations.append(("CROSSDOCK_CONVERSION",cargo_id,robot_id,at))
    missing=sorted(cid for cid,cargo in flow.records.items()
                   if getattr(cargo,"state",None)=="DEPARTED" and cid not in observed)
    if missing:raise ValueError("departed cargo lacks a verifiable outbound lift or conversion: "+",".join(missing))
    return tuple(violations)


def repeated_storage(intervals):
    """Report cargo placed into stationary storage more than once."""
    seen=set();repeated=set()
    for interval in intervals:
        if interval.cargo_id in seen:repeated.add(interval.cargo_id)
        seen.add(interval.cargo_id)
    return tuple(sorted(repeated))


def ownership_conflicts(carriers,busy):
    """Report duplicate cargo or robot ownership in an event-boundary ledger."""
    cargo=list(carriers.values())+list(busy.values())
    duplicate_cargo=tuple(sorted(item for item,count in Counter(cargo).items() if count>1))
    duplicate_robots=tuple(sorted(set(carriers)&set(busy)))
    return duplicate_cargo,duplicate_robots


def monitor_ownership_events(runner):
    """Observe real ownership immediately after each processed event handler."""
    violations=[];engine=runner.engine;original=engine.handler
    def observe(event,current):
        original(event,current)
        flow=runner.clock.flow
        cargo,robots=ownership_conflicts(flow.carriers,flow.busy_robots)
        if cargo or robots:violations.append((event.time,cargo,robots,event.kind))
    engine.handler=observe
    return violations
