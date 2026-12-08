"""Verify already committed charging approaches before considering clearance."""
from math import isfinite
from gridfleet.motion_execution import MotionExecution


def verified_granted_approaches(clock,runner,stations,at):
    """Return {robot: (station, arrival)} only for a live, fully reserved approach.

    This is not a path plan or a guarantee that later charging can complete.
    """
    if runner is None or runner.clock is not clock or runner.engine.time!=at or clock.flow.time!=at:return {}
    result={};size=clock.flow.map.cell_size_meters
    for station_id,robot in clock.flow.charging_grants.items():
        station=stations.get(station_id);plan=clock.table.get(robot);member=runner.members.get(robot)
        if station is None or plan is None or not isinstance(member,MotionExecution) or member.loaded:continue
        if (member.robot!=robot or member.version!=plan.version or runner.engine.versions.get(robot)!=plan.version
                or clock.flow.charging_requests.get(robot)!=station_id
                or clock.flow.charging_grant_versions.get(station_id)!=plan.version
                or robot in clock.flow.carriers or robot in clock.flow.busy_robots):continue
        finish=plan.trajectory.end_time;goal=station.cell;center=((goal[0]+.5)*size,(goal[1]+.5)*size)
        if not isfinite(finish) or finish<=at or plan.trajectory.position_at(finish)!=center:continue
        if not any(event.kind=='FINISH' and event.entity==robot and event.version==plan.version and event.time==finish
                   for event in runner.engine._queue):continue
        result[robot]=(station_id,finish)
    return result
