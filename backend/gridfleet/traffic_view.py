"""Serialize actual committed traffic reservations for clients and journals."""
from math import isfinite


def plan_intervals(plan):
    return [{'cell':list(item.cell),'start':item.start,'end':item.end if isfinite(item.end) else None}
            for item in plan.intervals]


def live_reservations(table):
    return [{'robot':robot,**item} for robot in sorted(table.robot_ids())
            for item in plan_intervals(table.get(robot))]
