"""Necessary empty-vehicle charger reachability under a relaxed obstacle set."""
from collections import deque


def some_idle_cannot_reach_charger(warehouse,shared_blockers,starts):
    """Prove one idle start disconnected with only shared actual blockers.

    Every facility is traversable in this optimistic graph. Starts are
    removed from the common obstacles because each checked vehicle may occupy
    its own start. A negative result is not proof of a safe return route.
    """
    starts=set(starts)
    if not starts:return False
    blocked=set(shared_blockers)-starts
    goals={(f.row,f.col) for f in warehouse.facilities if f.type=='CHARGING'}-blocked
    reached=set(goals);queue=deque(goals);remaining=starts-reached
    if not remaining:return False
    while queue:
        node=queue.popleft()
        for nxt in warehouse.neighbors(*node):
            if nxt not in reached and nxt not in blocked and warehouse.grid[nxt[0]][nxt[1]]!='X':
                reached.add(nxt)
                if nxt in remaining:
                    remaining.remove(nxt)
                    if not remaining:return False
                queue.append(nxt)
    return True
