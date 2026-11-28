"""Conservative wait-for cycle detection; recovery is a separate operation."""
from dataclasses import dataclass
from math import isfinite

@dataclass(frozen=True)
class WaitEdge:
    waiter: str
    holder: str
    since: float
    expected_release: float | None = None


def find_cycles(edges: tuple[WaitEdge,...], *, now: float, threshold: float = 10.0):
    if isinstance(now,bool) or isinstance(threshold,bool) or not isinstance(now,(int,float)) or not isinstance(threshold,(int,float)) or not isfinite(now) or not isfinite(threshold) or now<0 or threshold<0:
        raise ValueError('invalid deadlock clock or threshold')
    graph={}
    for e in edges:
        if not isinstance(e.waiter,str) or not e.waiter or not isinstance(e.holder,str) or not e.holder:
            raise ValueError('invalid wait edge')
        if isinstance(e.since,bool) or not isinstance(e.since,(int,float)) or not isfinite(e.since) or not 0<=e.since<=now:
            raise ValueError('invalid wait start')
        if e.expected_release is not None and (isinstance(e.expected_release,bool) or not isinstance(e.expected_release,(int,float)) or not isfinite(e.expected_release) or e.expected_release<0):
            raise ValueError('invalid expected release')
        if now-e.since<threshold or (e.expected_release is not None and e.expected_release>now):
            continue
        graph.setdefault(e.waiter,set()).add(e.holder);graph.setdefault(e.holder,set())
    # Iterative reachability is intentionally simple and bounded by input graph.
    # The intersection of forward and reverse reachability is one SCC.
    reverse={n:set() for n in graph}
    for u,neighbors in graph.items():
        for v in neighbors: reverse[v].add(u)
    def reach(start,adj):
        seen={start}; stack=[start]
        while stack:
            for nxt in adj[stack.pop()]:
                if nxt not in seen: seen.add(nxt);stack.append(nxt)
        return seen
    remaining=set(graph); cycles=[]
    while remaining:
        node=min(remaining); group=reach(node,graph)&reach(node,reverse)
        remaining-=group
        if len(group)>1 or node in graph[node]:cycles.append(tuple(sorted(group)))
    return tuple(sorted(cycles))
