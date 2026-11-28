"""Batch assignment over explicitly prevalidated edges, not a dispatcher.

Priority is represented as an integer in [0, 10000] so the lexicographic
objective is exact for that documented resolution. A missing edge is infeasible.
"""
from dataclasses import dataclass
from math import isfinite

@dataclass(frozen=True)
class Task:
    id: str
    priority: int

@dataclass(frozen=True)
class FeasibleEdge:
    robot: str
    task: str
    estimated_seconds: float


def _validate(robots,tasks,edges):
    if any(not isinstance(r,str) or not r for r in robots) or len(set(robots))!=len(robots):
        raise ValueError('invalid or duplicate robot ID')
    if any(not isinstance(t.id,str) or not t.id or type(t.priority) is not int or not 0<=t.priority<=10000 for t in tasks):
        raise ValueError('task priority must be an integer in [0,10000]')
    if len({t.id for t in tasks})!=len(tasks):raise ValueError('duplicate task ID')
    rs=set(robots);ts={t.id for t in tasks};result={}
    for e in edges:
        if e.robot not in rs or e.task not in ts or isinstance(e.estimated_seconds,bool) or not isinstance(e.estimated_seconds,(int,float)) or not isfinite(e.estimated_seconds) or e.estimated_seconds<0:
            raise ValueError('invalid feasible edge')
        key=(e.robot,e.task)
        if key in result:raise ValueError('duplicate feasible edge')
        result[key]=float(e.estimated_seconds)
    return result


def hungarian(robots: tuple[str,...], tasks: tuple[Task,...], edges: tuple[FeasibleEdge,...]):
    """Maximize match count, then summed priority, then minimize time.

    All supplied edges must have already passed cargo, release, path, port,
    trajectory and energy checks. Reservations must still commit atomically.
    """
    costs=_validate(robots,tasks,edges)
    robots=tuple(sorted(robots));tasks=tuple(sorted(tasks,key=lambda t:t.id))
    if not robots or not tasks or not costs:return ()
    from scipy.optimize import linear_sum_assignment
    n=min(len(robots),len(tasks))
    if n>1000: raise ValueError('batch exceeds supported numeric scale')
    priority_scale=n+1
    cardinality_scale=n*10000*priority_scale+n+1
    max_time=max(costs.values()) or 1
    # Dedicated dummy capacity for every robot makes non-matching always legal.
    matrix=[]
    for robot in robots:
        row=[]
        for task in tasks:
            key=(robot,task.id)
            if key not in costs: row.append(1.0)
            else: row.append(-cardinality_scale-task.priority*priority_scale+costs[key]/max_time)
        row.extend([0.0]*len(robots));matrix.append(row)
    ri,ci=linear_sum_assignment(matrix)
    return tuple(sorted((robots[r],tasks[c].id) for r,c in zip(ri,ci) if c<len(tasks) and (robots[r],tasks[c].id) in costs))


def nearest(robots: tuple[str,...], tasks: tuple[Task,...], edges: tuple[FeasibleEdge,...]):
    costs=_validate(robots,tasks,edges)
    free=set(robots); assigned=[]
    for task in sorted(tasks,key=lambda t:(-t.priority,t.id)):
        choices=sorted((costs[(r,task.id)],r) for r in free if (r,task.id) in costs)
        if choices:
            _,robot=choices[0];free.remove(robot);assigned.append((robot,task.id))
    return tuple(sorted(assigned))
