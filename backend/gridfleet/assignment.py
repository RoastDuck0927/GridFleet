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

@dataclass(frozen=True)
class WaitingTask:
    id: str
    priority: int
    wait_seconds: float


def fair_nearest(robots: tuple[str,...], tasks: tuple[WaitingTask,...],
                 edges: tuple[FeasibleEdge,...], *, aging_seconds: float = 300.0):
    """Serve aged feasible tasks first, choosing their nearest available vehicle."""
    if isinstance(aging_seconds,bool) or not isinstance(aging_seconds,(int,float)) or not isfinite(aging_seconds) or aging_seconds<=0:
        raise ValueError("invalid aging threshold")
    if any(isinstance(t.wait_seconds,bool) or not isinstance(t.wait_seconds,(int,float)) or not isfinite(t.wait_seconds) or t.wait_seconds<0 for t in tasks):
        raise ValueError("invalid task wait")
    costs=_validate(robots,tuple(Task(t.id,t.priority) for t in tasks),edges)
    free=set(robots);assigned=[]
    ordered=sorted(tasks,key=lambda t:(0 if t.wait_seconds>=aging_seconds else 1,
        -t.wait_seconds if t.wait_seconds>=aging_seconds else 0,-t.priority,t.id))
    for task in ordered:
        choices=sorted((costs[(r,task.id)],r) for r in free if (r,task.id) in costs)
        if choices:
            _,robot=choices[0];free.remove(robot);assigned.append((robot,task.id))
    return tuple(sorted(assigned))


class SaturatingPrefix:
    """Incremental bipartite matching for tasks already visited in rank order."""
    def __init__(self,robots):
        self.robots=frozenset(robots);self.neighbors={};self.robot_match={};self.task_match={}

    def add(self,task_id,robots):
        from collections import deque
        if task_id in self.neighbors:raise ValueError("duplicate prefix task")
        self.neighbors[task_id]=tuple(sorted(set(robots)&self.robots))
        queue=deque([task_id]);seen_tasks={task_id};parent_robot={}
        while queue:
            current=queue.popleft()
            for robot in self.neighbors[current]:
                if robot in parent_robot:continue
                parent_robot[robot]=current
                previous=self.robot_match.get(robot)
                if previous is None:
                    while robot is not None:
                        task=parent_robot[robot];old_robot=self.task_match.get(task)
                        self.robot_match[robot]=task;self.task_match[task]=robot
                        robot=old_robot
                    return
                if previous not in seen_tasks:
                    seen_tasks.add(previous);queue.append(previous)

    @property
    def saturated(self):
        return len(self.robot_match)==len(self.robots)


def fair_hungarian(robots: tuple[str,...], tasks: tuple[WaitingTask,...],
                   edges: tuple[FeasibleEdge,...], *, aging_seconds: float = 300.0):
    """Maximum cardinality, then lexicographic task rank, then travel cost.

    Once a task crosses the aging threshold, older tasks rank first. The
    algorithm preserves the maximum feasible matching cardinality while fixing
    the highest-ranked feasible task set, preventing priority-score saturation
    from erasing age. It does not guarantee service of an infeasible task.
    """
    if isinstance(aging_seconds,bool) or not isinstance(aging_seconds,(int,float)) or not isfinite(aging_seconds) or aging_seconds<=0:
        raise ValueError('invalid aging threshold')
    if any(isinstance(t.wait_seconds,bool) or not isinstance(t.wait_seconds,(int,float)) or not isfinite(t.wait_seconds) or t.wait_seconds<0 for t in tasks):
        raise ValueError('invalid task wait')
    base=tuple(Task(t.id,t.priority) for t in tasks)
    costs=_validate(robots,base,edges)
    robots=tuple(sorted(robots));tasks=tuple(sorted(tasks,key=lambda t:t.id))
    if not robots or not tasks or not costs:return ()
    from scipy.optimize import linear_sum_assignment
    n=min(len(robots),len(tasks))
    if n>1000:raise ValueError('batch exceeds supported size')
    def maximum(required):
        # Cardinality dominates count of required tasks; per-call objective
        # then maximizes how many of the required set are present.
        matrix=[]
        for r in robots:
            row=[(-(n+1)-(1 if t.id in required else 0)) if (r,t.id) in costs else 1 for t in tasks]
            matrix.append(row+[0]*len(robots))
        ri,ci=linear_sum_assignment(matrix)
        matched={(robots[r],tasks[c].id) for r,c in zip(ri,ci) if c<len(tasks) and (robots[r],tasks[c].id) in costs}
        return matched
    cardinality=len(maximum(set()))
    order=sorted(tasks,key=lambda t:(0 if t.wait_seconds>=aging_seconds else 1,
                 -t.wait_seconds if t.wait_seconds>=aging_seconds else 0,-t.priority,t.id))
    selected=set()
    for task in order:
        if len(selected)==cardinality:break
        required=selected|{task.id};matching=maximum(required)
        if len(matching)==cardinality and required <= {task_id for _,task_id in matching}:
            selected=required
    if len(selected)!=cardinality:raise RuntimeError('failed to construct maximum feasible task set')
    selected_tasks=tuple(sorted(selected))
    # Lower-ranked, unselected edges must not alter floating-point tie
    # resolution for the selected task set.
    max_time=max(cost for (robot,task),cost in costs.items() if task in selected) or 1
    # Every selected task must be matched. A selected set is admitted only after
    # the feasibility checks above; an infeasible edge has a dominating cost.
    matrix=[[costs[(r,t)]/max_time if (r,t) in costs else n+1 for r in robots] for t in selected_tasks]
    ti,ri=linear_sum_assignment(matrix)
    result=tuple(sorted((robots[r],selected_tasks[t]) for t,r in zip(ti,ri)))
    if len(result)!=cardinality or any(pair not in costs for pair in result):
        raise RuntimeError('selected task set lost feasibility')
    return result

@dataclass(frozen=True)
class DispatchResult:
    assigned: tuple[tuple[str,str], ...]
    rejected_edges: tuple[tuple[str,str], ...]


def dispatch_with_commit(robots: tuple[str,...], tasks: tuple[WaitingTask,...],
                         edges: tuple[FeasibleEdge,...], commit, *, aging_seconds: float = 300.0):
    """Match feasible edges and retry on an atomic reservation conflict.

    commit(robot_id, task_id) must atomically commit and return True, or leave
    all state unchanged and return False. Exceptions abort the batch. Successful
    earlier commits remain in force if a later commit raises.
    """
    _validate(robots,tuple(Task(t.id,t.priority) for t in tasks),edges)
    if not callable(commit):raise ValueError('commit must be callable')
    free=set(robots); remaining={t.id:t for t in tasks}; candidates=list(edges)
    assigned=[]; rejected=[]
    while free and remaining and candidates:
        choices=fair_hungarian(tuple(sorted(free)),tuple(remaining.values()),tuple(candidates),aging_seconds=aging_seconds)
        if not choices:break
        # Commit in stable order; after the first conflict recompute over the
        # remaining graph. Earlier successful reservations remain committed.
        conflict=False
        for robot,task in choices:
            accepted=commit(robot,task)
            if type(accepted) is not bool:raise ValueError('commit must return bool')
            if accepted:
                assigned.append((robot,task));free.remove(robot);del remaining[task]
                candidates=[e for e in candidates if e.robot!=robot and e.task!=task]
            else:
                rejected.append((robot,task));candidates=[e for e in candidates if (e.robot,e.task)!=(robot,task)]
                conflict=True
                break
        if not conflict:break
    return DispatchResult(tuple(sorted(assigned)),tuple(rejected))
