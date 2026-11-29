"""Conservative cell-interval reservations; replacement only at a full stop."""
from dataclasses import dataclass
from math import isfinite
from weakref import WeakValueDictionary
from gridfleet.motion import Trajectory
from gridfleet.occupancy import CellInterval, coverage

@dataclass(frozen=True)
class ReservationPlan:
    robot_id: str
    version: int
    trajectory: Trajectory
    intervals: tuple[CellInterval,...]
    effective_time: float
    locked_until: float
    half_row: float
    half_col: float

@dataclass(frozen=True)
class ReservationProposal:
    robot_id: str
    expected_version: int
    trajectory: Trajectory
    intervals: tuple[CellInterval,...]
    effective_time: float
    blocked_cells: frozenset[tuple[int,int]]
    locked_until: float
    half_row: float
    half_col: float

class ReservationConflict(ValueError):
    """Reservation failure, optionally identifying an actual blocking plan."""
    def __init__(self,message,*,cell=None,holder=None,expected_release=None,holder_version=None,requester_version=None):
        super().__init__(message)
        self.cell=cell;self.holder=holder;self.expected_release=expected_release
        self.holder_version=holder_version;self.requester_version=requester_version

class ReservationTable:
    def __init__(self, rows, cols, *, cell_size, half_row, half_col, time_buffer, warehouse_map=None):
        if warehouse_map is not None:
            from gridfleet.map import WarehouseMap
            if not isinstance(warehouse_map,WarehouseMap) or (rows,cols,cell_size)!=(warehouse_map.rows,warehouse_map.cols,warehouse_map.cell_size_meters):
                raise ValueError('reservation map mismatch')
            warehouse_map.validate()
        self.warehouse_map=warehouse_map
        self.rows=rows; self.cols=cols; self.cell_size=cell_size
        self.half_row=half_row; self.half_col=half_col; self.time_buffer=time_buffer
        self._plans={}
        self._pending=WeakValueDictionary()
        self.now=0.0

    def advance_to(self, at):
        if isinstance(at,bool) or not isinstance(at,(int,float)) or not isfinite(at) or at<self.now:
            raise ValueError('reservation clock must be finite and monotonic')
        self.now=float(at)

    def get(self,robot_id): return self._plans.get(robot_id)
    def robot_ids(self): return frozenset(self._plans)

    def _coverage(self,trajectory,half_row=None,half_col=None):
        row=self.half_row if half_row is None else half_row
        col=self.half_col if half_col is None else half_col
        if any(isinstance(x,bool) or not isinstance(x,(int,float)) or not isfinite(x) for x in (row,col)) or row+1e-12<self.half_row or col+1e-12<self.half_col:
            raise ValueError('footprint cannot be smaller than the table baseline')
        # Rounding tolerance never reduces the actual reserved envelope.
        row=max(row,self.half_row);col=max(col,self.half_col)
        return coverage(trajectory,self.rows,self.cols,cell_size=self.cell_size,
                        half_row=row,half_col=col,time_buffer=self.time_buffer)

    def _check(self,robot_id,intervals,blocked_cells,blocked_from=0):
        for candidate in intervals:
            if candidate.cell in blocked_cells and candidate.end>blocked_from:
                raise ReservationConflict(f'blocked cell {candidate.cell}',cell=candidate.cell)
            for other,plan in self._plans.items():
                if other==robot_id:continue
                for existing in plan.intervals:
                    if candidate.cell==existing.cell and candidate.start<existing.end and existing.start<candidate.end:
                        # Merge contiguous occupancy in the same held cell;
                        # indefinite parking has no known release event.
                        release=existing.end
                        while isfinite(release):
                            extended=max((item.end for item in plan.intervals
                                          if item.cell==candidate.cell and item.start<=release and item.end>release),default=release)
                            if extended==release:break
                            release=extended
                        raise ReservationConflict(f'cell {candidate.cell} conflicts with {other}',cell=candidate.cell,
                                                  holder=other,expected_release=release if isfinite(release) else None,holder_version=plan.version,
                                                  requester_version=self._plans[robot_id].version if robot_id in self._plans else None)

    def commit(self,robot_id,trajectory: Trajectory,*,blocked_cells=frozenset(),half_row=None,half_col=None):
        if self.now!=0:
            raise ValueError('initial robot reservations must be committed at time zero')
        if not isinstance(robot_id,str) or not robot_id or robot_id in self._plans:
            raise ValueError('invalid robot ID or already reserved')
        intervals=self._coverage(trajectory,half_row,half_col)
        self._check(robot_id,intervals,blocked_cells)
        result=ReservationPlan(robot_id,1,trajectory,intervals,0.0,0.0,
                               max(self.half_row,half_row if half_row is not None else self.half_row),
                               max(self.half_col,half_col if half_col is not None else self.half_col))
        self._plans[robot_id]=result
        return result

    def propose_at_stop(self,robot_id,trajectory: Trajectory,at: float,*,blocked_cells=frozenset(),half_row=None,half_col=None,locked_until=None):
        old=self._plans.get(robot_id)
        if old is None: raise ValueError('robot has no existing plan')
        if isinstance(at,bool) or not isinstance(at,(int,float)) or not isfinite(at) or at<max(old.effective_time,old.locked_until,self.now):
            raise ValueError('invalid replacement time')
        if locked_until is None:locked_until=at
        if isinstance(locked_until,bool) or not isinstance(locked_until,(int,float)) or not isfinite(locked_until) or locked_until<at:
            raise ValueError('invalid atomic operation lock')
        if abs(old.trajectory.velocity_at(at))>1e-10:
            raise ValueError('replacement requires a full stop')
        if trajectory.start_time != at or trajectory.initial != old.trajectory.position_at(at):
            raise ValueError('new trajectory must begin at the current stop')
        new=self._coverage(trajectory,half_row,half_col)
        # Preserve execution and a conservative temporal cushion around the stop.
        cutoff=at+self.time_buffer
        prefix=[CellInterval(x.cell,x.start,min(x.end,cutoff)) for x in old.intervals if x.start<cutoff]
        future=[CellInterval(x.cell,max(x.start,max(0,at-self.time_buffer)),x.end)
                for x in new if x.end>max(0,at-self.time_buffer)]
        combined=tuple(prefix+future)
        self._check(robot_id,combined,blocked_cells,at)
        proposal=ReservationProposal(robot_id,old.version,trajectory,combined,at,frozenset(blocked_cells),locked_until,
                                     max(self.half_row,half_row if half_row is not None else self.half_row),
                                     max(self.half_col,half_col if half_col is not None else self.half_col))
        self._pending[id(proposal)]=proposal
        return proposal

    def commit_proposal(self,proposal: ReservationProposal,*,blocked_cells=frozenset()):
        if not isinstance(proposal,ReservationProposal) or self._pending.get(id(proposal)) is not proposal:
            raise ValueError('proposal was not created by this reservation table')
        old=self._plans.get(proposal.robot_id)
        if old is None or old.version!=proposal.expected_version:
            raise ReservationConflict('reservation version changed since proposal')
        if proposal.effective_time<self.now:
            raise ReservationConflict('reservation proposal is in the past')
        self._check(proposal.robot_id,proposal.intervals,proposal.blocked_cells|frozenset(blocked_cells),proposal.effective_time)
        result=ReservationPlan(proposal.robot_id,old.version+1,proposal.trajectory,proposal.intervals,proposal.effective_time,proposal.locked_until,proposal.half_row,proposal.half_col)
        self._plans[proposal.robot_id]=result
        self._pending.pop(id(proposal),None)
        return result

    def replace_at_stop(self,robot_id,trajectory: Trajectory,at: float,*,blocked_cells=frozenset(),half_row=None,half_col=None,locked_until=None):
        proposal=self.propose_at_stop(robot_id,trajectory,at,blocked_cells=blocked_cells,half_row=half_row,half_col=half_col,locked_until=locked_until)
        return self.commit_proposal(proposal,blocked_cells=blocked_cells)
