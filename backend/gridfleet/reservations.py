"""Conservative cell-interval reservations; replacement only at a full stop."""
from dataclasses import dataclass
from math import isfinite
from gridfleet.motion import Trajectory
from gridfleet.occupancy import CellInterval, coverage

@dataclass(frozen=True)
class ReservationPlan:
    robot_id: str
    version: int
    trajectory: Trajectory
    intervals: tuple[CellInterval,...]
    effective_time: float

class ReservationConflict(ValueError):
    pass

class ReservationTable:
    def __init__(self, rows, cols, *, cell_size, half_row, half_col, time_buffer):
        self.rows=rows; self.cols=cols; self.cell_size=cell_size
        self.half_row=half_row; self.half_col=half_col; self.time_buffer=time_buffer
        self._plans={}

    def get(self,robot_id): return self._plans.get(robot_id)

    def _coverage(self,trajectory,half_row=None,half_col=None):
        return coverage(trajectory,self.rows,self.cols,cell_size=self.cell_size,
                        half_row=self.half_row if half_row is None else half_row,
                        half_col=self.half_col if half_col is None else half_col,time_buffer=self.time_buffer)

    def _check(self,robot_id,intervals,blocked_cells):
        for candidate in intervals:
            if candidate.cell in blocked_cells:
                raise ReservationConflict(f'blocked cell {candidate.cell}')
            for other,plan in self._plans.items():
                if other==robot_id:continue
                for existing in plan.intervals:
                    if candidate.cell==existing.cell and candidate.start<existing.end and existing.start<candidate.end:
                        raise ReservationConflict(f'cell {candidate.cell} conflicts with {other}')

    def commit(self,robot_id,trajectory: Trajectory,*,blocked_cells=frozenset(),half_row=None,half_col=None):
        if not isinstance(robot_id,str) or not robot_id or robot_id in self._plans:
            raise ValueError('invalid robot ID or already reserved')
        intervals=self._coverage(trajectory,half_row,half_col)
        self._check(robot_id,intervals,blocked_cells)
        result=ReservationPlan(robot_id,1,trajectory,intervals,0.0)
        self._plans[robot_id]=result
        return result

    def replace_at_stop(self,robot_id,trajectory: Trajectory,at: float,*,blocked_cells=frozenset(),half_row=None,half_col=None):
        old=self._plans.get(robot_id)
        if old is None: raise ValueError('robot has no existing plan')
        if isinstance(at,bool) or not isinstance(at,(int,float)) or not isfinite(at) or at<old.effective_time:
            raise ValueError('invalid replacement time')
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
        self._check(robot_id,combined,blocked_cells)
        result=ReservationPlan(robot_id,old.version+1,trajectory,combined,at)
        self._plans[robot_id]=result
        return result
