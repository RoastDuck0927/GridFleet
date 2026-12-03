"""Temporal stationary-pallet occupancy, independent of traffic ownership.

This is a validation primitive. Changes must be committed together with cargo
and vehicle reservations by a future single-writer coordinator.
"""
from dataclasses import dataclass,replace
from math import inf,isfinite
from gridfleet.map import WarehouseMap
from gridfleet.occupancy import CellInterval

@dataclass(frozen=True)
class PalletInterval:
    cargo_id: str
    cell: tuple[int,int]
    start: float
    end: float = inf

class InventoryTimeline:
    def __init__(self,warehouse_map: WarehouseMap):
        warehouse_map.validate();self.map=warehouse_map;self._items=[];self._ever_stored=set();self.now=0.0
    def copy_for_projection(self):
        """Copy mutable timeline containers while sharing verified immutable values."""
        from copy import deepcopy
        from gridfleet.dstar import _navigation_map_is_immutable
        standard=(type(self) is InventoryTimeline
                  and set(self.__dict__)=={"map","_items","_ever_stored","now"}
                  and _navigation_map_is_immutable(self.map)
                  and type(self._items) is list and type(self._ever_stored) is set
                  and type(self.now) in (int,float)
                  and all(type(cid) is str for cid in self._ever_stored)
                  and all(type(item) is PalletInterval and type(item.cargo_id) is str
                          and type(item.cell) is tuple and len(item.cell)==2
                          and all(type(v) is int for v in item.cell)
                          and type(item.start) in (int,float) and type(item.end) in (int,float)
                          for item in self._items))
        if not standard:return deepcopy(self)
        result=object.__new__(InventoryTimeline)
        result.map=self.map;result._items=self._items.copy()
        result._ever_stored=self._ever_stored.copy();result.now=self.now
        return result

    def advance_to(self,at: float):
        if isinstance(at,bool) or not isinstance(at,(int,float)) or not isfinite(at) or at<self.now:
            raise ValueError('inventory clock must be finite and monotonic')
        self.now=float(at)
    @property
    def intervals(self):return tuple(self._items)
    def add(self,item: PalletInterval):
        if not isinstance(item,PalletInterval) or not isinstance(item.cargo_id,str) or not item.cargo_id:
            raise ValueError('invalid pallet interval')
        if not isinstance(item.cell,tuple) or len(item.cell)!=2 or any(type(x) is not int for x in item.cell):raise ValueError('invalid pallet cell')
        r,c=item.cell
        if not (0<=r<self.map.rows and 0<=c<self.map.cols) or self.map.grid[r][c]!='S':raise ValueError('pallet must occupy storage')
        if isinstance(item.start,bool) or not isinstance(item.start,(int,float)) or not isfinite(item.start) or item.start<self.now:
            raise ValueError('invalid interval start')
        if isinstance(item.end,bool) or not isinstance(item.end,(int,float)) or item.end != inf:
            raise ValueError('pallet occupancy can end only at an actual pickup')
        if item.cargo_id in self._ever_stored:
            raise ValueError('stored cargo cannot be stored again')
        for previous in self._items:
            if previous.cell==item.cell and previous.start<item.end and item.start<previous.end:
                raise ValueError('overlapping pallet position')
        self._items.append(item);self._ever_stored.add(item.cargo_id)
    def cancel_future(self,cargo_id: str):
        """Cancel only a not-yet-started planned pallet interval."""
        matches=[i for i,item in enumerate(self._items) if item.cargo_id==cargo_id and item.start>self.now]
        if len(matches)!=1:raise ValueError('no uniquely cancellable future pallet')
        del self._items[matches[0]];self._ever_stored.remove(cargo_id)

    def close_on_pickup(self,cargo_id: str,at: float):
        if isinstance(at,bool) or not isinstance(at,(int,float)) or not isfinite(at) or at<0:raise ValueError('invalid pickup time')
        if at!=self.now:raise ValueError('pickup must occur at current logical time')
        matches=[i for i,x in enumerate(self._items) if x.cargo_id==cargo_id and x.start<=at<x.end]
        if len(matches)!=1:raise ValueError('no unique stationary pallet at pickup time')
        idx=matches[0]
        if self._items[idx].start==at:del self._items[idx]
        else:self._items[idx]=replace(self._items[idx],end=float(at))
    def conflicts_after_pickup(self,coverage: tuple[CellInterval,...],cargo_id: str,at: float):
        """Check a hypothetical pickup without mutating or copying the timeline."""
        if isinstance(at,bool) or not isinstance(at,(int,float)) or not isfinite(at) or at<self.now:
            raise ValueError('inventory clock must be finite and monotonic')
        matches=[i for i,item in enumerate(self._items) if item.cargo_id==cargo_id and item.start<=at<item.end]
        if len(matches)!=1:raise ValueError('no unique stationary pallet at pickup time')
        return self._conflicts(coverage,loaded=True,pickup=(matches[0],float(at)))

    def conflicts(self,coverage: tuple[CellInterval,...], *, loaded: bool):
        return self._conflicts(coverage,loaded=loaded)

    def _conflicts(self,coverage,*,loaded,pickup=None):
        if type(loaded) is not bool:raise ValueError('loaded must be boolean')
        found=set();by_cell={}
        if loaded:
            for index,pallet in enumerate(self._items):
                by_cell.setdefault(pallet.cell,[]).append((index,pallet))
        for vehicle in coverage:
            if not isinstance(vehicle,CellInterval) or not isinstance(vehicle.cell,tuple) or len(vehicle.cell)!=2 or any(type(x) is not int for x in vehicle.cell) or not (0<=vehicle.cell[0]<self.map.rows and 0<=vehicle.cell[1]<self.map.cols):
                raise ValueError('invalid vehicle cell')
            if isinstance(vehicle.start,bool) or not isinstance(vehicle.start,(int,float)) or not isfinite(vehicle.start) or vehicle.start<0 or isinstance(vehicle.end,bool) or not isinstance(vehicle.end,(int,float)) or (not isfinite(vehicle.end) and vehicle.end!=inf) or vehicle.end<=vehicle.start:
                raise ValueError('invalid vehicle occupancy')
            if not loaded:continue
            for index,pallet in by_cell.get(vehicle.cell,()):
                end=pallet.end
                if pickup is not None and index==pickup[0]:
                    end=pickup[1]
                    if end==pallet.start:continue
                if vehicle.cell==pallet.cell and vehicle.start<end and pallet.start<vehicle.end:
                    found.add((pallet.cargo_id,pallet.cell))
        return tuple(sorted(found))
