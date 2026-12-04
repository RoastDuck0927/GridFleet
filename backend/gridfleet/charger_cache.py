"""Bounded LRU path cache indexed by immutable navigation endpoints."""
from collections import OrderedDict


class ChargerPathCache(OrderedDict):
    def __init__(self,group_size=3):
        super().__init__();self.groups={};self.group_size=group_size

    def __setitem__(self,key,value):
        if key not in self:self.groups.setdefault(key[:self.group_size],OrderedDict())[key]=None
        super().__setitem__(key,value)

    def move_to_end(self,key,last=True):
        super().move_to_end(key,last=last);self.groups[key[:self.group_size]].move_to_end(key,last=last)

    def __delitem__(self,key):
        super().__delitem__(key);group=self.groups[key[:self.group_size]];del group[key]
        if not group:del self.groups[key[:self.group_size]]

    def popitem(self,last=True):
        key,value=super().popitem(last=last);group=self.groups[key[:self.group_size]];del group[key]
        if not group:del self.groups[key[:self.group_size]]
        return key,value

    def clear(self):
        super().clear();self.groups.clear()

    def candidates(self,prefix):
        group=self.groups.get(prefix)
        if group is not None:
            for key in reversed(group):yield key,self[key]
