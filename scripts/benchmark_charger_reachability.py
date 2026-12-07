import random
from collections import deque
from gridfleet.map import default_map
from gridfleet.charger_reachability import some_idle_cannot_reach_charger
class CountMap:
 def __init__(self,base): self.grid=base.grid;self.facilities=base.facilities;self.base=base;self.visited=0
 def neighbors(self,*cell): self.visited+=1;return self.base.neighbors(*cell)
def baseline(w,occupied,starts):
 starts=set(starts)
 if not starts:return False
 blocked=set(occupied)-starts;goals={(f.row,f.col) for f in w.facilities if f.type=='CHARGING'}-blocked
 reached=set(goals);q=deque(goals)
 while q:
  node=q.popleft()
  for n in w.neighbors(*node):
   if n not in reached and n not in blocked and w.grid[n[0]][n[1]]!='X':reached.add(n);q.append(n)
 return not starts<=reached
rng=random.Random(205);m=default_map();cells=[(r,c) for r in range(m.rows) for c in range(m.cols) if m.grid[r][c] in 'AS'];old=new=0
for i in range(200):
 starts=rng.sample(cells,30);blocked=set(rng.sample(cells,30));a=CountMap(m);b=CountMap(m)
 x=baseline(a,blocked,starts);y=some_idle_cannot_reach_charger(b,blocked,starts)
 if x!=y:raise AssertionError(i)
 old+=a.visited;new+=b.visited
print('synthetic_cases=200 baseline_neighbor_expansions=%d early_exit_neighbor_expansions=%d'%(old,new))
