"""Measure real optimized initialization for the V1 default workload."""
import json
from time import perf_counter
from gridfleet.config import ScenarioConfig
from gridfleet.initialize import initialize
from gridfleet.map import default_map
from gridfleet.scenario import Scenario
from gridfleet.workload import generate_workload

started=perf_counter()
warehouse=default_map()
workload=generate_workload(warehouse,seed=42,inbound_count=1000,initial_storage_rate=.6)
scenario=Scenario.create(warehouse,workload,ScenarioConfig(robot_count=30,seed=42))
print(json.dumps({"initial":len(workload.initial),"inbound":len(workload.inbound),
                  "scenario_seconds":perf_counter()-started}),flush=True)
def progress(item):
    if item.completed==1 or item.completed%25==0 or item.completed==item.total:
        print(json.dumps({"optimized":item.completed,"total":item.total,
                          "candidates":item.examined_candidates,"elapsed_seconds":perf_counter()-started}),flush=True)
world=initialize(scenario,progress=progress)
assert len(world.layout.stocks)==len(workload.initial)
world.flow.validate()
print(json.dumps({"status":"INITIALIZED","optimized":len(world.layout.stocks),
                  "robots":len(world.robot_positions),"elapsed_seconds":perf_counter()-started}),flush=True)
