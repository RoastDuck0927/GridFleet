"""Validate and freeze JSON scenario input for runs and saved scenarios."""
from dataclasses import asdict,fields
from gridfleet.config import ScenarioConfig
from gridfleet.map import WarehouseMap
from gridfleet.priority import PriorityWeights
from gridfleet.scenario import AlgorithmSettings,Scenario
from gridfleet.storage import DynamicWeights,InitialWeights
from gridfleet.workload import Inbound,Outbound,Workload


def _normalize_float_fields(cls,values):
    # JavaScript serializes 1.0 as 1; preserve stable scenario fingerprints
    # for numerically identical physical and weight parameters.
    result=dict(values)
    for field in fields(cls):
        value=result.get(field.name)
        if field.type is float and type(value) is int:result[field.name]=float(value)
    return result


def parse_scenario(data):
    try:
        raw=data['workload'];config=_normalize_float_fields(ScenarioConfig,data.get('config',{}));algorithm=dict(data.get('algorithms',{}))
        if 'inbound_queue_capacities' in config:config['inbound_queue_capacities']=tuple(tuple(x) for x in config['inbound_queue_capacities'])
        for field,cls in (('initial_weights',InitialWeights),('dynamic_weights',DynamicWeights),('priority_weights',PriorityWeights)):
            if field in algorithm:algorithm[field]=cls(**_normalize_float_fields(cls,algorithm[field]))
        work=Workload(tuple(Inbound(**x) for x in raw['inbound']),tuple(Outbound(**x) for x in raw['outbound']),tuple(raw['initial']))
        return Scenario.create(WarehouseMap.from_dict(data['map']),work,ScenarioConfig(**config),AlgorithmSettings(**algorithm))
    except (KeyError,TypeError,AttributeError) as exc:raise ValueError('invalid scenario input') from exc


def scenario_data(scenario):
    return {'schemaVersion':1,'scenarioHash':scenario.content_hash,'map':scenario.warehouse_map.to_dict(),
            'workload':asdict(scenario.workload),'config':asdict(scenario.config),'algorithms':asdict(scenario.algorithms)}
