"""Immutable validated scenario inputs and deterministic content fingerprint."""
from dataclasses import asdict, dataclass
from hashlib import sha256
from io import BytesIO
import json
from gridfleet.config import ScenarioConfig
from gridfleet.map import WarehouseMap
from gridfleet.priority import PriorityWeights
from gridfleet.storage import InitialWeights,DynamicWeights
from gridfleet.workload import Workload, load_workload, save_template

@dataclass(frozen=True)
class AlgorithmSettings:
    initial_weights: InitialWeights = InitialWeights()
    dynamic_weights: DynamicWeights = DynamicWeights()
    priority_weights: PriorityWeights = PriorityWeights()
    initial_beam_width: int = 8
    validator_max_states: int = 10000

    def __post_init__(self):
        if not isinstance(self.initial_weights,InitialWeights) or not isinstance(self.dynamic_weights,DynamicWeights) or not isinstance(self.priority_weights,PriorityWeights):
            raise ValueError('invalid algorithm weights')
        if any(type(x) is not int or x<=0 for x in (self.initial_beam_width,self.validator_max_states)):
            raise ValueError('algorithm limits must be positive integers')

@dataclass(frozen=True)
class Scenario:
    warehouse_map: WarehouseMap
    workload: Workload
    config: ScenarioConfig
    algorithms: AlgorithmSettings
    content_hash: str

    @classmethod
    def create(cls, warehouse_map: WarehouseMap, workload: Workload, config: ScenarioConfig,
               algorithms: AlgorithmSettings = AlgorithmSettings()):
        if not isinstance(warehouse_map,WarehouseMap) or not isinstance(workload,Workload) or not isinstance(config,ScenarioConfig) or not isinstance(algorithms,AlgorithmSettings):
            raise ValueError('invalid scenario components')
        # Reconstruct independent immutable objects and run the same validation
        # used for imported workbooks. Initial cargo positions are not supplied.
        frozen_map=WarehouseMap.from_dict(warehouse_map.to_dict())
        config.queue_capacities(f.id for f in frozen_map.facilities if f.type=='INBOUND')
        data=BytesIO();save_template(data,workload);data.seek(0)
        frozen_workload=load_workload(data,frozen_map)
        canonical={'schemaVersion':1,'map':frozen_map.to_dict(),'config':asdict(config),'algorithms':asdict(algorithms),
                   'workload':{'inbound':[asdict(x) for x in frozen_workload.inbound],
                               'outbound':[asdict(x) for x in frozen_workload.outbound],
                               'initial':list(frozen_workload.initial)}}
        encoded=json.dumps(canonical,ensure_ascii=False,sort_keys=True,separators=(',',':'),allow_nan=False).encode('utf-8')
        return cls(frozen_map,frozen_workload,config,algorithms,sha256(encoded).hexdigest())
