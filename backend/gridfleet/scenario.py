"""Immutable validated scenario inputs and deterministic content fingerprint."""
from dataclasses import asdict, dataclass
from hashlib import sha256
from io import BytesIO
import json
from gridfleet.config import ScenarioConfig
from gridfleet.map import WarehouseMap
from gridfleet.workload import Workload, load_workload, save_template

@dataclass(frozen=True)
class Scenario:
    warehouse_map: WarehouseMap
    workload: Workload
    config: ScenarioConfig
    content_hash: str

    @classmethod
    def create(cls, warehouse_map: WarehouseMap, workload: Workload, config: ScenarioConfig):
        if not isinstance(warehouse_map,WarehouseMap) or not isinstance(workload,Workload) or not isinstance(config,ScenarioConfig):
            raise ValueError('invalid scenario components')
        # Reconstruct independent immutable objects and run the same validation
        # used for imported workbooks. Initial cargo positions are not supplied.
        frozen_map=WarehouseMap.from_dict(warehouse_map.to_dict())
        data=BytesIO();save_template(data,workload);data.seek(0)
        frozen_workload=load_workload(data,frozen_map)
        canonical={'schemaVersion':1,'map':frozen_map.to_dict(),'config':asdict(config),
                   'workload':{'inbound':[asdict(x) for x in frozen_workload.inbound],
                               'outbound':[asdict(x) for x in frozen_workload.outbound],
                               'initial':list(frozen_workload.initial)}}
        encoded=json.dumps(canonical,ensure_ascii=False,sort_keys=True,separators=(',',':'),allow_nan=False).encode('utf-8')
        return cls(frozen_map,frozen_workload,config,sha256(encoded).hexdigest())
