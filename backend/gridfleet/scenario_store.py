"""Local SQLite persistence for validated immutable input scenarios."""
from datetime import datetime,timezone
from hashlib import sha256
import json
from pathlib import Path
import re
import sqlite3
from uuid import uuid4


def canonical(data):
    return json.dumps(data,ensure_ascii=False,sort_keys=True,separators=(',',':'),allow_nan=False)


class ScenarioStore:
    def __init__(self,root):self.root=Path(root);self.path=self.root/'scenarios.sqlite3'
    def _connect(self):
        self.root.mkdir(parents=True,exist_ok=True)
        db=sqlite3.connect(self.path)
        db.execute('CREATE TABLE IF NOT EXISTS scenarios (id TEXT PRIMARY KEY, name TEXT NOT NULL, created_utc TEXT NOT NULL, scenario_hash TEXT NOT NULL, content TEXT NOT NULL, checksum TEXT NOT NULL)')
        return db
    def save(self,name,data):
        if not isinstance(name,str) or not name.strip() or name!=name.strip() or len(name)>120:
            raise ValueError('scenario name must be a nonempty trimmed string of at most 120 characters')
        encoded=canonical(data);checksum=sha256(encoded.encode()).hexdigest();ident=uuid4().hex;created=datetime.now(timezone.utc).isoformat()
        try:
            with self._connect() as db:db.execute('INSERT INTO scenarios VALUES (?,?,?,?,?,?)',(ident,name,created,data['scenarioHash'],encoded,checksum))
        except (sqlite3.Error,OSError) as exc:raise ValueError(f'cannot save scenario: {exc}') from exc
        return {'id':ident,'name':name,'created_utc':created,'scenario_hash':data['scenarioHash']}
    def list(self):
        if not self.path.exists():return []
        try:
            with self._connect() as db:
                db.row_factory=sqlite3.Row
                return [dict(row) for row in db.execute('SELECT id,name,created_utc,scenario_hash FROM scenarios ORDER BY created_utc,id')]
        except (sqlite3.Error,OSError) as exc:raise ValueError(f'cannot read scenarios: {exc}') from exc
    def load(self,ident):
        if not isinstance(ident,str) or re.fullmatch(r'[0-9a-f]{32}',ident) is None:raise ValueError('invalid scenario ID')
        if not self.path.exists():raise ValueError('scenario not found')
        try:
            with self._connect() as db:row=db.execute('SELECT name,scenario_hash,content,checksum FROM scenarios WHERE id=?',(ident,)).fetchone()
        except (sqlite3.Error,OSError) as exc:raise ValueError(f'cannot read scenario: {exc}') from exc
        if row is None:raise ValueError('scenario not found')
        name,scenario_hash,encoded,checksum=row
        if sha256(encoded.encode()).hexdigest()!=checksum:raise ValueError('scenario checksum mismatch')
        try:data=json.loads(encoded)
        except (ValueError,TypeError) as exc:raise ValueError('invalid scenario content') from exc
        if not isinstance(data,dict) or data.get('scenarioHash')!=scenario_hash:raise ValueError('scenario hash mismatch')
        return {'id':ident,'name':name,'scenario':data}
