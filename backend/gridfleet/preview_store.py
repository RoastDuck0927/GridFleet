"""Durable storage for actual sampled development-preview runs."""
from datetime import datetime,timezone
import hashlib
import json
from math import isfinite
import os
from pathlib import Path
import re
import sqlite3

class PreviewStore:
    def __init__(self,root):
        self.root=Path(root);self.runs=self.root/"runs";self.runs.mkdir(parents=True,exist_ok=True)
        self.database=self.root/"preview.sqlite3"
        with self._connect() as db:
            db.execute("""CREATE TABLE IF NOT EXISTS runs (
                id TEXT PRIMARY KEY, created_utc TEXT NOT NULL, robots INTEGER NOT NULL,
                seed INTEGER NOT NULL, planned INTEGER NOT NULL, completed INTEGER NOT NULL,
                failed INTEGER NOT NULL, unfinished INTEGER NOT NULL, duration REAL NOT NULL,
                scenario_hash TEXT NOT NULL, trace_name TEXT NOT NULL UNIQUE, trace_sha256 TEXT NOT NULL)""")
    def _connect(self):
        return sqlite3.connect(self.database,timeout=5)
    @staticmethod
    def _id(run_id):
        if not isinstance(run_id,str) or re.fullmatch(r"[0-9a-f]{32}",run_id) is None:raise ValueError("invalid run ID")
        return run_id
    def pending(self,run_id):return self.runs/(self._id(run_id)+".pending.json")
    def save(self,run_id,pending,robots,seed):
        run_id=self._id(run_id);pending=Path(pending)
        if pending!=self.pending(run_id):raise ValueError("invalid pending trace")
        blob=pending.read_bytes();data=json.loads(blob)
        fields=("planned","completed","failed","unfinished")
        if (data.get("status")!="COMPLETED" or data.get("robots")!=robots or data.get("seed")!=seed
                or any(type(data.get(k)) is not int or data[k]<0 for k in fields)
                or data["planned"]!=data["completed"]+data["failed"]+data["unfinished"]
                or isinstance(data.get("duration"),bool) or not isinstance(data.get("duration"),(int,float))
                or not isfinite(data["duration"]) or data["duration"]<0
                or not isinstance(data.get("frames"),list) or not data["frames"]
                or not isinstance(data.get("scenarioHash"),str) or re.fullmatch(r"[0-9a-f]{64}",data["scenarioHash"]) is None):
            raise ValueError("invalid completed preview trace")
        name=run_id+".json";final=self.runs/name
        if final.exists():raise ValueError("run already exists")
        created=datetime.now(timezone.utc).isoformat();digest=hashlib.sha256(blob).hexdigest()
        os.replace(pending,final)
        try:
            with self._connect() as db:
                db.execute("INSERT INTO runs VALUES (?,?,?,?,?,?,?,?,?,?,?,?)",(run_id,created,robots,seed,
                    data["planned"],data["completed"],data["failed"],data["unfinished"],data["duration"],data["scenarioHash"],name,digest))
        except Exception:
            final.unlink(missing_ok=True);raise
    def list(self,limit=30):
        with self._connect() as db:
            rows=db.execute("SELECT id,created_utc,robots,seed,planned,completed,failed,unfinished,duration,scenario_hash FROM runs ORDER BY rowid DESC LIMIT ?",(limit,)).fetchall()
        keys=("id","createdUtc","robots","seed","planned","completed","failed","unfinished","duration","scenarioHash")
        return [dict(zip(keys,row)) for row in rows]
    def trace(self,run_id):
        run_id=self._id(run_id)
        with self._connect() as db:row=db.execute("SELECT trace_name,trace_sha256 FROM runs WHERE id=?",(run_id,)).fetchone()
        if row is None:raise KeyError(run_id)
        if row[0]!=run_id+".json":raise ValueError("invalid stored trace name")
        blob=(self.runs/row[0]).read_bytes()
        if hashlib.sha256(blob).hexdigest()!=row[1]:raise ValueError("stored trace checksum mismatch")
        return blob
