"""Durable local archive of actual completed or safely stopped runs."""
from datetime import datetime, timezone
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import sqlite3
import tempfile

from gridfleet.journal import open_journal


def _encoded(value):
    return (json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(',', ':'), allow_nan=False)+'\n').encode()


def _id(value):
    if not isinstance(value,str) or re.fullmatch(r'[0-9a-f]{32}',value) is None:
        raise ValueError('invalid run ID')
    return value


def _validate(report, envelope):
    replay=open_journal(envelope)
    payload=envelope['payload']
    if payload['schemaVersion']!=2:
        raise ValueError('archive requires a complete frozen scenario')
    run_id=_id(payload['runId'])
    if (report['scenarioHash']!=payload['scenarioHash'] or report['config']!=payload['config']
            or report['algorithms']!=payload['algorithms'] or report['status']['status']!=payload['status']
            or report['status']['logical_seconds']!=replay.duration):
        raise ValueError('report and journal disagree')
    return run_id,replay


class RunArchive:
    def __init__(self, root):
        self.root=Path(root)
        self.database=self.root/'runs.sqlite3'
        self.files=self.root/'runs'

    def _connect(self, create=False):
        if create:
            self.files.mkdir(parents=True,exist_ok=True)
            db=sqlite3.connect(self.database)
            db.execute('''CREATE TABLE IF NOT EXISTS runs (
                run_id TEXT PRIMARY KEY, scenario_hash TEXT NOT NULL, created_utc TEXT NOT NULL,
                engine_version TEXT NOT NULL, status TEXT NOT NULL, duration REAL NOT NULL,
                report_sha256 TEXT NOT NULL, journal_sha256 TEXT NOT NULL)''')
            return db
        if not self.database.is_file():raise ValueError('archive does not exist')
        return sqlite3.connect(self.database.resolve().as_uri()+'?mode=ro',uri=True)

    def store(self, report, envelope):
        try:run_id,replay=_validate(report,envelope)
        except (KeyError,TypeError) as exc:raise ValueError('invalid archive record') from exc
        report_bytes=_encoded(report);journal_bytes=_encoded(envelope)
        hashes=[sha256(content).hexdigest() for content in (report_bytes,journal_bytes)]
        paths=[self.files/(run_id+'.report.json'),self.files/(run_id+'.journal.json')]
        created=[];temps=[]
        try:
            with self._connect(create=True) as db:
                for path,content in zip(paths,(report_bytes,journal_bytes)):
                    with tempfile.NamedTemporaryFile(dir=self.files,prefix='.gridfleet-',delete=False) as tmp:
                        temps.append(Path(tmp.name));tmp.write(content);tmp.flush();os.fsync(tmp.fileno())
                    os.link(temps[-1],path);created.append(path)
                db.execute('INSERT INTO runs VALUES (?,?,?,?,?,?,?,?)',
                    (run_id,report['scenarioHash'],datetime.now(timezone.utc).isoformat(),report['engineVersion'],
                     report['status']['status'],replay.duration,*hashes))
        except (sqlite3.Error,OSError) as exc:
            for path in created:path.unlink(missing_ok=True)
            raise ValueError(f'could not store run: {exc}') from exc
        finally:
            for path in temps:path.unlink(missing_ok=True)
        return run_id

    def list(self):
        try:
            with self._connect() as db:
                db.row_factory=sqlite3.Row
                return [dict(row) for row in db.execute('SELECT run_id, scenario_hash, created_utc, engine_version, status, duration FROM runs ORDER BY created_utc, run_id')]
        except sqlite3.Error as exc:raise ValueError(f'cannot read archive: {exc}') from exc

    def load(self, run_id):
        run_id=_id(run_id)
        try:
            with self._connect() as db:
                row=db.execute('SELECT scenario_hash,engine_version,status,duration,report_sha256,journal_sha256 FROM runs WHERE run_id=?',(run_id,)).fetchone()
            if row is None:raise ValueError('run not found')
            contents=[(self.files/(run_id+suffix)).read_bytes() for suffix in ('.report.json','.journal.json')]
            if any(sha256(content).hexdigest()!=expected for content,expected in zip(contents,row[4:])):
                raise ValueError('archive file checksum mismatch')
            report,envelope=[json.loads(content) for content in contents]
            found,replay=_validate(report,envelope)
            if (found!=run_id or report['scenarioHash']!=row[0] or report['engineVersion']!=row[1]
                    or report['status']['status']!=row[2] or replay.duration!=row[3]):
                raise ValueError('archive index mismatch')
            return report,envelope
        except (sqlite3.Error,OSError,KeyError,TypeError,json.JSONDecodeError) as exc:
            raise ValueError(f'cannot read archived run: {exc}') from exc
