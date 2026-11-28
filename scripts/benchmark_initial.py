#!/usr/bin/env python3
"""Reproducible initial-layout measurement; not a complete run benchmark."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import resource
import subprocess
import sys
from time import perf_counter

from gridfleet.cli import _write_json_atomic
from gridfleet.map import default_map
from gridfleet.storage import InitialCargo,InitialWeights,optimize_initial,validate_temporal


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--count',type=int,default=None,help='initial cargo count; defaults to 60 percent of storage')
    p.add_argument('--beam',type=int,default=8)
    p.add_argument('--release-interval',type=float,default=100)
    p.add_argument('--progress-every',type=int,default=50)
    p.add_argument('--output',type=Path,required=True)
    args=p.parse_args()
    if args.progress_every<=0:p.error('progress interval must be positive')
    m=default_map();capacity=sum(row.count('S') for row in m.grid)
    count=int(capacity*.6) if args.count is None else args.count
    if count<0 or args.release_interval<0:p.error('count and release interval must be nonnegative')
    cargo=tuple(InitialCargo(f'cargo-{i:04}',i*args.release_interval,'OUT-01') for i in range(count))
    def git_state():
        revision=subprocess.run(['git','rev-parse','HEAD'],capture_output=True,text=True,check=True).stdout.strip()
        dirty=bool(subprocess.run(['git','status','--porcelain'],capture_output=True,text=True,check=True).stdout.strip())
        return revision,dirty
    git_start,dirty_start=git_state()
    start=perf_counter()
    def progress(event):
        if event.completed%args.progress_every==0:
            print(json.dumps(asdict(event)|{'elapsedSeconds':round(perf_counter()-start,3)}),flush=True)
    result=optimize_initial(m,cargo,beam_width=args.beam,progress=progress)
    verification=validate_temporal(m,result.stocks)
    if not verification.valid or len(result.stocks)!=count:raise RuntimeError('layout did not pass complete validation')
    elapsed=perf_counter()-start
    git_end,dirty_end=git_state()
    rss=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    rss_bytes=int(rss if sys.platform=='darwin' else rss*1024)
    data={'schemaVersion':1,'purpose':'initial-layout benchmark, not a simulation','gitCommit':git_start,'gitCommitAtFinish':git_end,
          'workingTreeDirtyAtStart':dirty_start,'workingTreeDirtyAtFinish':dirty_end,
          'sourceChangedDuringRun':git_start!=git_end or dirty_start or dirty_end,
          'map':m.to_dict(),'storageCapacity':capacity,'cargoCount':count,'beamWidth':args.beam,
          'releaseIntervalSeconds':args.release_interval,'initialWeights':asdict(InitialWeights()),
          'elapsedSeconds':elapsed,'peakRssBytes':rss_bytes,'candidateCount':result.explored_candidates,
          'score':result.score,'scoreBreakdown':dict(result.score_breakdown),
          'inventory':[asdict(x) for x in result.stocks],
          'searchEvidence':[asdict(x) for x in result.evidence],
          'revalidationEvidence':[asdict(x) for x in verification.evidence]}
    _write_json_atomic(args.output,data)
    print(json.dumps({'complete':True,'cargoCount':count,'candidateCount':result.explored_candidates,
                      'elapsedSeconds':elapsed,'peakRssBytes':rss_bytes,'output':str(args.output)}),flush=True)

if __name__=='__main__':main()
