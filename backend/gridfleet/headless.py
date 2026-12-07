"""Run one frozen scenario using the real engine without any web dependency."""
from dataclasses import asdict
from time import monotonic

from gridfleet import __version__
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.metrics import fleet_resource_report,run_performance_report,run_status_report
from gridfleet.scenario import Scenario


def run_headless(scenario: Scenario, *, progress=None,record_journal=False):
    if not isinstance(scenario,Scenario) or type(record_journal) is not bool:raise ValueError("frozen scenario and journal flag required")
    started=monotonic()
    world=initialize(scenario,progress=progress)
    fleet=FleetMixedConcurrentDispatcher(world)
    journal=None
    if record_journal:
        from gridfleet.journal import RunJournal
        journal=RunJournal(scenario,fleet.runner)
    failure=None
    try:status=fleet.run()
    except Exception as exc:
        if fleet.runner.engine.status!='FAILED':raise
        failure=exc;status='FAILED'
    elapsed=monotonic()-started
    try:result=make_report(scenario,world,fleet,elapsed)
    except Exception as exc:
        if failure is not None:
            raise ValueError(f'{fleet.runner.engine.failure}; failed state could not be verified: {type(exc).__name__}: {exc}') from failure
        raise
    if result["status"]["status"]!=status:raise ValueError("engine status and report disagree")
    if journal is not None:result["journal"]=journal.finish()
    return result


def make_report(scenario,world,fleet,elapsed):
    world.flow.validate()
    report=run_status_report(fleet.runner)
    return {
        "schemaVersion":1,
        "engineVersion":__version__,
        "scenarioHash":scenario.content_hash,
        "config":asdict(scenario.config),
        "algorithms":asdict(scenario.algorithms),
        "wallSeconds":elapsed,
        "initialLayout":{
            "cargoCount":len(world.layout.stocks),
            "score":world.layout.score,
            "scoreBreakdown":dict(world.layout.score_breakdown),
            "examinedCandidates":world.layout.explored_candidates,
            "inventory":[asdict(item) for item in world.layout.stocks],
            "evidence":[asdict(item) for item in world.layout.evidence],
        },
        "status":asdict(report),
        "performance":asdict(run_performance_report(fleet.runner)),
        "robots":[asdict(item) for item in fleet_resource_report(world.clock)],
    }
