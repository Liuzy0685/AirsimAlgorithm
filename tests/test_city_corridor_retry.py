from dataclasses import replace
import json
from pathlib import Path
from planners.cbmba_astar import CbmbaAStarPlanner,CbmbaParams


def snapshot():
    return json.loads((Path(__file__).parent/'fixtures/city_stall_no_route.json').read_text())


def test_recorded_stall_retries_domain_with_same_obstacles_and_budget():
    s=snapshot();req=s['request'];p=CbmbaParams(**s['planner_config'])
    before=CbmbaAStarPlanner(p)
    a=before.plan_with_result(req['obstacles'],req['start'],req['goal'])
    assert not a.success and a.failure_reason=='no_route'
    after=CbmbaAStarPlanner(replace(p,retry_corridor_xy_m=30.))
    b=after.plan_with_result(req['obstacles'],req['start'],req['goal'])
    assert b.success and b.corridor_retry_used and b.search_corridor_m==30.
    assert before._grid==after._grid
    assert b.path_world[0]==req['start'] and b.path_world[-1]==req['goal']
    assert b.nodes_expanded<=p.max_search_nodes
    assert after.params.planning_bounds_xy_m==p.planning_bounds_xy_m
    assert b.max_lateral_deviation_m>12.
    # Every resulting segment still obeys the original padded geometry.
    for x,y in zip(b.path_world,b.path_world[1:]):
        assert after._continuous_connector_clear(x,y,req['obstacles'],p)


def test_real_occupied_start_never_triggers_corridor_retry():
    p=CbmbaParams(horizontal_only=True,retry_corridor_xy_m=30.)
    result=CbmbaAStarPlanner(p).plan_with_result([dict(position=[0,0,0],size=2)], [0,0,0],[10,0,0])
    assert not result.success and result.failure_reason=='start_occupied'
    assert not result.corridor_retry_used


def test_search_budget_exhaustion_never_triggers_second_search():
    s=snapshot();req=s['request']
    p=CbmbaParams(**s['planner_config'])
    p=replace(p,retry_corridor_xy_m=30.,max_search_nodes=1)
    result=CbmbaAStarPlanner(p).plan_with_result(req['obstacles'],req['start'],req['goal'])
    assert not result.success and not result.corridor_retry_used
    assert result.nodes_expanded<=1
