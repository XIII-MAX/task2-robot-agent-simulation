from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from closed_loop_v8.exploration import SearchState
from closed_loop_v8.patrol_commands import PatrolCommands


@pytest.fixture
def control():
    fleet = {'G1': 'ground', 'U1': 'aerial'}
    pair = dict(id='P1', air='U1', ground='G1', air_sector='UP', ground_sector='GP')
    sectors = [
        dict(id='G-1', kind='ground', position=[3., 0.], eligible_actors=['G1']),
        dict(id='G-2', kind='ground', position=[6., 0.], eligible_actors=['G2']),
        dict(id='U-1', kind='aerial', position=[3., 0.]),
    ]
    settings = dict(sectors=sectors, patrol_pairs=[pair])
    actors = {}
    for robot, kind in fleet.items():
        search = SearchState(robot, kind, fleet, settings, Mock())
        search.advance(0., {'position': [0., 0., 10. if kind == 'aerial' else 0.]})
        search.pair_arrival = {'sim_time': 1.}
        search.partner_report = {'received_at': 1.}
        actors[robot] = SimpleNamespace(started=True, search=search)
    return PatrolCommands('platform_demo', actors, Mock(), None, {'G1': Future(), 'U1': Future()}, Mock())


def submit(control, action, **payload):
    return control.dispatch(dict({'run_id': 'platform_demo', 'actor': 'G1', 'action': action}, **payload), 2.)


def test_visit_uses_existing_path_and_waits_after_physical_arrival(control):
    order = submit(control, 'visit', sector='G-1')
    assert order['status'] == 'queued' and order['source'] == 'operator'
    assert control.invalidated == {control.pending['G1']}
    control.adapter.stop.assert_called_once_with('G1')
    search = control.actors['G1'].search
    assert search.command()['target'] == [3., 0.]
    assert not control.active('U1')
    control.motion_status('G1', 'moving', 3.)
    arrived = {'position': [3., 0., 0.]}
    search.advance(9., arrived)
    command = control.override('G1', search.command(), arrived, 9.)
    assert command['reason'] == 'operator_hold'
    assert control.orders['G1']['status'] == 'arrived'
    assert submit(control, 'resume')['status'] == 'resumed'
    assert not control.active('G1')


def test_rejects_stale_wrong_sector_and_unsafe_handoff(control):
    with pytest.raises(ValueError, match='任务已切换'):
        submit(control, 'pause', run_id='previous_run')
    with pytest.raises(ValueError, match='巡检范围'):
        submit(control, 'visit', sector='G-2')
    with pytest.raises(ValueError, match='巡检范围'):
        submit(control, 'visit', sector='U-1')
    control.actors['U1'].search.partner_report = None
    with pytest.raises(ValueError, match='空地交接'):
        submit(control, 'pause')
    control.actors['U1'].search.partner_report = {'received_at': 1.}
    control.vision = SimpleNamespace(scout='G1', passed=False)
    with pytest.raises(ValueError, match='通道视觉巡检'):
        submit(control, 'pause')
    control.adapter.stop.assert_not_called()
    assert not control.orders
