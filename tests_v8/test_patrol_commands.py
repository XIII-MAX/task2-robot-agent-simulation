from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from closed_loop_v8.exploration import SearchState
from closed_loop_v8.patrol_commands import PatrolCommands, parse_instruction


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


def test_natural_height_command_reaches_safe_altitude(control):
    control.adapter.scenario = {'aerial_flight_band': [8., 14.]}
    control.adapter.state.return_value = {'position': [0., 0., 10.]}
    control.adapter.surface_map.aerial_is_safe.return_value = True
    control.adapter.surface_map.z.return_value = 1.
    body = dict(run_id='platform_demo', actor='U1', action='text', instruction='请飞低一些。')
    order = control.dispatch(body, 2.)
    assert order['target'] == [0., 0., 9.]
    assert control.override('U1', {}, control.adapter.state.return_value, 3.)['target'] == order['target']
    settled = {'position': [0., 0., 9.04], 'velocity': [0., 0., .03]}
    assert control.override('U1', {}, settled, 4.)['skill'] == 'hold'
    assert control.orders['U1']['status'] == 'arrived'
    assert control.actors['U1'].search.cruise_altitude == 9.


def test_natural_language_stays_within_supported_actions():
    assert parse_instruction('下降 ２ 米') == ('altitude', -2.)
    assert parse_instruction('前往分区 g-1-001') == ('visit', 'G-1-001')
    with pytest.raises(ValueError):
        parse_instruction('升高 100 米')
    with pytest.raises(ValueError):
        parse_instruction('先停止再飞低一些')


def test_h1_pause_preserves_maintenance_interlock(control):
    control.maintenance = Mock(patrol_phase='standby')
    with pytest.raises(ValueError, match='完成复检'):
        submit(control, 'pause', actor='H1')
    control.maintenance.patrol_phase = 'patrolling'
    assert submit(control, 'pause', actor='H1')['status'] == 'paused'
    control.maintenance.set_patrol_paused.assert_called_once_with(True, 2.)
    control.adapter.stop.assert_not_called()
