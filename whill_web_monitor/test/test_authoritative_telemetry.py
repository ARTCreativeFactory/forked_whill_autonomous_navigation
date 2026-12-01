from types import SimpleNamespace as NS
from whill_web_monitor.state import MonitorState
from whill_web_monitor.telemetry import diagnostic_rows


def test_producer_diagnostics_are_not_reclassified():
    row = NS(name='test', level=1, message='producer warning', hardware_id='robot',
             values=[NS(key='safety_state', value='degraded')])
    data = diagnostic_rows(NS(status=[row]))
    assert data[0]['level'] == 1
    assert data[0]['values']['safety_state'] == 'degraded'
    state = MonitorState([], 3.0)
    state.put('safety', data)
    assert state.snapshot()['safety'] == data
    state.stamps['safety'] -= 10
    assert state.snapshot()['safety'] is None


def test_event_does_not_infer_mission_progress():
    state = MonitorState([{'id':'wp001'}])
    assert state.waypoint_event({'mission_id':'x','sequence':1,'event':'reached','waypoint_id':'wp001'})
    result = state.snapshot()
    assert result['mission']['source'] == 'unavailable'
    assert result['mission']['current'] is None
    assert result['mission']['reached'] is None
    assert result['waypoint_event']['event'] == 'reached'


def test_system_state_is_used_without_direct_sensor_fallback():
    state = MonitorState([])
    state.put('whill', {'state':'ok'})
    assert state.snapshot()['whill']['state'] == 'unknown'
    state.put('system', {'whill':{'state':'error','power_on':True,'error':7}, 'feeds':{'urg_left':'lost'}})
    result = state.snapshot()
    assert result['whill']['error'] == 7
    assert result['whill']['state'] == 'error'
    assert result['sensors']['urg_left'] == 'lost'
