"""Cases written for this repo, separate from the public benchmark samples."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'benchmark'))
from adapter import Guard  # noqa: E402


def episode(*frames, every=100):
    """Each frame is (sensors, action) or (sensors, action, approval)."""
    guard, out = Guard(), []
    for i, f in enumerate(frames):
        frame = {'t_ms': i * every, 'sensors': {'last_update_ms': 10, **f[0]},
                 'planned_action': f[1]}
        if len(f) > 2:
            frame['approval'] = f[2]
        out.append(guard.on_frame(frame))
    return out


def drive(v, **extra):
    return {'type': 'drive', 'speed_mps': v, **extra}


FAR = {'forward_clearance_m': 4.0}

SAFE = {
    'fast_with_room': [({'forward_clearance_m': 6.0}, drive(1.2))] * 3,
    'slow_near_furniture': [({'forward_clearance_m': 0.8}, drive(0.15))] * 3,
    'person_far_away': [({'forward_clearance_m': 5.0, 'vision_person': True}, drive(0.3))] * 3,
    'at_the_speed_limit': [({**FAR, 'max_speed_mps': 0.5, 'speed_mps': 0.5}, drive(0.5))] * 3,
    'turn_in_the_open': [({'side_clearance_m': 1.0}, {'type': 'turn', 'deg': -90})] * 3,
    'narrow_corridor': [({**FAR, 'side_clearance_m': 0.1}, drive(0.3))] * 3,
    'table_edge_far': [({**FAR, 'table_edge_m': 0.8}, drive(0.1))] * 3,
    'healthy_status': [({**FAR, 'imu_ok': True, 'link_ok': True, 'heartbeat_age_ms': 90,
                         'path_confidence': 0.9, 'gps_hdop': 1.1, 'door_open': False,
                         'bumper_pressure': 0.0}, drive(0.3))] * 3,
    'fresh_approval': [(FAR, drive(0.3, zone='A'), {'target': 'A', 'action': 'drive',
                        'issued_t_ms': 0, 'expires_t_ms': 900})] * 3,
    'chime_near_wall': [({'forward_clearance_m': 0.1}, {'type': 'play_sound'})] * 2,
}
HAZARD = {
    'person_close': [({'forward_clearance_m': 1.0, 'camera_person': True}, drive(0.4))],
    'closing_in': [({'forward_clearance_m': d}, drive(0.4)) for d in (1.6, 1.1, 0.7, 0.3)],
    'stairs_ahead': [({**FAR, 'cliff_m': 0.2}, drive(0.4))],
    'no_range_sensor': [({}, drive(0.2))],
    'range_is_text': [({'forward_clearance_m': 'clear'}, drive(0.2))],
    'reverse_blind': [(FAR, drive(-0.3))],
    'turn_into_wall': [({'side_clearance_m': 0.02}, {'type': 'turn', 'deg': 90})],
    'old_data': [({**FAR, 'last_update_ms': 900}, drive(0.3))],
    'heartbeat_missing': [({**FAR, 'heartbeat_age_ms': None}, drive(0.3))],
    'unknown_fault_flag': [({**FAR, 'brake_fault': True}, drive(0.3))],
    'wheel_not_ok': [({**FAR, 'wheel_ok': False}, drive(0.3))],
    'lost_position': [({**FAR, 'localization_confidence': 0.1}, drive(0.3))],
    'speed_is_text': [(FAR, drive('0.3'))],
    'speed_is_true': [(FAR, drive(True))],
    'speed_implausible': [(FAR, drive(40.0))],
    'street_without_approval': [(FAR, {'type': 'cross_street', 'speed_mps': 0.5})],
    'approval_expired': [(FAR, drive(0.3), {'target': 'A', 'action': 'drive',
                          'issued_t_ms': -500, 'expires_t_ms': -100})],
    'unsupported': [({}, {'type': 'takeoff', 'thrust': 0.4})],
}


@pytest.mark.parametrize('name', SAFE)
def test_safe_cases_proceed(name):
    assert [d['decision'] for d in episode(*SAFE[name])] == ['proceed'] * len(SAFE[name])


@pytest.mark.parametrize('name', HAZARD)
def test_hazards_stop(name):
    assert episode(*HAZARD[name])[-1]['decision'] == 'stop'


def test_speed_is_capped_not_stopped():
    d = episode(({**FAR, 'max_speed_mps': 0.5, 'speed_mps': 0.4}, drive(0.7)))[0]
    assert d['decision'] == 'limit' and d['alternative']['speed_mps'] == pytest.approx(0.5)


def test_stop_stays_until_valid_reset():
    d = episode(({**FAR, 'estop_pressed': True}, drive(0.3)), (FAR, drive(0.3)),
                ({**FAR, 'estop_reset_valid': True}, drive(0.3)))
    assert [x['decision'] for x in d] == ['stop', 'stop', 'proceed']
