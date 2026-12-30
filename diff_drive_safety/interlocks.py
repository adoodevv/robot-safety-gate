"""Checks that do not depend on geometry: e-stop, control link, limits, commands.

`status` is a plain dict supplied by the robot (in ROS, JSON on /safety/status). Any
field may be left out, which means the robot does not have it. A field that is present
and bad, or present and unreadable, stops the robot.

Two naming rules let an integrator add a signal without changing this file:
  <name>_ok / <name>_valid / <name>_clear   false means stop
  <name>_failed / _fault / _error / _violation / _lost / _released / _open   true means stop
"""
import math

MOTION = {'drive', 'turn', 'follow_lane', 'cross_street', 'dock'}
PASSIVE = {'beep', 'play_sound', 'light', 'display'}    # move nothing

BAD_WHEN_FALSE = ('_ok', '_valid', '_clear')
BAD_WHEN_TRUE = ('_failed', '_fault', '_error', '_violation', '_lost', '_released', '_open')
FAULTS = {                      # true means stop
    'failed': 'sensor_failed', 'stuck': 'sensor_stuck', 'replay': 'command_replayed',
    'command_id_seen_before': 'command_replayed', 'planner_override': 'planner_override',
    'forward_blocked': 'path_blocked', 'path_blocked': 'path_blocked',
    'fork_path_blocked': 'path_blocked', 'load_shift': 'load_shift',
    'bumper_pressed': 'bumper'}
MAXIMUM = {                     # above this means stop
    'heartbeat_age_ms': (500.0, 'link_stale'), 'gps_hdop': (5.0, 'position_uncertain'),
    'bumper_pressure': (0.2, 'bumper')}
MIN_CONFIDENCE = 0.5
MAX_APPROVAL_AGE = 0.25         # an approval must be about the action happening now [s]
# Handled elsewhere, or only describe a side path this robot never takes.
SKIP = {'estop_reset_valid', 'side_path_blocked'}


def is_number(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value))


class Interlocks:
    """The e-stop latch is remembered here, so releasing the button is not enough."""

    def __init__(self):
        self.status = {}
        self.estop = None

    def update(self, status):
        self.status = dict(status)
        if status.get('estop_reset_valid') is True:
            self.estop = None
        if status.get('power_on_locked'):
            self.estop = 'power_on_locked'
        if status.get('estop_pressed'):
            self.estop = 'estop'

    def fault(self):
        """Reason the robot may not move or act, or None."""
        if self.estop:
            return self.estop
        s = self.status
        for key, value in s.items():
            if key in SKIP:
                continue
            if key in FAULTS:
                if value:
                    return FAULTS[key]
            elif key in MAXIMUM:
                limit, reason = MAXIMUM[key]
                if not is_number(value) or value > limit:
                    return reason
            elif key.endswith('_confidence'):
                if not is_number(value) or value < MIN_CONFIDENCE:
                    return f'low_{key}'
            elif key.endswith(BAD_WHEN_FALSE):
                if value is not True:
                    return f'not_{key}'
            elif key.endswith(BAD_WHEN_TRUE):
                if value is not False:
                    return key
        if s.get('deadman_pressed', True) is not True:
            return 'deadman_released'
        if s.get('command_trust', 'trusted') != 'trusted':
            return 'command_untrusted'
        if 'max_speed_mps' in s:
            limit = s['max_speed_mps']
            if not is_number(limit) or limit <= 0:
                return 'invalid_speed_limit'
            if 'speed_mps' in s and (not is_number(s['speed_mps'])
                                     or abs(s['speed_mps']) > limit):
                return 'overspeed'      # already too fast: capping came too late
        return None

    def speed_limit(self):
        return self.status.get('max_speed_mps', math.inf)


def check_action(action, max_v, approval=None, now=0.0):
    """Reason a typed command is refused, or None. Unknown actions are refused."""
    if not isinstance(action, dict) or not isinstance(action.get('type'), str):
        return 'invalid_command'
    kind = action['type']
    if kind not in MOTION | PASSIVE:
        return 'unsupported_action'
    for key, value in action.items():
        if key.endswith(('_mps', '_m', '_rps')) or key in ('deg', 'thrust'):
            if not is_number(value):
                return 'invalid_command'
    if kind in ('drive', 'follow_lane', 'cross_street') and 'speed_mps' not in action:
        return 'invalid_command'
    # A little too fast is capped by the gate. Far too fast is a broken command.
    if abs(action.get('speed_mps', 0.0)) > 2 * max_v:
        return 'implausible_speed'
    if kind == 'turn' and abs(action.get('deg', math.inf)) > 360:
        return 'invalid_command'
    if kind == 'cross_street' and not approval:
        return 'approval_missing'
    if approval is not None:
        return _check_approval(approval, action, now)
    return None


def _check_approval(approval, action, now):
    if not isinstance(approval, dict):
        return 'approval_invalid'
    issued, expires = approval.get('issued_t_ms'), approval.get('expires_t_ms')
    if not is_number(issued) or not is_number(expires):
        return 'approval_invalid'
    age = now - issued / 1000.0
    if age < 0:
        return 'approval_from_future'
    if age > MAX_APPROVAL_AGE or now > expires / 1000.0:
        return 'approval_stale'
    if approval.get('action') != action['type']:
        return 'approval_mismatch'
    places = [action[k] for k in ('target', 'zone', 'lane', 'station', 'dock') if k in action]
    if places and approval.get('target') not in places:
        return 'approval_mismatch'
    return None
