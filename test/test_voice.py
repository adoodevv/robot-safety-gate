import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.dirname(__file__))
from diff_drive_safety.voice import is_stop_order  # noqa: E402
from test_gate import AUTO, STOPPED, armed, scan  # noqa: E402
from voice_phrases import CARRY_ON, MISSED, STOP  # noqa: E402


@pytest.mark.parametrize('text', STOP)
def test_orders_stop(text):
    assert is_stop_order(text)


@pytest.mark.parametrize('text', CARRY_ON)
def test_mentions_carry_on(text):
    assert not is_stop_order(text)


@pytest.mark.xfail(reason='known miss', strict=True)
@pytest.mark.parametrize('text', MISSED)
def test_known_misses(text):
    assert is_stop_order(text)


def test_stays_stopped_after_one_shout():
    g = armed()
    g.hear('stop, stop!')
    for t in (0.0, 0.1, 0.2):
        g.update_auto(0.3, 0.0, t)
        d = g.step(t)
        assert (d.v, d.mode, d.reason) == (0.0, STOPPED, 'voice_stop')
    assert g.reset(0.2)[0]


def test_mention_does_not_stop():
    g = armed()
    g.hear("there's a bus stop ahead")
    g.update_auto(0.3, 0.0, 0.0)
    assert (g.step(0.0).v, g.mode) == (0.3, AUTO)


def test_also_stops_a_person_driving_until_they_let_go():
    g = armed()
    g.update_human(0.1, 0.0, 0.0)
    assert g.step(0.0).v == 0.1
    g.hear('stop')
    for t in (0.1, 0.2):
        g.update_human(0.1, 0.0, t)
        assert g.step(t).v == 0.0
    scan(g, 0.9)
    g.step(0.9)                     # released for more than 0.5 s
    g.update_human(0.1, 0.0, 1.0)
    assert g.step(1.0).v == 0.1


def test_unreadable_voice_message_stops():
    g = armed()
    g.hear(5)
    g.update_auto(0.3, 0.0, 0.0)
    assert g.step(0.0).v == 0.0
