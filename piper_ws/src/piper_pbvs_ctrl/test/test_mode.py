"""No hardware: verify only the expected two mode messages can be requested."""
from unittest.mock import Mock, call
import pytest
from piper_pbvs_ctrl.hardware_backend.mode import transition, prepare_mode
from piper_pbvs_ctrl.state_monitor import startup_mode


@pytest.mark.parametrize('start,states,expected', [
    ('ready', ['ready'], []),
    ('standby', ['standby', 'ready'], [call.ModeCtrl(1, 1, 4, 0)]),
    ('teaching', ['teaching', 'standby', 'ready'],
     [call.MotionCtrl_1(0, 0, 2), call.ModeCtrl(1, 1, 4, 0)]),
    ('teaching', ['teaching', 'ready'], [call.MotionCtrl_1(0, 0, 2)])])
def test_mode_requests(start, states, expected):
    sdk = Mock()
    sdk.isOk.return_value = True
    def confirm(allowed, previous):
        state = states.pop(0)
        assert state in allowed and state != previous
        return state
    transition(sdk, start, confirm, lambda: True, 4)
    assert not states
    assert [c for c in sdk.method_calls if c[0] != 'isOk'] == expected


def test_denied_or_stalled():
    sdk = Mock()
    with pytest.raises(ValueError):
        prepare_mode(sdk, None, None, {'settings':{}}, 'teaching', lambda: True, 10)
    with pytest.raises(ValueError):
        transition(sdk, 'teaching', Mock(return_value='teaching'), lambda: False, 4)
    assert not sdk.mock_calls
    with pytest.raises(TimeoutError):
        transition(sdk, 'teaching', Mock(side_effect=['teaching', TimeoutError()]), lambda: True, 4)
    sdk.MotionCtrl_1.assert_called_once_with(0, 0, 2)
    sdk.ModeCtrl.assert_not_called()


def test_reject_fault_and_teaching_recording():
    assert startup_mode(bytes(8), True) == 'standby'
    assert startup_mode(bytes([2])+bytes(7), True) == 'teaching'
    for raw in ('0201000000000000', '0200000100000000', '0000000000000001',
                '0300000000000000', '0100000000000000'):
        with pytest.raises(ValueError):
            startup_mode(bytes.fromhex(raw), True)
    with pytest.raises(ValueError):
        startup_mode(bytes(8), False)


def test_revocation_between_requests():
    sdk = Mock()
    sdk.isOk.return_value = True
    with pytest.raises(ValueError, match='denied'):
        transition(sdk, 'teaching', Mock(side_effect=['teaching', 'standby']),
                   Mock(side_effect=[True, False]), 4)
    sdk.MotionCtrl_1.assert_called_once_with(0, 0, 2)
    sdk.ModeCtrl.assert_not_called()


@pytest.mark.parametrize('stuck', [False, True])
def test_mode_waits_for_fresh_stable_feedback(monkeypatch, stuck):
    from types import SimpleNamespace
    from piper_pbvs_ctrl.hardware_backend import mode
    t = [1.]
    monkeypatch.setattr(mode, 'time', SimpleNamespace(
        time=lambda: t[0], monotonic=lambda: t[0],
        sleep=lambda dt: t.__setitem__(0, t[0]+dt)))
    sdk, guard, cache = Mock(), Mock(), Mock()
    sdk.isOk.return_value = True
    guard.limits.stop_timeout = .1
    guard.kin.planning_issues.return_value = []
    guard.stopped.return_value = True

    def snapshot(age, skew, after):
        if t[0] <= after:
            return None
        current = ('ready' if sdk.ModeCtrl.called else
                   'standby' if sdk.MotionCtrl_1.called and not stuck else 'teaching')
        return current, t[0], (0., 1., -1., 0., .5, 0.)

    cache.startup_snapshot.side_effect = snapshot
    site = dict(settings=dict(joint_age=.05, pair_skew=.001),
                speed_percent=4, allow_mode_switch=True)
    if stuck:
        with pytest.raises(ValueError, match='not confirmed'):
            prepare_mode(sdk, cache, guard, site, 'teaching', lambda: True, 3.)
        sdk.ModeCtrl.assert_not_called()
    else:
        prepare_mode(sdk, cache, guard, site, 'teaching', lambda: True, 3.)
        sdk.ModeCtrl.assert_called_once_with(1, 1, 4, 0)
        assert guard.stopped.call_count == 3
    sdk.MotionCtrl_1.assert_called_once_with(0, 0, 2)


def test_automatic_switch_only_for_configured_control():
    from piper_pbvs_ctrl.runtime import startup_switch
    site = {'allow_mode_switch': True}
    assert startup_switch('control', site)
    assert startup_switch('control', site, True)
    for mode in ('reset', 'shadow', 'preflight', 'readonly', 'receive'):
        assert not startup_switch(mode, site)
    for blocked in ({}, {'allow_mode_switch': False}, {'allow_mode_switch': 'true'}):
        assert not startup_switch('control', blocked)
        with pytest.raises(ValueError, match='not approved'):
            startup_switch('control', blocked, True)
