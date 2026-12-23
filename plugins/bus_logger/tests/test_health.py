"""bus_logger health: the process runs only onroad, so it is missed only onroad."""
import importlib.util
import os
import types

import pytest

_HOOK = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'hook.py')


@pytest.fixture
def health(monkeypatch):
  spec = importlib.util.spec_from_file_location('bus_logger_hook_under_test', _HOOK)
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)

  def run(alive, **kwargs):
    monkeypatch.setattr(mod, '_pid_alive', lambda name: alive)
    acc = mod.on_health_check({'other': {'status': 'ok'}}, **kwargs)
    assert acc['other'] == {'status': 'ok'}
    return acc['bus_logger']

  return run


class FakeSm(dict):
  def __init__(self, started, seen=True):
    super().__init__(deviceState=types.SimpleNamespace(started=started))
    self.seen = {'deviceState': seen}


def test_onroad_dead_is_a_warning(health):
  r = health(False, sm=FakeSm(started=True))
  assert r['status'] == 'warning' and r['process_alive'] is False
  assert r['warnings'] == ['bus_logger process not running']


@pytest.mark.parametrize('kwargs', [
  {'sm': FakeSm(started=False)},              # offroad
  {'sm': FakeSm(started=True, seen=False)},   # deviceState not received yet: plugind starts nothing either
  {'sm': None},
  {},
], ids=['offroad', 'unseen', 'sm_none', 'no_sm'])
def test_dead_is_fine_unless_known_onroad(health, kwargs):
  r = health(False, **kwargs)
  assert r['status'] == 'ok' and r['process_alive'] is False
  assert 'warnings' not in r


@pytest.mark.parametrize('started', [True, False])
def test_alive_is_ok(health, started):
  r = health(True, sm=FakeSm(started=started))
  assert r['status'] == 'ok' and r['process_alive'] is True
  assert 'warnings' not in r
