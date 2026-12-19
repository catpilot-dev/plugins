"""Tests for dtc_scan.py: the car.post_fingerprint hook (clear, scan, dtc.json).

A fake bus stands in for card's can_recv / can_send. Time is a fake integer-millisecond clock
that only advances when can_recv(wait_for_one=True) is called (5 ms per call). The fake can_recv
raises AssertionError after 2000 calls so a busy loop fails instead of hanging.
"""
import json
import os
import sys
from collections import namedtuple
from types import SimpleNamespace

import pytest

_PLUGIN_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _PLUGIN_DIR not in sys.path:
  sys.path.insert(0, _PLUGIN_DIR)

import dtc_scan
import kwp

Can = namedtuple('Can', ['address', 'dat', 'src'])

E90 = SimpleNamespace(carFingerprint='BMW_E90')
E82 = SimpleNamespace(carFingerprint='BMW_E82')
OTHER = SimpleNamespace(carFingerprint='HONDA_CIVIC')

STEP_MS = 5
MAX_CALLS = 2000


def speed_bytes(kph):
  raw = round(kph / 0.103) & 0xFFF
  return bytes([raw & 0xFF, (raw >> 8) & 0x0F, 0, 0, 0, 0, 0, 0])


class Module:
  """Responder for one module: answers 18 (fault read, single or multi-frame) and 14 (clear)."""

  def __init__(self, addr, codes=(), clear='ok', delay=10, read='ok'):
    self.addr = addr
    self.codes = list(codes)
    self.clear = clear      # ok | silent | refuse:0xNN | pending_ok
    self.read = read        # ok | silent | refuse:0xNN | garbage | none
    self.delay = delay
    self.fc_count = 0
    self.cfs = []
    self.cleared = False

  def __call__(self, bus, dat):
    if dat[1] == 0x30:
      self.fc_count += 1
      out = [(self.delay + 5 * (i + 1), cf) for i, cf in enumerate(self.cfs)]
      self.cfs = []
      return out
    sid = dat[2]
    if sid == 0x18:
      return self._read()
    if sid == 0x14:
      return self._clear()
    return []

  def _read(self):
    if self.read == 'silent':
      return []
    if self.read == 'garbage':
      return [(self.delay, bytes.fromhex('f199aabbccddeeff'))]
    if self.read.startswith('refuse'):
      return [(self.delay, bytes([0xF1, 3, 0x7F, 0x18, int(self.read.split(':')[1], 16), 0xFF, 0xFF, 0xFF]))]
    payload = bytes([0x58, len(self.codes)])
    for code, st in self.codes:
      payload += bytes.fromhex(code) + bytes([st])
    if len(payload) <= 6:
      return [(self.delay, (bytes([0xF1, len(payload)]) + payload).ljust(8, b'\xff'))]
    ff = bytes([0xF1, 0x10 | (len(payload) >> 8), len(payload) & 0xFF]) + payload[:5]
    rest = payload[5:]
    self.cfs = []
    seq = 1
    while rest:
      chunk, rest = rest[:6], rest[6:]
      self.cfs.append((bytes([0xF1, 0x20 | (seq & 0xF)]) + chunk).ljust(8, b'\xff'))
      seq += 1
    return [(self.delay, ff)]

  def _clear(self):
    ok = bytes.fromhex('f10354ffffffffff')
    if self.clear == 'silent':
      return []
    if self.clear.startswith('refuse'):
      return [(self.delay, bytes([0xF1, 3, 0x7F, 0x14, int(self.clear.split(':')[1], 16), 0xFF, 0xFF, 0xFF]))]
    if self.clear == 'pending_ok':
      self.codes = []
      pend = bytes.fromhex('f1037f1478ffffff')
      return [(self.delay, pend), (400, ok)]
    self.codes = []
    return [(self.delay, ok)]


class FakeBus:
  def __init__(self, modules=(), speed=0.0, mirror=False, echo=False, reject=False,
               foreign=False, rejected_frame_at_start=False, src2_only=False, fcan=()):
    self.fcan = {m.addr: m for m in fcan}  # modules that answer only requests sent on bus 1
    self.ms = 0
    self.calls = 0
    self.overrun = False
    self.sent = []  # (ms, address, dat, src)
    self.queue = []  # (due_ms, Can)
    self.modules = {m.addr: m for m in modules}
    self.speed = speed  # float or callable(bus) -> kph
    self.mirror = mirror
    self.echo = echo
    self.reject = reject
    self.foreign = foreign
    self.rejected_frame_at_start = rejected_frame_at_start
    self.src2_only = src2_only
    self.raise_in_send = set()

  def clock(self):
    return self.ms / 1000.0

  def requests(self, addr=None):
    out = [s for s in self.sent if s[1] == kwp.TESTER and s[2][1] != 0x30]
    if addr is not None:
      out = [s for s in out if s[2][0] == addr]
    return out

  def kinds(self, addr):
    """Service ids sent to addr, in order."""
    return [s[2][2] for s in self.requests(addr)]

  def flow_controls(self):
    return [s for s in self.sent if s[1] == kwp.TESTER and s[2][1] == 0x30]

  def _speed(self):
    return self.speed(self) if callable(self.speed) else self.speed

  def can_recv(self, wait_for_one=False):
    self.calls += 1
    if self.calls > MAX_CALLS:
      self.overrun = True
      raise AssertionError('can_recv called too often (busy loop)')
    if wait_for_one:
      self.ms += STEP_MS
    frames = [Can(0x1A0, speed_bytes(self._speed()), 0)]
    if self.foreign and self.calls == 3:
      frames.append(Can(kwp.TESTER, bytes.fromhex('29041802ffffffff'), 0))
    if self.rejected_frame_at_start and self.calls == 2:
      frames.append(Can(kwp.TESTER, bytes.fromhex('29041802ffffffff'), 192))
    due = [f for t, f in self.queue if t <= self.ms]
    self.queue = [(t, f) for t, f in self.queue if t > self.ms]
    frames += due
    out = []
    for f in frames:
      if self.src2_only and f.address >= 0x600 and f.address != kwp.TESTER and f.src == 0:
        out.append(Can(f.address, f.dat, 2))
        continue
      out.append(f)
      if self.mirror and f.src == 0:
        out.append(Can(f.address, f.dat, 2))
    return [out]

  def can_send(self, msgs):
    for m in msgs:
      self.sent.append((self.ms, m.address, bytes(m.dat), m.src))
      if m.address != kwp.TESTER:
        continue
      addr = m.dat[0]
      if addr in self.raise_in_send and m.dat[1] != 0x30:
        raise RuntimeError('socket gone')
      if self.reject:
        self.queue.append((self.ms, Can(kwp.TESTER, bytes(m.dat), 192)))
        continue
      if self.echo:
        self.queue.append((self.ms, Can(kwp.TESTER, bytes(m.dat), 128)))
      mod = (self.fcan if m.src == 1 else self.modules).get(addr)
      if mod is not None:
        for delay, dat in mod(self, bytes(m.dat)):
          self.queue.append((self.ms + delay, Can(0x600 + addr, dat, m.src)))


@pytest.fixture
def events(monkeypatch):
  ev = []

  class Log:
    def event(self, name, **kw):
      ev.append((name, kw))
  monkeypatch.setattr(dtc_scan, 'cloudlog', Log())
  return ev


@pytest.fixture
def ddir(tmp_path):
  d = tmp_path / 'data'
  d.mkdir()
  (d / 'DtcScan').write_text('1')
  return d


def run(bus, ddir, CP=E90):
  dtc_scan.on_post_fingerprint(None, CP, bus.can_recv, bus.can_send, data_dir=str(ddir), clock=bus.clock)
  assert not bus.overrun, 'fake can_recv exceeded its call budget'


def result(ddir):
  return json.loads((ddir / 'dtc.json').read_text())


def mod(res, addr):
  return next(m for m in res['modules'] if m['addr'] == addr)


def write_req(ddir, mods):
  (ddir / 'dtc_clear_request.json').write_text(json.dumps({'modules': mods}))


def req(ddir):
  p = ddir / 'dtc_clear_request.json'
  return json.loads(p.read_text()) if p.exists() else None


# -- scan basics -----------------------------------------------------------

def test_modules_table():
  assert dtc_scan.MODULES[0x29] == 'DSC' and dtc_scan.MODULES[0x12] == 'DME'
  assert len(dtc_scan.MODULES) == 18
  assert list(dtc_scan.MODULES) == sorted(dtc_scan.MODULES)


def test_empty_dsc_dme_rest_silent(ddir, events):
  bus = FakeBus([Module(0x29), Module(0x12)])
  run(bus, ddir)
  res = result(ddir)
  assert res['version'] == 1
  assert res['skipped'] is None
  assert res['tx_rejected'] == 0
  assert isinstance(res['boot_id'], str) and isinstance(res['scan_mono'], float)
  assert len(res['modules']) == 18
  for a in (0x29, 0x12):
    m = mod(res, a)
    assert m['reply'] == 'ok' and m['codes'] == []
  assert mod(res, 0x29)['name'] == 'DSC'
  others = [m for m in res['modules'] if m['addr'] not in (0x29, 0x12)]
  assert len(others) == 16 and all(m['reply'] == 'no_reply' for m in others)
  assert res['clear'] == []
  # every request is a well-formed 8-byte read on 0x6F1, bus 0
  reqs = bus.requests()
  assert len(reqs) == 18
  assert all(r[3] == 0 and len(r[2]) == 8 for r in reqs)
  assert reqs[0][2] == bytes.fromhex('00041802ffffffff')


def test_e82_fingerprint_scans_too(ddir):
  bus = FakeBus([Module(0x29)])
  run(bus, ddir, E82)
  assert mod(result(ddir), 0x29)['reply'] == 'ok'


def test_dsc_two_codes_multi_frame(ddir):
  dsc = Module(0x29, codes=[('5E20', 0x24), ('D34D', 0x08)])
  bus = FakeBus([dsc])
  run(bus, ddir)
  m = mod(result(ddir), 0x29)
  assert m['reply'] == 'ok'
  assert m['codes'] == [{'code': '5E20', 'status': 0x24}, {'code': 'D34D', 'status': 0x08}]
  fcs = bus.flow_controls()
  assert len(fcs) == 1 and fcs[0][2] == bytes.fromhex('29300002ffffffff') and dsc.fc_count == 1


def test_toggle_absent_sends_and_writes_nothing(tmp_path):
  d = tmp_path / 'data'
  d.mkdir()
  bus = FakeBus([Module(0x29)])
  run(bus, d)
  assert bus.sent == [] and bus.calls == 0
  assert not (d / 'dtc.json').exists()


def test_toggle_other_value_is_off(ddir):
  (ddir / 'DtcScan').write_text('0')
  bus = FakeBus([Module(0x29)])
  run(bus, ddir)
  assert bus.sent == [] and not (ddir / 'dtc.json').exists()


def test_toggle_off_deletes_queued_request(ddir):
  (ddir / 'DtcScan').write_text('0')
  write_req(ddir, [{'addr': 0x29, 'codes': ['5E20']}])
  bus = FakeBus([Module(0x29, codes=[('5E20', 0x24)])])
  run(bus, ddir)
  assert bus.sent == []
  assert req(ddir) is None
  assert not (ddir / 'dtc.json').exists()


def test_toggle_file_missing_deletes_request(tmp_path):
  d = tmp_path / 'data'
  d.mkdir()
  (d / 'dtc_clear_request.json').write_text('{"modules": []}')
  bus = FakeBus()
  run(bus, d)
  assert not (d / 'dtc_clear_request.json').exists() and bus.sent == []


def test_non_bmw_does_nothing(ddir):
  bus = FakeBus([Module(0x29)])
  write_req(ddir, [{'addr': 0x29, 'codes': ['5E20']}])
  run(bus, ddir, OTHER)
  assert bus.calls == 0 and bus.sent == []
  assert not (ddir / 'dtc.json').exists()
  assert req(ddir) is not None


def test_cp_without_fingerprint_does_nothing(ddir):
  bus = FakeBus()
  run(bus, ddir, SimpleNamespace())
  assert bus.sent == [] and bus.calls == 0


# -- guards ------------------------------------------------------------------

def test_foreign_tester_during_listen(ddir):
  write_req(ddir, [{'addr': 0x29, 'codes': ['5E20']}])
  before = (ddir / 'dtc_clear_request.json').read_text()
  bus = FakeBus([Module(0x29, codes=[('5E20', 0x24)])], foreign=True)
  run(bus, ddir)
  assert bus.sent == []
  res = result(ddir)
  assert res['skipped'] == 'tester_present' and res['modules'] == []
  assert (ddir / 'dtc_clear_request.json').read_text() == before


def test_moving_sends_nothing_and_keeps_request(ddir):
  write_req(ddir, [{'addr': 0x29, 'codes': ['5E20']}])
  before = (ddir / 'dtc_clear_request.json').read_text()
  bus = FakeBus([Module(0x29)], speed=30.0)
  run(bus, ddir)
  assert bus.sent == []
  res = result(ddir)
  assert res['skipped'] == 'moving' and res['modules'] == []
  assert (ddir / 'dtc_clear_request.json').read_text() == before


def test_no_speed_frame_skips(ddir):
  bus = FakeBus([Module(0x29)])
  orig = bus.can_recv

  def no_speed(wait_for_one=False):
    return [[f for f in b if f.address != 0x1A0] for b in orig(wait_for_one)]
  bus.can_recv = no_speed
  run(bus, ddir)
  assert bus.sent == []
  assert result(ddir)['skipped'] == 'no_speed'


def test_speed_on_src2_only_is_not_trusted(ddir):
  bus = FakeBus([Module(0x29)])
  orig = bus.can_recv

  def mirror_only(wait_for_one=False):
    return [[Can(f.address, f.dat, 2) if f.address == 0x1A0 else f for f in b] for b in orig(wait_for_one)]
  bus.can_recv = mirror_only
  run(bus, ddir)
  assert bus.sent == [] and result(ddir)['skipped'] == 'no_speed'


def test_speed_rises_mid_scan_stops_at_once(ddir):
  bus = FakeBus([Module(0x00), Module(0x01), Module(0x12), Module(0x17)],
                speed=lambda b: 5.0 if len(b.requests()) >= 3 else 0.0)
  run(bus, ddir)
  assert len(bus.requests()) == 3
  res = result(ddir)
  assert res['skipped'] == 'moved'
  assert [m['reply'] for m in res['modules'][:3]] == ['ok', 'ok', 'ok']
  assert all(m['reply'] == 'not_asked' for m in res['modules'][3:])


def test_moved_after_pre_read_keeps_request_and_sends_no_clear(ddir):
  write_req(ddir, [{'addr': 0x29, 'codes': ['5E20']}])
  before = (ddir / 'dtc_clear_request.json').read_text()
  bus = FakeBus([Module(0x29, codes=[('5E20', 0x24)])],
                speed=lambda b: 5.0 if len(b.requests()) >= 1 else 0.0)
  run(bus, ddir)
  assert bus.kinds(0x29) == [0x18]  # the read only: no 14
  assert (ddir / 'dtc_clear_request.json').read_text() == before
  res = result(ddir)
  assert res['skipped'] == 'moved'
  assert mod(res, 0x29)['codes'] == [{'code': '5E20', 'status': 0x24}]


def test_stale_speed_stops_hook(ddir):
  """0x1A0 stops arriving mid-hook: the latest sample gets older than 0.5 s -> stop."""
  bus = FakeBus([Module(0x00)])
  orig = bus.can_recv
  state = {'cut': False}

  def cut_speed(wait_for_one=False):
    b = orig(wait_for_one)
    if len(bus.requests()) >= 1:
      state['cut'] = True
    if state['cut']:
      return [[f for f in bb if f.address != 0x1A0] for bb in b]
    return b
  bus.can_recv = cut_speed
  run(bus, ddir)
  res = result(ddir)
  assert res['skipped'] == 'moved'
  assert len(bus.requests()) < 18


def test_all_silent_returns_within_cap(ddir):
  bus = FakeBus()
  run(bus, ddir)
  assert bus.clock() <= 3.0 + 1e-9
  res = result(ddir)
  assert all(m['reply'] in ('no_reply', 'not_asked') for m in res['modules'])
  assert sum(m['reply'] == 'no_reply' for m in res['modules']) >= 15
  assert res['skipped'] is None


def test_slow_modules_hit_cap_and_rest_not_asked(ddir):
  bus = FakeBus()
  # two unanswered clears burn 2 x 1.0 s of the 3.0 s cap; the scan then runs out of time
  write_req(ddir, [{'addr': 0x29, 'codes': ['5E20']}, {'addr': 0x12, 'codes': ['5E21']}])
  bus.modules = {0x29: Module(0x29, codes=[('5E20', 0x24)], clear='silent'),
                 0x12: Module(0x12, codes=[('5E21', 0x24)], clear='silent')}
  run(bus, ddir)
  assert bus.clock() <= 3.0 + 1e-9
  res = result(ddir)
  assert any(m['reply'] == 'not_asked' for m in res['modules'])
  assert req(ddir) is not None  # both clears unanswered: still queued
  assert not any(m['reply'] == 'ok' and m['addr'] not in (0x29, 0x12) for m in res['modules'])


def test_panda_rejected_first_request_stops(ddir):
  bus = FakeBus([Module(0x00)], reject=True)
  run(bus, ddir)
  assert len(bus.requests()) == 1
  res = result(ddir)
  assert res['tx_rejected'] >= 1
  assert res['modules'][0]['reply'] == 'no_reply'
  assert all(m['reply'] == 'not_asked' for m in res['modules'][1:])
  assert res['skipped'] is None


def test_rejected_frame_on_src192_not_a_foreign_tester(ddir):
  bus = FakeBus([Module(0x29)], rejected_frame_at_start=True)
  run(bus, ddir)
  res = result(ddir)
  assert res['skipped'] is None
  assert res['tx_rejected'] == 1
  assert mod(res, 0x29)['reply'] == 'ok'


def test_src2_mirror_and_tx_echo_do_not_confuse(ddir):
  dsc = Module(0x29, codes=[('5E20', 0x24), ('D34D', 0x08)])
  bus = FakeBus([dsc], mirror=True, echo=True)
  run(bus, ddir)
  res = result(ddir)
  assert res['skipped'] is None and res['tx_rejected'] == 0
  assert mod(res, 0x29)['codes'] == [{'code': '5E20', 'status': 0x24}, {'code': 'D34D', 'status': 0x08}]
  assert len(bus.flow_controls()) == 1


def test_echo_on_src128_is_not_a_foreign_tester_even_with_pending_clear(ddir):
  write_req(ddir, [{'addr': 0x29, 'codes': ['5E20']}])
  bus = FakeBus([Module(0x29, codes=[('5E20', 0x24)])], echo=True, mirror=True)
  run(bus, ddir)
  assert result(ddir)['skipped'] is None
  assert result(ddir)['clear'][0]['result'] == 'ok'


def test_replies_only_on_src2_are_ignored(ddir):
  bus = FakeBus([Module(0x29)], src2_only=True)
  run(bus, ddir)
  assert mod(result(ddir), 0x29)['reply'] == 'no_reply'


# -- robustness ---------------------------------------------------------------

def test_garbage_and_refusal_do_not_affect_others(ddir):
  bus = FakeBus([Module(0x00, read='garbage'), Module(0x01, read='refuse:0x22'),
                 Module(0x12, codes=[('1234', 0x01)]), Module(0x29)])
  run(bus, ddir)
  res = result(ddir)
  assert mod(res, 0x00)['reply'] == 'no_reply'
  assert mod(res, 0x01)['reply'] == 'refused' and mod(res, 0x01)['codes'] == []
  assert mod(res, 0x12)['codes'] == [{'code': '1234', 'status': 1}]
  assert mod(res, 0x29)['reply'] == 'ok'


def test_short_frame_and_other_module_interleave(ddir):
  dsc = Module(0x29, codes=[('5E20', 0x24), ('D34D', 0x08)])
  dme = Module(0x12, codes=[('AAAA', 0x01)])
  bus = FakeBus([dsc, dme])
  orig_send = bus.can_send

  def noisy_send(msgs):
    orig_send(msgs)
    if msgs[0].dat[0] == 0x29 and msgs[0].dat[1] != 0x30:
      bus.queue.append((bus.ms + 12, Can(0x629, b'\xf1', 0)))                 # too short
      bus.queue.append((bus.ms + 12, Can(0x612, bytes.fromhex('f1025800ffffffff'), 0)))  # DME frame, wrong moment
  bus.can_send = noisy_send
  run(bus, ddir)
  res = result(ddir)
  assert mod(res, 0x29)['codes'] == [{'code': '5E20', 'status': 0x24}, {'code': 'D34D', 'status': 0x08}]
  assert mod(res, 0x12)['reply'] == 'ok'


def test_send_exception_is_contained(ddir):
  bus = FakeBus([Module(0x12), Module(0x29)])
  bus.raise_in_send = {0x01}
  run(bus, ddir)
  res = result(ddir)
  assert mod(res, 0x01)['reply'] == 'no_reply'
  assert mod(res, 0x12)['reply'] == 'ok' and mod(res, 0x29)['reply'] == 'ok'


def test_can_recv_exception_never_raises_and_still_writes(ddir):
  bus = FakeBus([Module(0x00), Module(0x01)])
  orig = bus.can_recv

  def boom(wait_for_one=False):
    if len(bus.requests()) >= 2:
      raise RuntimeError('socket closed')
    return orig(wait_for_one)
  bus.can_recv = boom
  run(bus, ddir)
  res = result(ddir)
  assert mod(res, 0x00)['reply'] == 'ok'
  assert mod(res, 0x29)['reply'] == 'not_asked'


def test_dtc_json_atomic_no_tmp_left(ddir):
  bus = FakeBus([Module(0x29)])
  run(bus, ddir)
  assert sorted(p.name for p in ddir.iterdir()) == ['DtcScan', 'dtc.json']


def test_data_dir_created_when_missing(tmp_path):
  d = tmp_path / 'nested' / 'data'
  d.mkdir(parents=True)
  (d / 'DtcScan').write_text('1')
  bus = FakeBus([Module(0x29)])
  run(bus, d)
  assert (d / 'dtc.json').exists()


def test_cloudlog_event_has_duration(ddir, events):
  bus = FakeBus([Module(0x29, codes=[('5E20', 0x24)])])
  run(bus, ddir)
  names = [e[0] for e in events]
  assert names.count('bmw_dtc_scan') == 1
  kw = dict(events)['bmw_dtc_scan']
  assert 0.3 <= kw['duration_s'] <= 3.0 + 1e-9
  assert kw['skipped'] is None


# -- clear -----------------------------------------------------------------

def test_clear_ok_rereads_and_deletes_request(ddir):
  write_req(ddir, [{'addr': 0x29, 'codes': ['5E20']}])
  dsc = Module(0x29, codes=[('5E20', 0x24)])
  bus = FakeBus([dsc])
  run(bus, ddir)
  res = result(ddir)
  assert bus.kinds(0x29) == [0x18, 0x14, 0x18]   # pre-read, clear, post-read; not read a 4th time in the scan
  assert res['clear'] == [{'addr': 0x29, 'name': 'DSC', 'before': [{'code': '5E20', 'status': 0x24}], 'result': 'ok'}]
  m = mod(res, 0x29)
  assert m['reply'] == 'ok' and m['codes'] == []
  assert req(ddir) is None
  # clear frame is [addr 03 14 FF FF] padded to 8
  clr = [s for s in bus.requests(0x29) if s[2][2] == 0x14][0]
  assert clr[2] == bytes.fromhex('290314ffffffffff') and clr[3] == 0


def test_clear_not_sent_when_pre_read_unanswered(ddir):
  write_req(ddir, [{'addr': 0x29, 'codes': ['5E20']}])
  before = (ddir / 'dtc_clear_request.json').read_text()
  bus = FakeBus([Module(0x29, codes=[('5E20', 0x24)], read='silent')])
  run(bus, ddir)
  assert 0x14 not in bus.kinds(0x29)
  assert (ddir / 'dtc_clear_request.json').read_text() == before
  assert result(ddir)['clear'][0]['result'] == 'no_reply'


def test_clear_not_sent_when_pre_read_refused_or_garbage(ddir):
  write_req(ddir, [{'addr': 0x29, 'codes': ['5E20']}, {'addr': 0x12, 'codes': ['5E21']}])
  bus = FakeBus([Module(0x29, read='refuse:0x22'), Module(0x12, read='garbage')])
  run(bus, ddir)
  assert 0x14 not in bus.kinds(0x29) and 0x14 not in bus.kinds(0x12)
  assert len(req(ddir)['modules']) == 2
  res = result(ddir)
  results = {c['addr']: c['result'] for c in res['clear']}
  assert results == {0x29: 'refused:0x22', 0x12: 'no_reply'}


def test_clear_refused_keeps_module_queued(ddir):
  write_req(ddir, [{'addr': 0x29, 'codes': ['5E20']}, {'addr': 0x12, 'codes': ['5E21']}])
  bus = FakeBus([Module(0x29, codes=[('5E20', 0x24)], clear='refuse:0x22'),
                 Module(0x12, codes=[('5E21', 0x01)])])
  run(bus, ddir)
  res = result(ddir)
  by = {c['addr']: c for c in res['clear']}
  assert by[0x29]['result'] == 'refused:0x22'
  assert by[0x12]['result'] == 'ok'
  assert req(ddir) == {'modules': [{'addr': 0x29, 'codes': ['5E20']}]}
  # refused module still reported with its code (red)
  assert mod(res, 0x29)['codes'] == [{'code': '5E20', 'status': 0x24}]
  assert bus.kinds(0x29) == [0x18, 0x14]


def test_clear_unanswered_keeps_module_queued(ddir):
  write_req(ddir, [{'addr': 0x29, 'codes': ['5E20']}])
  bus = FakeBus([Module(0x29, codes=[('5E20', 0x24)], clear='silent')])
  run(bus, ddir)
  assert result(ddir)['clear'][0]['result'] == 'no_reply'
  assert req(ddir) == {'modules': [{'addr': 0x29, 'codes': ['5E20']}]}
  assert bus.clock() <= 3.0 + 1e-9


def test_new_code_blocks_clear(ddir):
  write_req(ddir, [{'addr': 0x29, 'codes': ['5E20']}])
  bus = FakeBus([Module(0x29, codes=[('5E20', 0x24), ('9999', 0x08)])])
  run(bus, ddir)
  assert 0x14 not in bus.kinds(0x29)
  res = result(ddir)
  c = res['clear'][0]
  assert c['result'] == 'cancelled:new_codes'
  assert [x['code'] for x in c['before']] == ['5E20', '9999']
  assert req(ddir) is None  # dropped from the request
  assert [x['code'] for x in mod(res, 0x29)['codes']] == ['5E20', '9999']  # shows red with the new list
  assert bus.kinds(0x29) == [0x18]  # not read again in the scan


def test_already_empty_module_is_not_sent_a_clear(ddir):
  write_req(ddir, [{'addr': 0x29, 'codes': ['5E20']}])
  bus = FakeBus([Module(0x29, codes=[])])
  run(bus, ddir)
  assert bus.kinds(0x29) == [0x18]
  assert result(ddir)['clear'][0]['result'] == 'ok'
  assert req(ddir) is None


def test_pending_response_then_ok(ddir):
  write_req(ddir, [{'addr': 0x29, 'codes': ['5E20']}])
  dsc = Module(0x29, codes=[('5E20', 0x24)], clear='pending_ok')
  dme = Module(0x12, codes=[('AAAA', 0x01)])
  bus = FakeBus([dsc, dme])
  run(bus, ddir)
  res = result(ddir)
  assert res['clear'][0]['result'] == 'ok'
  assert req(ddir) is None
  assert mod(res, 0x29)['codes'] == []
  assert mod(res, 0x12)['codes'] == [{'code': 'AAAA', 'status': 1}]
  assert bus.kinds(0x29) == [0x18, 0x14, 0x18]
  # the post-clear read was sent only after the 54 (>= 400 ms after the clear request)
  t_clear = [s[0] for s in bus.requests(0x29) if s[2][2] == 0x14][0]
  t_post = [s[0] for s in bus.requests(0x29) if s[2][2] == 0x18][1]
  assert t_post - t_clear >= 400


def test_pending_response_forever_gives_no_reply_within_window(ddir):
  write_req(ddir, [{'addr': 0x29, 'codes': ['5E20']}])

  class Pending(Module):
    def _clear(self):
      return [(self.delay, bytes.fromhex('f1037f1478ffffff')), (500, bytes.fromhex('f1037f1478ffffff'))]
  bus = FakeBus([Pending(0x29, codes=[('5E20', 0x24)])])
  run(bus, ddir)
  assert result(ddir)['clear'][0]['result'] == 'no_reply'
  assert req(ddir) is not None
  assert bus.clock() <= 3.0 + 1e-9


@pytest.mark.parametrize('bad', [
  '{"modules": [{"addr": 999, "codes": ["5E20"]}]}',
  '{"modules": [{"addr": 41, "codes": ["5E2"]}]}',
  '{"modules": [{"addr": 41, "codes": ["5E20Z"]}]}',
  '{"modules": [{"addr": 41, "codes": "5E20"}]}',
  '{"modules": [{"addr": "41", "codes": ["5E20"]}]}',
  '{"modules": [{"addr": 41, "codes": [1234]}]}',
  '{"modules": [{"addr": 41}]}',
  '{"modules": [{"addr": 41, "codes": ["5E20"]}, {"addr": 41, "codes": ["5E20"]}]}',
  '{"modules": 5}',
  '[1, 2]',
  '{"modules": [',
  '',
])
def test_malformed_request_sends_no_clear_and_is_deleted(ddir, bad, events):
  (ddir / 'dtc_clear_request.json').write_text(bad)
  bus = FakeBus([Module(0x29, codes=[('5E20', 0x24)])])
  run(bus, ddir)
  assert all(k != 0x14 for k in bus.kinds(0x29))
  assert req(ddir) is None
  assert any(e[0] == 'bmw_dtc_clear_request_invalid' for e in events)
  assert result(ddir)['clear'] == []
  assert mod(result(ddir), 0x29)['reply'] == 'ok'


def test_request_codes_are_case_insensitive(ddir):
  write_req(ddir, [{'addr': 0x29, 'codes': ['5e20']}])
  bus = FakeBus([Module(0x29, codes=[('5E20', 0x24)])])
  run(bus, ddir)
  assert result(ddir)['clear'][0]['result'] == 'ok'


def test_pending_clear_with_tester_present_keeps_request(ddir):
  write_req(ddir, [{'addr': 0x29, 'codes': ['5E20']}])
  bus = FakeBus([Module(0x29, codes=[('5E20', 0x24)])], foreign=True)
  run(bus, ddir)
  assert bus.sent == []
  assert req(ddir) == {'modules': [{'addr': 0x29, 'codes': ['5E20']}]}


def test_clear_time_counts_against_cap_modules_not_reached_stay_queued(ddir):
  mods = [(a, ['5E20']) for a in (0x00, 0x01, 0x12, 0x29)]
  write_req(ddir, [{'addr': a, 'codes': c} for a, c in mods])
  bus = FakeBus([Module(a, codes=[('5E20', 0x24)], clear='silent') for a, _ in mods])
  run(bus, ddir)
  assert bus.clock() <= 3.0 + 1e-9
  left = req(ddir)['modules']
  assert len(left) == 4  # nothing was cleared (all silent)
  res = result(ddir)
  assert any(m['reply'] == 'not_asked' for m in res['modules'])


# -- one-shot F-CAN probe ----------------------------------------------------

def probe(ddir):
  p = ddir / 'dtc_probe_fcan.json'
  return json.loads(p.read_text()) if p.exists() else None


def test_no_probe_flag_sends_nothing_on_bus1(ddir):
  bus = FakeBus([Module(0x29)])
  run(bus, ddir)
  assert all(s[3] == 0 for s in bus.sent)
  assert probe(ddir) is None


def test_probe_reads_every_address_on_bus1_once_and_removes_flag(ddir, events):
  (ddir / 'DtcProbeFcan').write_text('1')
  bus = FakeBus([Module(0x29), Module(0x12)], fcan=[Module(0x29, codes=[('5E20', 0x24)]), Module(0x02)], mirror=True, echo=True)
  run(bus, ddir)
  main = result(ddir)
  assert mod(main, 0x29)['reply'] == 'ok' and mod(main, 0x29)['codes'] == []  # main scan untouched by F-CAN replies
  b1 = [s for s in bus.sent if s[3] == 1 and s[2][1] != 0x30]
  assert sorted(s[2][0] for s in b1) == sorted(list(dtc_scan.MODULES) + [0x02])
  assert all(len(s[2]) == 8 and s[2][1:4] == bytes([4, 0x18, 2]) for s in b1)
  pr = probe(ddir)
  assert pr['bus'] == 1 and len(pr['modules']) == 19
  by = {m['addr']: m for m in pr['modules']}
  assert by[0x29]['reply'] == 'ok' and by[0x29]['codes'] == [{'code': '5E20', 'status': 0x24}]
  assert by[0x02]['reply'] == 'ok' and by[0x02]['name'] == 'SZL'
  assert by[0x12]['reply'] == 'no_reply'  # DME answers on bus 0 only
  assert any(a == 0x629 for a, _ in pr['raw'])
  assert not (ddir / 'DtcProbeFcan').exists()
  assert any(n == 'bmw_dtc_probe_fcan' for n, _ in events)
  # second start: no probe again
  bus2 = FakeBus([Module(0x29)])
  run(bus2, ddir)
  assert all(s[3] == 0 for s in bus2.sent)


def test_probe_waits_when_main_scan_skipped(ddir):
  (ddir / 'DtcProbeFcan').write_text('1')
  bus = FakeBus([Module(0x29)], speed=30.0)
  run(bus, ddir)
  assert bus.sent == []
  assert (ddir / 'DtcProbeFcan').exists()


def test_probe_stops_when_car_moves(ddir):
  (ddir / 'DtcProbeFcan').write_text('1')
  bus = FakeBus([Module(0x29)])
  bus.speed = lambda b: 0.0 if b.ms < 3500 else 10.0
  run(bus, ddir)
  pr = probe(ddir)
  assert pr['stop'] == 'moved'
  assert any(m['reply'] == 'not_asked' for m in pr['modules'])
  last_tx = max(s[0] for s in bus.sent)
  assert last_tx <= 3500 + 10


def test_probe_rejected_on_src193_stops(ddir):
  (ddir / 'DtcProbeFcan').write_text('1')
  bus = FakeBus([Module(0x29)])
  orig = bus.can_send

  def send(msgs):
    orig(msgs)
    for m in msgs:
      if m.src == 1:
        bus.queue.append((bus.ms, Can(kwp.TESTER, bytes(m.dat), 193)))
  bus.can_send = send
  run(bus, ddir)
  pr = probe(ddir)
  assert pr['stop'] == 'rejected' and pr['tx_rejected'] >= 1
  assert len([s for s in bus.sent if s[3] == 1]) == 1


# -- one-shot EGS / broadcast probe ------------------------------------------

def test_egs_probe_sends_three_8byte_frames_records_replies_and_removes_flag(ddir, events):
  (ddir / 'DtcProbeEgs').write_text('1')
  bus = FakeBus([Module(0x29), Module(0x12)], mirror=True, echo=True)
  orig = bus.can_send

  def send(msgs):
    orig(msgs)
    for m in msgs:
      if m.address == kwp.TESTER and m.dat[0] == 0xEF:   # functional read: DSC and EGS answer
        bus.queue.append((bus.ms + 10, Can(0x629, bytes.fromhex('f102580000000000'), 0)))
        bus.queue.append((bus.ms + 20, Can(0x618, bytes.fromhex('f1037f1878000000'), 0)))
        bus.queue.append((bus.ms + 40, Can(0x618, bytes.fromhex('f102580000000000'), 0)))
  bus.can_send = send
  run(bus, ddir)
  pr = json.loads((ddir / 'dtc_probe_egs.json').read_text())
  assert [x['step'] for x in pr['steps']] == ['broadcast_ff', 'egs_direct_00', 'broadcast_00']
  assert all(x['sent'] and len(bytes.fromhex(x['frame'])) == 8 for x in pr['steps'])
  ids = {r[1] for r in pr['steps'][0]['replies']}
  assert {'0x629', '0x618'} <= ids
  assert all(r[2].startswith('f1') for x in pr['steps'] for r in x['replies'])  # src 2 mirror not recorded twice
  assert len([r for r in pr['steps'][0]['replies'] if r[1] == '0x618']) == 2
  assert not (ddir / 'DtcProbeEgs').exists()
  assert any(n == 'bmw_dtc_probe_egs' for n, _ in events)
  sent = [s for s in bus.sent if s[1] == kwp.TESTER and s[2][0] in (0xEF,) or (s[1] == kwp.TESTER and s[2][:2] == bytes([0x18, 4]))]
  assert all(len(s[2]) == 8 and s[3] == 0 for s in sent)


def test_egs_probe_waits_when_main_scan_skipped(ddir):
  (ddir / 'DtcProbeEgs').write_text('1')
  bus = FakeBus([Module(0x29)], speed=30.0)
  run(bus, ddir)
  assert bus.sent == []
  assert (ddir / 'DtcProbeEgs').exists()


def test_no_egs_flag_sends_no_broadcast(ddir):
  bus = FakeBus([Module(0x29)])
  run(bus, ddir)
  assert not any(s[1] == kwp.TESTER and s[2][0] == 0xEF for s in bus.sent)
