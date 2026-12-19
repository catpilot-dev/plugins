"""BMW E9x/E8x fault-code scan and queued clear, run inside the ignition-on ELM327 window.

Hook `car.post_fingerprint` (card.py, after fingerprinting and before FirmwareQueryDone):
`on_post_fingerprint(None, CP, can_recv, can_send)`. While that hook runs pandad still holds the
panda in ELM327 safety, so 0x6F1 diagnostic requests may be sent. Nothing is transmitted anywhere
else (no change to safety/bmw.h).

Order: brand check, toggle (data/DtcScan == '1'), 300 ms listen (foreign tester / speed), pending
clear (data/dtc_clear_request.json), scan of every module, atomic write of data/dtc.json, one
`bmw_dtc_scan` cloudlog event. Capped at 3.0 s from entry. Never raises.

One-shot F-CAN probe (data/DtcProbeFcan present, main scan not skipped or stopped): after dtc.json is written,
the same read request goes to every MODULES address plus 0x02 (SZL) on bus 1 (F-CAN), its own 3.0 s cap,
results in data/dtc_probe_fcan.json and a `bmw_dtc_probe_fcan` event; the flag is removed before the first frame.

Receive filter: replies and 0x1A0 only from src 0 (probe: replies from src 1, speed still from src 0). During ELM327 bus 2 mirrors PT-CAN (every frame
also arrives as src 2); own TX echoes as src 128 and panda-rejected TX as src 192.
"""
import json
import os
import re
import time

import kwp

try:  # swaglog is not importable in the plain test environment
  from openpilot.common.swaglog import cloudlog
except Exception:  # pragma: no cover
  cloudlog = None

try:
  from opendbc.car.can_definitions import CanData
  if not (isinstance(CanData, type) and hasattr(CanData, '_fields')):
    raise ImportError('stubbed opendbc')
except Exception:  # no opendbc (tests) or a mocked one: local stand-in with the same fields
  from collections import namedtuple
  CanData = namedtuple('CanData', ['address', 'dat', 'src'])

_PLUGIN_DIR = os.path.dirname(os.path.abspath(__file__))

FINGERPRINTS = ('BMW_E90', 'BMW_E82')

MODULES = {
  0x00: 'JBBF', 0x01: 'MRS', 0x12: 'DME', 0x17: 'EKP', 0x18: 'EGS', 0x29: 'DSC',
  0x3C: 'CDC', 0x40: 'CAS', 0x41: 'DWA', 0x50: 'SINE', 0x56: 'FZD', 0x60: 'KOMBI',
  0x62: 'MOSTGW', 0x63: 'CCC', 0x64: 'PDC', 0x6D: 'FAS', 0x72: 'FRM', 0x78: 'IHKA',
}

TOGGLE_FILE = 'DtcScan'
PROBE_FLAG = 'DtcProbeFcan'
PROBE_FILE = 'dtc_probe_fcan.json'
PROBE_BUS = 1            # F-CAN
PROBE_CAP_S = 3.0
PROBE_EXTRA = {0x02: 'SZL'}
EGS_PROBE_FLAG = 'DtcProbeEgs'
EGS_PROBE_FILE = 'dtc_probe_egs.json'
# one-shot bus-0 probe (ELM327 only passes 8-byte frames, so INPA's 6-byte frames cannot be copied exactly):
EGS_PROBE_STEPS = (
  ('broadcast_ff', bytes.fromhex('ef041802ffffffff'), 0.5),   # INPA's functional read, FF padding
  ('egs_direct_00', bytes.fromhex('18041802ffff0000'), 0.3),  # EGS physical, 00 padding
  ('broadcast_00', bytes.fromhex('ef041802ffff0000'), 0.5),   # functional, 00 padding
)
REQUEST_FILE = 'dtc_clear_request.json'
RESULT_FILE = 'dtc.json'

HOOK_CAP_S = 3.0        # whole hook (listen + clear + scan)
LISTEN_S = 0.3          # foreign-tester / speed listen before any transmit
MODULE_TIMEOUT_S = 0.15  # per read request
CLEAR_TIMEOUT_S = 1.0    # per clear request (7F 14 78 keeps waiting inside this)
SPEED_MAX_KPH = 0.5
SPEED_MAX_AGE_S = 0.5

SPEED_ADDR = 0x1A0
SPEED_SCALE = 0.103      # Speed.VehicleSpeed 0|12@1- kph

SRC_BUS0 = 0
SRC_REJECTED = 192       # panda-rejected TX echo (+ bus)

_CODE_RE = re.compile(r'^[0-9A-Fa-f]{4}$')


def _log(event, **fields):
  if cloudlog is None:
    return
  try:
    cloudlog.event(event, **fields)
  except Exception:
    pass


def _speed_kph(dat):
  if dat is None or len(dat) < 2:
    return None
  raw = dat[0] | ((dat[1] & 0x0F) << 8)
  if raw & 0x800:
    raw -= 0x1000
  return abs(raw * SPEED_SCALE)


class _Session:
  """CAN access for one hook run: tracked speed, tester detection, reply routing, gating."""

  def __init__(self, can_recv, can_send, clock, deadline, bus=SRC_BUS0):
    self.bus = bus
    self.capture = False      # record every 0x600-0x6FF reply-range frame on src == bus (probes)
    self.raw = []             # (addr, hex) of every 0x600-0x6FF reply-range frame on src == bus (probe only)
    self.can_recv = can_recv
    self.can_send = can_send
    self.clock = clock
    self.deadline = deadline
    self.speed = None
    self.speed_t = None
    self.foreign = False
    self.tx_rejected = 0
    self.stop = None          # None | "moved" | "rejected" | "deadline"
    self.asked = False        # True when the last ask() actually put a request on the bus
    self._expect = None
    self._inbox = []

  # -- receive ---------------------------------------------------------
  def drain(self, wait):
    batches = self.can_recv(wait_for_one=wait)
    now = self.clock()
    for batch in batches:
      for m in batch:
        addr, dat, src = m.address, m.dat, m.src
        if src == SRC_BUS0:
          if addr == SPEED_ADDR:
            v = _speed_kph(dat)
            if v is not None:
              self.speed = v
              self.speed_t = now
          elif addr == kwp.TESTER:
            self.foreign = True
          elif addr == self._expect and self.bus == SRC_BUS0:
            self._inbox.append(bytes(dat))
          if self.capture and self.bus == SRC_BUS0 and 0x600 <= addr <= 0x6FF and addr != kwp.TESTER:
            self.raw.append((round(now, 3), addr, bytes(dat).hex()))
        elif src == self.bus and self.bus != SRC_BUS0 and 0x600 <= addr <= 0x6FF and addr != kwp.TESTER:
          self.raw.append((addr, bytes(dat).hex()))
          if addr == self._expect:
            self._inbox.append(bytes(dat))
        elif src == SRC_REJECTED + self.bus and addr == kwp.TESTER:
          self.tx_rejected += 1

  def time_left(self):
    return self.deadline - self.clock()

  def standstill_now(self):
    """Latest 0x1A0 (src 0) is <= 0.5 km/h and <= 0.5 s old, after pulling the freshest batch."""
    self.drain(False)
    return (self.speed is not None and self.speed <= SPEED_MAX_KPH
            and self.speed_t is not None and (self.clock() - self.speed_t) <= SPEED_MAX_AGE_S)

  def gate(self):
    """True when a frame may be sent now; otherwise the hook stops (no further frame)."""
    if self.stop is not None:
      return False
    if self.time_left() <= 0:
      self.stop = 'deadline'
      return False
    if not self.standstill_now():
      self.stop = 'moved'
      return False
    return True

  # -- transmit --------------------------------------------------------
  def _send(self, dat):
    self.can_send([CanData(kwp.TESTER, dat, self.bus)])

  def ask(self, addr, payload, window, decide):
    """Send one request to `addr` and wait for decide(reply_payload) to return non-None.

    Returns decide()'s value, or None for no reply / aborted (self.stop says why when aborted).
    A first frame is answered with one flow-control frame (gated like any other frame).
    """
    self.asked = False
    if not self.gate():
      return None
    self._expect = None
    self._inbox = []
    rejected0 = self.tx_rejected
    try:
      self._expect = kwp.reply_id(addr)
      self._send(kwp.request_frame(addr, payload))
      self.asked = True
    except Exception as e:
      self._expect = None
      _log('bmw_dtc_send_error', addr=addr, error=repr(e))
      self.asked = True  # the frame may have left: count the module as asked, silent
      return None
    reasm = kwp.Reassembler()
    end = min(self.clock() + window, self.deadline)
    result = None
    try:
      while result is None:
        if self.clock() >= end:
          break
        self.drain(True)
        frames, self._inbox = self._inbox, []
        for dat in frames:
          full = reasm.feed(dat)
          if reasm.needs_flow_control:
            if not self.gate():
              return None
            try:
              self._send(kwp.flow_control_frame(addr))
            except Exception as e:
              _log('bmw_dtc_send_error', addr=addr, error=repr(e))
              return None
            end = max(end, min(self.clock() + MODULE_TIMEOUT_S, self.deadline))
          if full is not None:
            result = decide(full)
            if result is not None:
              break
        if self.tx_rejected > rejected0:
          self.stop = 'rejected'
          return None
    finally:
      self._expect = None
      self._inbox = []
    return result


def _decide_read(payload):
  codes = kwp.parse_read_dtc(payload)
  if codes is not None:
    return ('ok', codes)
  if payload[:2] == b'\x7f\x18':
    nrc = kwp.parse_negative(payload)
    if nrc is not None and nrc != 0x78:  # 0x78 = response pending: keep waiting
      return ('refused', nrc)
  return None


def _decide_clear(payload):
  if kwp.parse_clear(payload):
    return ('ok', None)
  if payload[:2] == b'\x7f\x14':
    nrc = kwp.parse_negative(payload)
    if nrc is not None and nrc != 0x78:
      return ('refused', nrc)
  return None


def _codes_json(codes):
  return [{'code': c, 'status': s} for c, s in codes]


def _module_entry(addr, reply, codes=()):
  return {'addr': addr, 'name': MODULES[addr], 'reply': reply, 'codes': _codes_json(codes)}


# -- files ---------------------------------------------------------------

def _read_flag(path):
  try:
    with open(path) as f:
      return f.read().strip()
  except OSError:
    return ''


def _atomic_write_json(path, obj):
  tmp = path + '.tmp'
  try:
    with open(tmp, 'w') as f:
      json.dump(obj, f)
      f.flush()
      os.fsync(f.fileno())
    os.replace(tmp, path)
  finally:
    try:
      os.unlink(tmp)
    except OSError:
      pass


def _remove(path):
  try:
    os.unlink(path)
    return True
  except FileNotFoundError:
    return False
  except OSError:
    return False


def _load_request(path):
  """Validated clear request -> ordered list of (addr, [CODES]); None if the file is invalid.

  Missing file -> []. Anything that does not validate returns None (the caller deletes the file).
  """
  try:
    with open(path) as f:
      data = json.load(f)
  except FileNotFoundError:
    return []
  except Exception:
    return None
  if not isinstance(data, dict) or not isinstance(data.get('modules'), list):
    return None
  out = []
  seen = set()
  for item in data['modules']:
    if not isinstance(item, dict):
      return None
    addr, codes = item.get('addr'), item.get('codes')
    if type(addr) is not int or addr not in MODULES or addr in seen:
      return None
    if not isinstance(codes, list) or not all(isinstance(c, str) and _CODE_RE.match(c) for c in codes):
      return None
    seen.add(addr)
    out.append((addr, [c.upper() for c in codes]))
  return out


def _write_request(path, pending):
  if not pending:
    _remove(path)
    return
  _atomic_write_json(path, {'modules': [{'addr': a, 'codes': list(c)} for a, c in pending]})


def _boot_id():
  try:
    with open('/proc/sys/kernel/random/boot_id') as f:
      return f.read().strip()
  except OSError:
    return ''


# -- scan ----------------------------------------------------------------

def _clear_pending(sess, pending, req_path, results, clear_log):
  """Run the queued clear. `results` collects per-module read entries (addr -> modules[] entry)."""
  remaining = list(pending)

  def drop(addr):
    nonlocal remaining
    remaining = [(a, c) for a, c in remaining if a != addr]
    _write_request(req_path, remaining)

  for addr, confirmed in pending:
    if sess.stop is not None:
      break
    name = MODULES[addr]
    pre = sess.ask(addr, bytes([0x18, 0x02, 0xFF, 0xFF]), MODULE_TIMEOUT_S, _decide_read)
    if pre is None:
      if not sess.asked:
        break  # aborted before asking: stays queued, nothing recorded
      results[addr] = _module_entry(addr, 'no_reply')
      clear_log.append({'addr': addr, 'name': name, 'before': [], 'result': 'no_reply'})
      continue
    kind, val = pre
    if kind == 'refused':
      results[addr] = _module_entry(addr, 'refused')
      clear_log.append({'addr': addr, 'name': name, 'before': [], 'result': f'refused:0x{val:02X}'})
      continue
    before = val
    results[addr] = _module_entry(addr, 'ok', before)
    if any(c not in confirmed for c, _ in before):
      # a code the user has not seen: never clear over it; the module shows red with the new list
      clear_log.append({'addr': addr, 'name': name, 'before': _codes_json(before), 'result': 'cancelled:new_codes'})
      drop(addr)
      continue
    if not before:
      # memory already empty: nothing to erase, no clear frame is sent
      clear_log.append({'addr': addr, 'name': name, 'before': [], 'result': 'ok'})
      drop(addr)
      continue
    res = sess.ask(addr, bytes([0x14, 0xFF, 0xFF]), CLEAR_TIMEOUT_S, _decide_clear)
    if res is None:
      if sess.asked:
        clear_log.append({'addr': addr, 'name': name, 'before': _codes_json(before), 'result': 'no_reply'})
      continue  # stays queued
    ckind, cval = res
    if ckind == 'refused':
      clear_log.append({'addr': addr, 'name': name, 'before': _codes_json(before), 'result': f'refused:0x{cval:02X}'})
      continue  # stays queued
    clear_log.append({'addr': addr, 'name': name, 'before': _codes_json(before), 'result': 'ok'})
    drop(addr)
    del results[addr]  # the fresh read after 54 becomes the module's entry
    post = sess.ask(addr, bytes([0x18, 0x02, 0xFF, 0xFF]), MODULE_TIMEOUT_S, _decide_read)
    if post is None:
      if sess.asked:
        results[addr] = _module_entry(addr, 'no_reply')
    elif post[0] == 'ok':
      results[addr] = _module_entry(addr, 'ok', post[1])
    else:
      results[addr] = _module_entry(addr, 'refused')


def _scan(sess, results):
  for addr in MODULES:
    if addr in results:
      continue
    if sess.stop is not None:
      break
    res = sess.ask(addr, bytes([0x18, 0x02, 0xFF, 0xFF]), MODULE_TIMEOUT_S, _decide_read)
    if res is None:
      if not sess.asked:
        break  # gate closed (moved / cap): this and the rest stay not_asked
      results[addr] = _module_entry(addr, 'no_reply')
    elif res[0] == 'ok':
      results[addr] = _module_entry(addr, 'ok', res[1])
    else:
      results[addr] = _module_entry(addr, 'refused')


def on_post_fingerprint(default, CP, can_recv, can_send, *, data_dir=None, clock=time.monotonic):
  try:
    _run(CP, can_recv, can_send, data_dir, clock)
  except Exception as e:
    _log('bmw_dtc_scan_error', error=repr(e))
  return None


def _run(CP, can_recv, can_send, data_dir, clock):
  fp = getattr(CP, 'carFingerprint', '')
  fp = str(getattr(fp, 'name', fp))
  if fp not in FINGERPRINTS:
    return
  data_dir = data_dir or os.path.join(_PLUGIN_DIR, 'data')
  req_path = os.path.join(data_dir, REQUEST_FILE)

  if _read_flag(os.path.join(data_dir, TOGGLE_FILE)) != '1':
    if _remove(req_path):  # toggle off must not leave a hidden clear behind
      _log('bmw_dtc_clear_request_dropped', reason='toggle_off')
    return

  t0 = clock()
  scan_mono = time.monotonic()
  sess = _Session(can_recv, can_send, clock, t0 + HOOK_CAP_S)

  # listen: foreign tester (INPA) on 0x6F1 src 0, speed from 0x1A0
  listen_end = t0 + LISTEN_S
  while clock() < listen_end:
    sess.drain(True)

  skipped = None
  if sess.foreign:
    skipped = 'tester_present'
  elif sess.speed is None:
    skipped = 'no_speed'
  elif sess.speed > SPEED_MAX_KPH:
    skipped = 'moving'

  results = {}
  clear_log = []
  if skipped is None:
    try:
      pending = _load_request(req_path)
      if pending is None:
        _remove(req_path)
        _log('bmw_dtc_clear_request_invalid')
        pending = []
      if pending:
        _clear_pending(sess, pending, req_path, results, clear_log)
      _scan(sess, results)
    except Exception as e:
      _log('bmw_dtc_scan_error', error=repr(e))
    if sess.stop == 'moved':
      skipped = 'moved'

  modules = []
  for addr in MODULES:
    modules.append(results.get(addr) or _module_entry(addr, 'not_asked'))
  if skipped in ('tester_present', 'no_speed', 'moving'):
    modules = []
    clear_log = []

  out = {
    'version': 1,
    'boot_id': _boot_id(),
    'scan_mono': scan_mono,
    'skipped': skipped,
    'tx_rejected': sess.tx_rejected,
    'modules': modules,
    'clear': clear_log,
  }
  try:
    os.makedirs(data_dir, exist_ok=True)
    _atomic_write_json(os.path.join(data_dir, RESULT_FILE), out)
  except Exception as e:
    _log('bmw_dtc_scan_error', error=repr(e), where='write')

  _log('bmw_dtc_scan',
       duration_s=round(clock() - t0, 3), skipped=skipped, tx_rejected=sess.tx_rejected,
       modules=[{'addr': m['addr'], 'reply': m['reply'], 'codes': [c['code'] for c in m['codes']]} for m in modules],
       clear=clear_log)

  if skipped is None and sess.stop is None and os.path.exists(os.path.join(data_dir, EGS_PROBE_FLAG)):
    try:
      _probe_egs(sess, can_recv, can_send, clock, data_dir)
    except Exception as e:
      _log('bmw_dtc_scan_error', error=repr(e), where='probe_egs')

  if skipped is None and sess.stop is None and os.path.exists(os.path.join(data_dir, PROBE_FLAG)):
    try:
      _probe_fcan(sess, can_recv, can_send, clock, data_dir)
    except Exception as e:
      _log('bmw_dtc_scan_error', error=repr(e), where='probe')


def _probe_egs(sess0, can_recv, can_send, clock, data_dir):
  """One-shot bus-0 probe: INPA-style functional read (0xEF) and an EGS physical read with 00 padding; raw replies."""
  _remove(os.path.join(data_dir, EGS_PROBE_FLAG))  # one-shot even if this run fails
  t0 = clock()
  sess = _Session(can_recv, can_send, clock, t0 + PROBE_CAP_S)
  sess.speed, sess.speed_t = sess0.speed, sess0.speed_t
  sess.capture = True
  steps = []
  for name, dat, window in EGS_PROBE_STEPS:
    if not sess.gate():
      steps.append({'step': name, 'sent': False, 'replies': []})
      continue
    sess.raw = []
    rejected0 = sess.tx_rejected
    ts = clock()
    sess._send(dat)
    end = min(ts + window, sess.deadline)
    while clock() < end:
      sess.drain(True)
    steps.append({'step': name, 'sent': True, 'frame': dat.hex(), 'rejected': sess.tx_rejected > rejected0,
                  'replies': [[round(t - ts, 3), hex(a), h] for t, a, h in sess.raw[:60]]})
  out = {'version': 1, 'boot_id': _boot_id(), 'stop': sess.stop, 'tx_rejected': sess.tx_rejected, 'steps': steps}
  _atomic_write_json(os.path.join(data_dir, EGS_PROBE_FILE), out)
  _log('bmw_dtc_probe_egs', duration_s=round(clock() - t0, 3), stop=sess.stop,
       steps=[{'step': x['step'], 'ids': sorted({r[1] for r in x['replies']})} for x in steps])


def _probe_fcan(sess0, can_recv, can_send, clock, data_dir):
  """One-shot read of every module address (+ SZL) on F-CAN; records parsed and raw replies."""
  _remove(os.path.join(data_dir, PROBE_FLAG))  # one-shot even if this run fails
  t0 = clock()
  sess = _Session(can_recv, can_send, clock, t0 + PROBE_CAP_S, bus=PROBE_BUS)
  sess.speed, sess.speed_t = sess0.speed, sess0.speed_t
  names = dict(MODULES)
  names.update(PROBE_EXTRA)
  results = []
  for addr in sorted(names):
    if sess.stop is not None:
      results.append({'addr': addr, 'name': names[addr], 'reply': 'not_asked', 'codes': []})
      continue
    res = sess.ask(addr, bytes([0x18, 0x02, 0xFF, 0xFF]), MODULE_TIMEOUT_S, _decide_read)
    if res is None:
      reply, codes = ('no_reply' if sess.asked else 'not_asked'), []
    elif res[0] == 'ok':
      reply, codes = 'ok', res[1]
    else:
      reply, codes = 'refused', []
    results.append({'addr': addr, 'name': names[addr], 'reply': reply, 'codes': _codes_json(codes)})
  out = {'version': 1, 'boot_id': _boot_id(), 'bus': PROBE_BUS, 'stop': sess.stop,
         'tx_rejected': sess.tx_rejected, 'modules': results, 'raw': sess.raw[:200]}
  _atomic_write_json(os.path.join(data_dir, PROBE_FILE), out)
  _log('bmw_dtc_probe_fcan', duration_s=round(clock() - t0, 3), stop=sess.stop, tx_rejected=sess.tx_rejected,
       ok=[m['addr'] for m in results if m['reply'] == 'ok'], raw=sess.raw[:50])
