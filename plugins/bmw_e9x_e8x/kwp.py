"""KWP2000 over ISO-TP with extended addressing (BMW E9x diagnostics).

Pure helpers, stdlib only. Tester requests go out on 0x6F1 with the target
module address as the first data byte; module replies come on 0x600 + addr
with 0xF1 (the tester address) as the first data byte:

  request   6F1  [addr, PCI, SID, ...]            (single frame, <= 6 payload bytes)
  reply     6xx  [F1, 0L, payload...]             single frame
            6xx  [F1, 1H, LL, payload x5]         first frame (total length HLL)
            6xx  [F1, 2N, payload x6]             consecutive frame, N = sequence
  flow ctl  6F1  [addr, 30, 00, 02]               send all, 2 ms separation
"""

TESTER = 0x6F1
TESTER_ADDR = 0xF1
PAD = 0x00  # EGS ignores FF-padded frames; the other modules accept 00 (routes 5c2-5c8)


def reply_id(addr: int) -> int:
  return 0x600 + addr


def request_frame(addr: int, payload: bytes) -> bytes:
  """Single-frame request, padded to 8 bytes with 0x00."""
  if len(payload) > 6:
    raise ValueError("single frame carries at most 6 payload bytes")
  frame = bytes([addr, len(payload)]) + bytes(payload)
  return frame + bytes([PAD]) * (8 - len(frame))


def flow_control_frame(addr: int) -> bytes:
  """Continue-to-send flow control: block size 0 (all), separation time 2 ms."""
  return bytes([addr, 0x30, 0x00, 0x02]) + bytes([PAD]) * 4


class Reassembler:
  """Reassembles one module's ISO-TP reply (extended addressing, tester 0xF1).

  Feed the data bytes of every frame received on that module's reply id.
  feed() returns the complete payload once it is whole, else None. After a
  first frame `needs_flow_control` is True (until the next feed()), so the
  caller sends exactly one flow-control frame per first frame.
  """

  def __init__(self):
    self.needs_flow_control = False
    self._buf = None
    self._total = 0
    self._seq = 0

  def reset(self) -> None:
    self._buf = None
    self._total = 0
    self._seq = 0

  def feed(self, dat: bytes):
    self.needs_flow_control = False
    if len(dat) < 2 or dat[0] != TESTER_ADDR:
      return None
    kind = dat[1] >> 4

    if kind == 0:  # single frame
      self.reset()
      n = dat[1] & 0x0F
      if 1 <= n <= 6 and len(dat) >= 2 + n:
        return bytes(dat[2:2 + n])
      return None

    if kind == 1:  # first frame
      self.reset()
      if len(dat) < 3:
        return None
      total = ((dat[1] & 0x0F) << 8) | dat[2]
      if total < 7:  # would have fit a single frame; malformed
        return None
      self._buf = bytearray(dat[3:8])
      self._total = total
      self._seq = 1
      self.needs_flow_control = True
      return None

    if kind == 2:  # consecutive frame
      if self._buf is None:
        return None
      if (dat[1] & 0x0F) != (self._seq & 0x0F):
        self.reset()
        return None
      self._buf += dat[2:8]
      self._seq += 1
      if len(self._buf) >= self._total:
        out = bytes(self._buf[:self._total])
        self.reset()
        return out
      return None

    # flow control from a module (or garbage PCI): not a reply payload
    return None


def parse_read_dtc(payload):
  """`58 N (hi lo status) x N` -> [("5E20", 0x24), ...]; None if not a valid positive reply."""
  if not payload or len(payload) < 2 or payload[0] != 0x58:
    return None
  n = payload[1]
  if len(payload) != 2 + 3 * n:
    return None
  return [(f"{payload[2 + 3 * i]:02X}{payload[3 + 3 * i]:02X}", payload[4 + 3 * i]) for i in range(n)]


def parse_negative(payload):
  """`7F sid nrc` -> nrc; None if not a negative response."""
  if payload and len(payload) >= 3 and payload[0] == 0x7F:
    return payload[2]
  return None


def parse_clear(payload) -> bool:
  """`54 ...` positive response to ClearDiagnosticInformation."""
  return bool(payload) and payload[0] == 0x54
