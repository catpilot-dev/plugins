"""Direct Tracking support: servo-column contact learning (ContactLearner), the
reversal noise guard (SignGuard) and the free-play take-up (FreePlayTakeUp).

Reasons and evidence: LATERAL_CONTROLLER.md, doc: "Contact learning and free-play
take-up" and doc: "Noise guard".

Sign convention: controller torque + = right.  c_right is the gap under right
torque, c_left the gap under left torque.
"""
import statistics

TAKEUP_NM = 0.35  # Nm: 0.3 stalled short of the contact, see the doc before lowering
CONTACT_TOL_DEG = 1.5  # deg: this close to a learned contact counts as seated
GUARD_PERSIST_S = 0.15  # s: opposite sign must persist this long
ANGLE_QUANTUM_DEG = 0.04395  # deg: wheel-angle resolution
SZL_CONFIRM_QUANTA = 3  # quanta of column motion that confirm a contact
TAKEUP_TIMEOUT_S = 0.4  # s
LEARN_MIN_SAMPLES = 200  # samples per side for the first median
LEARN_TAU_S = 60.0  # s: averaging time after it
LEARN_TQ_NM = 0.45  # Nm: minimum torque of a sample
LEARN_RATE_DPS = 1.0  # deg/s: maximum wheel rate of a sample
LEARN_HOLD_S = 0.2  # s: torque sign held before a sample counts (ruling R12)
CONTACT_WIDTH_RANGE = (3.0, 25.0)  # deg: plausible lash width


def _width_ok(c_right, c_left):
  return CONTACT_WIDTH_RANGE[0] <= abs(c_right - c_left) <= CONTACT_WIDTH_RANGE[1]


class ContactLearner:
  """Median of the first LEARN_MIN_SAMPLES per side, then EMA (tau LEARN_TAU_S). A sample counts only
  once the torque sign has held LEARN_HOLD_S, or mid-lash gaps are learned as contacts."""

  def __init__(self, dt=0.01):
    self._alpha = dt / LEARN_TAU_S
    self._hold_need = round(LEARN_HOLD_S / dt)
    self._hold_sign = 0
    self._hold_n = 0
    self._buf = {0: [], 1: []}   # 0 = right, 1 = left
    self._val = {0: None, 1: None}

  def observe(self, gap_deg, torque_nm, steer_rate_dps, ok):
    s = _sign(torque_nm) if ok else 0
    if s != self._hold_sign:
      self._hold_sign = s
      self._hold_n = 0
    if s != 0:
      self._hold_n += 1
    if (not ok or self._hold_n < self._hold_need
        or abs(torque_nm) <= LEARN_TQ_NM or abs(steer_rate_dps) >= LEARN_RATE_DPS):
      return
    s = 0 if torque_nm > 0 else 1
    if self._val[s] is None:
      self._buf[s].append(gap_deg)
      if len(self._buf[s]) >= LEARN_MIN_SAMPLES:
        self._val[s] = statistics.median(self._buf[s])
        self._buf[s] = []
    else:
      self._val[s] += self._alpha * (gap_deg - self._val[s])

  def contacts(self):
    """(c_right, c_left) once both sides are learned this drive, else None."""
    if self._val[0] is None or self._val[1] is None:
      return None
    c = (self._val[0], self._val[1])
    return c if _width_ok(*c) else None

  # Value equality, as SignGuard: controller state snapshots compare by content.
  __hash__ = None

  def __eq__(self, other):
    if not isinstance(other, ContactLearner):
      return NotImplemented
    return vars(self) == vars(other)


def _sign(x):
  return (x > 0) - (x < 0)


class SignGuard:
  """Commits to a push side; an opposite-side target passes only once the
  demand's sign has been opposite for persist_s (call observe at 20 Hz; only
  the sign of the observed value is read)."""

  def __init__(self, persist_s=GUARD_PERSIST_S, dt=0.05):
    self._need = round(persist_s / dt)
    self.side = 0
    self.suppressed = 0
    self._opp = 0

  def observe(self, demand):
    s = _sign(demand)
    if self.side != 0 and s == -self.side:
      self._opp += 1
    else:
      self._opp = 0

  def allow(self, target_frac):
    s = _sign(target_frac)
    if s == 0:
      return target_frac
    if self.side == 0:
      self.side = s
      return target_frac
    if s == self.side:
      return target_frac
    if self._opp >= self._need:
      self.side = s
      self._opp = 0
      return target_frac
    self.suppressed += 1
    return 0.0

  def reset(self):
    self.side = 0
    self._opp = 0

  # Value equality: controller state snapshots compare guards by content.
  __hash__ = None

  def __eq__(self, other):
    if not isinstance(other, SignGuard):
      return NotImplemented
    return vars(self) == vars(other)


class FreePlayTakeUp:
  """Fires a TAKEUP_NM step across the servo-column lash when the commanded torque crosses zero toward
  an unseated flank, only for a reversal of at least TAKEUP_NM (ruling R9). Hands over at the contact,
  on column motion, on timeout, or as soon as the target leaves its side (opposite or 0)."""

  def __init__(self, learner, steer_max_nm, dt=0.01):
    self._learner = learner
    self._steer_max = steer_max_nm
    self._timeout_ticks = round(TAKEUP_TIMEOUT_S / dt)
    self.state = 'unknown'
    self.fires = 0
    self.timeouts = 0
    self.last_ms = 0.0
    self._dt = dt
    self._s = 0
    self._angle0 = 0.0
    self._ticks = 0

  def seat(self, gap_deg):
    c = self._learner.contacts()
    if c is None:
      return 0
    if abs(gap_deg - c[0]) <= CONTACT_TOL_DEG:
      return +1
    if abs(gap_deg - c[1]) <= CONTACT_TOL_DEG:
      return -1
    return 0

  def _seat_state(self, gap_deg):
    return {+1: 'right', -1: 'left', 0: 'unknown'}[self.seat(gap_deg)]

  def step(self, torque_frac, ramp_step, target_frac, gap_deg, angle_deg, blocked,
           demand_frac=None):
    """torque_frac: commanded now; ramp_step: per-tick ramp toward
    target_frac, the decision target; demand_frac: that decision's target
    before the per-decision step cap (defaults to target_frac), which sizes
    the reversal for the TAKEUP_NM gate.  Returns the take-up torque
    fraction, or None when the caller's ramp owns the torque."""
    c = self._learner.contacts()
    if self.state == 'taking_up':
      s = self._s
      self._ticks += 1
      target = None if c is None else (c[0] if s > 0 else c[1])
      done = False
      if _sign(target_frac) != s:
        done = True   # reversed or released mid-take-up: nothing to take up for
      elif target is not None and abs(gap_deg - target) < CONTACT_TOL_DEG:
        done = True
      elif (angle_deg - self._angle0) * -s >= SZL_CONFIRM_QUANTA * ANGLE_QUANTUM_DEG:
        done = True
      elif self._ticks >= self._timeout_ticks:
        self.timeouts += 1
        done = True
      if not done:
        return s * TAKEUP_NM / self._steer_max
      self.last_ms = self._ticks * self._dt * 1000.0
      self.state = self._seat_state(gap_deg)
      return None

    self.state = self._seat_state(gap_deg)
    s = _sign(ramp_step)
    if (c is not None and not blocked and s != 0
        and torque_frac * s <= 0 and (torque_frac + ramp_step) * s > 0
        and self._size(target_frac, demand_frac, s) >= TAKEUP_NM
        and self.seat(gap_deg) != s):
      self._s = s
      self._angle0 = angle_deg
      self._ticks = 0
      self.fires += 1
      self.state = 'taking_up'
      return s * TAKEUP_NM / self._steer_max
    return None

  def _size(self, target_frac, demand_frac, s):
    """Reversal size in Nm on side s: the larger of the capped target and
    the uncapped demand (the demand alone decides a step-limited crossing)."""
    size = target_frac * s
    if demand_frac is not None:
      size = max(size, demand_frac * s)
    return size * self._steer_max

  def reset(self):
    self.state = 'unknown'
    self._s = 0
    self._ticks = 0

  # Value equality, as SignGuard; compares the learner by value too.
  __hash__ = None

  def __eq__(self, other):
    if not isinstance(other, FreePlayTakeUp):
      return NotImplemented
    return vars(self) == vars(other)
