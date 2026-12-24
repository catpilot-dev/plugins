"""The ramp rules. Pure, no I/O, the clock is passed in.

ExitSlow: a lower MAX from the driver's exit signal until the ramp. Step 1 eases to EXIT_KPH on the main road:
started by the map (a ramp start ahead) or by the camera (the road narrows). Step 2, on the ramp, holds it.
OnRamp: whether the car is on a motorway or trunk ramp, where a guessed road MAX is at least RAMP_MAX_KPH.
speedlimitd.py feeds both and hands the results to max_rule.compute_max. Reasons, measurements and limits:
DESIGN.md "Slowing down for exits" and "MAX on ramps".
"""

EXIT_KPH = 60                 # step 1 and step 2
DESCENT_GENTLE = 0.5          # m/s2, planner_hook.CEIL_A_DOWN
DESCENT_FIRM = 0.8            # m/s2, speedlimitd.COMFORT_BRAKE

START_MIN_KPH = 50.0
RAMP_FROM_M, RAMP_TO_M = -25.0, 300.0   # step 1 starts with a ramp start this far ahead
RAMP_SIDE_M = 10.0            # and at most this far sideways
RAMP_NEAR_M = 30.0            # step 2 starts at most this far before the ramp start
RAMP_PASSED_M = 60.0          # step 1 ends this far past it
RAMP_KEEP_S = 20.0            # step 2 ends after this
MAIN_ROAD_QUERIES = 2         # map queries in a row on the main road that end step 2
WIDE_ROAD_S = 3.0             # or this long off the ramp on a road with 3 lanes or more

LANES_SIGNAL_S = 7.0          # the lanes must fall within this of the last blinker tick
LANES_KEEP_S = 5.0            # step 1 by camera ends after this

NEW_SIGNAL_GAP_S = 1.5        # a blinker off for longer than this starts a new signal
DROP_SIGNAL_S = 10.0          # a road limit drop this soon after a signal descends at DESCENT_FIRM
DROP_KEEP_S = 20.0            # for this long, or until the limit rises
MAX_GAP_S = 3.0               # a longer gap between updates, or a clock going back, forgets everything

RAMP_MAX_KPH = 60             # the least road MAX on a ramp
RAMP_END_S = 10.0             # kept this long after the last tick on a ramp
RAMP_START_QUERIES = 2        # map queries in a row on a ramp before it counts
RAMP_CLASSES = ('motorway_link', 'trunk_link')
FAST_CLASSES = ('motorway', 'trunk') + RAMP_CLASSES   # a fresh match of any other class ends the ramp at once


class ExitSlow:
  def __init__(self):
    self.reset()

  def reset(self, why: str = ''):
    self._step = 0                # by map: 0 none, 1 on the main road, 2 on the ramp
    self._ramp_pos = 0.0          # travelled distance at which the ramp starts
    self._main_name = ''
    self._step2_t = 0.0
    self._sample = None           # number of the last map query seen
    self._main_matches = 0        # map queries in a row on the main road
    self._wide_t = None           # since when off the ramp on a wide road
    self._camera_t = None         # start of step 1 by camera
    self._lanes = 0
    self._signal_t = None         # last exit-side blinker tick
    self._gas_block = False       # gas ended step 1: wait for a new signal
    self._limit = None            # previous road limit
    self._drop = None             # (time, limit) of the last signalled road limit drop
    self._t = None
    self._ended = why

  @property
  def phase(self) -> int:
    """0 = MAX untouched, 1 = easing on the main road, 2 = on the ramp."""
    return self._step or int(self._camera_t is not None)

  @property
  def why(self) -> str:
    """What holds MAX down now (map, camera, ramp), else what ended it last."""
    if self._step:
      return 'ramp' if self._step == 2 else 'map'
    return 'camera' if self._camera_t is not None else self._ended

  def update(self, t: float, v_kph: float, exit_side: bool, other_side: bool, ramps: list, on_ramp: bool,
             way: tuple | None, sample: int, lanes: int, pos_m: float, road_limit: float, gas: bool = False,
             expressway: bool = False) -> tuple[int, float]:
    """One tick -> (exit MAX in km/h, 0 = none; descent rate in m/s2).

    ramps, way: OsmTileReader.exit_context; sample: its query number; pos_m: distance travelled;
    lanes, road_limit: as published; expressway: the published osmHwType is motorway."""
    if self._t is not None and not 0.0 <= t - self._t <= MAX_GAP_S:
      self.reset('gap')
    self._t = t
    if exit_side and other_side:    # hazard lights: no signal of either side
      exit_side = other_side = False
    if exit_side:
      if self._signal_t is None or t - self._signal_t > NEW_SIGNAL_GAP_S:
        self._gas_block = False
      self._signal_t = t
    if gas and (self._step == 1 or self._camera_t is not None):
      self._gas_block = True
    may_start = v_kph >= START_MIN_KPH and not on_ramp and not gas and not self._gas_block

    self._note_limit(t, road_limit)
    self._note_map_match(way, sample)
    self._map_steps(t, exit_side and may_start, other_side, ramps, on_ramp, way, lanes, pos_m, gas)
    self._camera_step(t, may_start, other_side, lanes, gas, expressway)

    if self._step == 2:
      return EXIT_KPH, DESCENT_FIRM
    return (EXIT_KPH if self.phase else 0), (DESCENT_FIRM if self._drop else DESCENT_GENTLE)

  def _signalled(self, t: float, within_s: float) -> bool:
    return self._signal_t is not None and t - self._signal_t <= within_s

  def _note_limit(self, t: float, limit: float):
    if self._limit is not None and limit < self._limit and self._signalled(t, DROP_SIGNAL_S):
      self._drop = (t, limit)
    elif self._drop and (limit > self._drop[1] or t - self._drop[0] > DROP_KEEP_S):
      self._drop = None
    self._limit = limit

  def _note_map_match(self, way, sample: int):
    if self._step and sample != self._sample:
      on_main = way is not None and not way[0].endswith('_link') and way[1] != '' and way[1] == self._main_name
      self._main_matches = self._main_matches + 1 if on_main else 0
    self._sample = sample

  def _map_steps(self, t, start, other_side, ramps, on_ramp, way, lanes, pos_m, gas):
    if self._step == 0:
      near = [ahead for ahead, side in ramps if RAMP_FROM_M < ahead <= RAMP_TO_M and abs(side) <= RAMP_SIDE_M]
      if start and near:
        self._step, self._ramp_pos, self._main_name, self._main_matches = 1, pos_m + min(near), way[1] if way else '', 0
    elif self._step == 1:
      if on_ramp and pos_m >= self._ramp_pos - RAMP_NEAR_M:
        self._step, self._step2_t, self._wide_t, self._main_matches = 2, t, None, 0
      elif other_side:
        self._end('other side')
      elif gas:
        self._end('gas')
      elif pos_m > self._ramp_pos + RAMP_PASSED_M:
        self._end('passed')
    else:
      if on_ramp or lanes < 3:
        self._wide_t = None
      elif self._wide_t is None:
        self._wide_t = t
      if other_side:
        self._end('other side')
      elif self._main_matches >= MAIN_ROAD_QUERIES:   # the ramp match was false, or the car came back
        if pos_m > self._ramp_pos + RAMP_PASSED_M:
          self._end('main road')
        else:
          self._step = 1
      elif t - self._step2_t > RAMP_KEEP_S:
        self._end('done')
      elif self._wide_t is not None and t - self._wide_t >= WIDE_ROAD_S:
        self._end('wide road')

  def _camera_step(self, t, may_start, other_side, lanes, gas, expressway):
    if self._camera_t is None:
      narrowed = self._lanes >= 3 and lanes <= 2
      if narrowed and may_start and self._signalled(t, LANES_SIGNAL_S) and not other_side and not expressway:
        self._camera_t = t
    else:
      ends = (('lanes back', lanes >= 3), ('other side', other_side), ('gas', gas), ('expressway', expressway),
              ('time', t - self._camera_t > LANES_KEEP_S), ('ramp', self._step == 2))
      why = next((name for name, over in ends if over), None)
      if why:
        self._camera_t = None
        if not self._step:
          self._ended = why
    self._lanes = lanes

  def _end(self, why: str):
    self._step, self._ended = 0, why


class OnRamp:
  def __init__(self):
    self.reset()

  def reset(self):
    self._on = False
    self._sample = None           # number of the last map query seen
    self._matches = 0             # map queries in a row on a ramp
    self._ramp_t = 0.0            # last tick on a ramp while on
    self._t = None

  def update(self, t: float, on_ramp: bool, way_class: str, fresh: bool, sample: int, step2: bool) -> bool:
    """One tick -> the car is on a ramp.

    on_ramp: the matched way is one of RAMP_CLASSES under the car; way_class: its highway class, '' without a match;
    fresh: the match is not old; sample: its query number; step2: ExitSlow is in step 2, one match is enough."""
    if self._t is not None and not 0.0 <= t - self._t <= MAX_GAP_S:
      self.reset()
    self._t = t
    if sample != self._sample:
      self._sample = sample
      self._matches = self._matches + 1 if on_ramp else 0
    if fresh and way_class and way_class not in FAST_CLASSES:
      self._on = False
    elif on_ramp and (self._on or step2 or self._matches >= RAMP_START_QUERIES):
      self._on, self._ramp_t = True, t
    elif t - self._ramp_t > RAMP_END_S:
      self._on = False
    return self._on
