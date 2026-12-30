#!/usr/bin/env python3
"""
Speed Limit Middleware — publishes one speedLimitState message at 5 Hz.

Base inference picks ONE source, in this order:
  1. OSM posted maxspeed — only when OsmDataIntegration is ON and _osm_gate()
     opens. In China, and before the country is resolved (no GPS fix yet),
     that gate additionally requires a confirmed G/S expressway ref and
     >= GS_OSM_MIN_KPH. See
     docs/superpowers/specs/2026-08-10-osm-gs-maxspeed-design.md
  2. G/S expressway table — sticky promote from the OSM road class ('gs_osm')
  3. Vision lane-count table ('lane_count')

Safety caps (predicted-curvature and reactive measured-a_y) then min() over
the base and can only ever lower it.

NOT WIRED — do not read these as live inputs:
  - YOLO sign reading: self.yolo_speed is never assigned (permanently 0), so
    the tier-1 branch in update() is unreachable. Sign vision is in
    development; assigning yolo_speed is the only hook it needs.
  - cereal/slot0.capnp: the schema of the cereal message used before
    speedLimitState moved to the plugin bus. plugin.json does not declare it, so
    it is not injected; kept only to decode old rlogs.
"""
import json
import math
import os
import re
import time
import tomllib
import openpilot.cereal.messaging as messaging
from openpilot.common.realtime import Ratekeeper

# max_rule and exit_slow are sibling modules: bare names on the device (plugin dir on
# sys.path), package form in the dev/test layout.
try:
  from exit_slow import DESCENT_GENTLE, MAX_GAP_S, RAMP_CLASSES, ExitSlow, OnRamp
  from max_rule import (MODE_MANUAL, MODE_SPEEDLIMITD, NAME_GUARD_S, VISION_HOLD_S, VisionHold,
                        compute_max, ramp_raises, round_half_up)
except ImportError:
  from plugins.speedlimitd.exit_slow import DESCENT_GENTLE, MAX_GAP_S, RAMP_CLASSES, ExitSlow, OnRamp
  from plugins.speedlimitd.max_rule import (MODE_MANUAL, MODE_SPEEDLIMITD, NAME_GUARD_S, VISION_HOLD_S,
                                            VisionHold, compute_max, ramp_raises, round_half_up)

# Mode persisted per onroad session ({"session": deviceState.startedMonoTime, "mode": ...}):
# a daemon restart mid-drive keeps manual; a new session starts in speedlimitd.
SESSION_MODE_PATH = '/data/plugins-runtime/speedlimitd/data/SessionMode'
RHD_REFRESH_S = 30.0    # IsRhdDetected is re-read this often (never per tick)
# The ramp rules (exit_slow.py; DESIGN.md "Slowing down for exits" and "MAX on ramps")
EXIT_COUNTRY = 'cn'             # 60 is a Chinese ramp speed
ON_RAMP_M = 15.0                # a *_link way at most this far away is the one under the car
EXIT_MAP_MAX_AGE_S = 2.0        # the map context of an older fix starts nothing
EXIT_CAR_STATE_MAX_AGE_S = 1.0  # without a newer carState there is no blinker and no speed
SESSION_GRACE_S = 3.0   # wait this long for deviceState before defaulting to speedlimitd

# Load speed tables from per-country TOML files
SPEED_TABLES_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'speed_tables')


def load_speed_table(country: str) -> tuple[dict, dict, int]:
  """Load a country's speed tables: (urban_table, nonurban_table, default_fallback)."""
  path = os.path.join(SPEED_TABLES_DIR, f'{country}.toml')
  with open(path, 'rb') as f:
    data = tomllib.load(f)

  urban = {k: dict(v) for k, v in data.get('urban', {}).items()}
  nonurban = {k: dict(v) for k, v in data.get('nonurban', {}).items()}
  fallback = data.get('default_fallback', 40)
  return urban, nonurban, fallback


def load_country_bboxes() -> list[tuple[str, list]]:
  """Load bounding boxes from all country TOML files.

  Returns list of (country_code, [min_lat, max_lat, min_lon, max_lon]).
  """
  bboxes = []
  for fname in os.listdir(SPEED_TABLES_DIR):
    if not fname.endswith('.toml'):
      continue
    with open(os.path.join(SPEED_TABLES_DIR, fname), 'rb') as f:
      data = tomllib.load(f)
    bbox = data.get('bbox')
    if bbox and len(bbox) == 4:
      bboxes.append((fname[:-5], bbox))
  return bboxes


def country_from_gps(lat: float, lon: float, bboxes: list) -> str | None:
  """Match lat/lon to a country code via bounding box lookup."""
  for code, (min_lat, max_lat, min_lon, max_lon) in bboxes:
    if min_lat <= lat <= max_lat and min_lon <= lon <= max_lon:
      return code
  return None


# Default to China; overridden by GPS auto-detection at runtime
SPEED_TABLE_URBAN, SPEED_TABLE_NONURBAN, DEFAULT_FALLBACK_SPEED = load_speed_table('cn')

# Standard speed limit values used in China (GB 5768)
_STANDARD_SPEEDS = [30, 40, 50, 60, 80, 100, 120]


def snap_to_standard_speed(speed: int) -> int:
  """Snap a computed speed to the nearest standard speed limit value.

  The vision curve cap produces raw values like 47, 75, 83 km/h.
  Speed limit signs always display standard values, so we snap for
  clean display and consistent planner behaviour.
  """
  return min(_STANDARD_SPEEDS, key=lambda s: abs(s - speed))


def _near_road_edge(model_msg) -> tuple[bool, bool]:
  """Check if the car is near the left or right road edge.

  When the outermost visible lane line is close to the road edge (within
  one lane width ~3.5m) and the road edge is detected with high confidence
  (low std), the car is in an edge lane and vision likely undercounts by 1.

  Returns (near_left_edge, near_right_edge).
  """
  if not hasattr(model_msg, 'roadEdges') or len(model_msg.roadEdges) < 2:
    return False, False
  if not hasattr(model_msg, 'roadEdgeStds') or len(model_msg.roadEdgeStds) < 2:
    return False, False

  probs = model_msg.laneLineProbs
  re_stds = model_msg.roadEdgeStds
  EDGE_STD_THRESH = 0.5  # confident road edge detection
  LANE_WIDTH = 3.5  # meters — gap between outermost line and edge must be < 1 lane

  # y positions at ~10m ahead (index 2)
  try:
    ll_y = [model_msg.laneLines[i].y[2] for i in range(4)]
    re_y = [model_msg.roadEdges[i].y[2] for i in range(2)]
  except (IndexError, AttributeError):
    return False, False

  # Left edge: use leftmost visible lane line (index 0 if visible, else 1)
  left_line_idx = 0 if probs[0] > 0.3 else 1
  near_left = (re_stds[0] < EDGE_STD_THRESH and probs[left_line_idx] > 0.3 and
               abs(ll_y[left_line_idx] - re_y[0]) < LANE_WIDTH)

  # Right edge: use rightmost visible lane line (index 3 if visible, else 2)
  right_line_idx = 3 if probs[3] > 0.3 else 2
  near_right = (re_stds[1] < EDGE_STD_THRESH and probs[right_line_idx] > 0.3 and
                abs(re_y[1] - ll_y[right_line_idx]) < LANE_WIDTH)

  return near_left, near_right


def infer_lane_count(model_msg) -> int:
  """Infer lane count from modelV2 laneLineProbs and roadEdges.

  The model outputs 4 lane lines (indices 0-3) and 2 road edges.
  Lane lines form lane boundaries; N visible lines = up to N-1 lanes
  on the visible side of the road.

  When the car is in an edge lane (close to a road edge), the far side
  of the road is harder to see, so we boost the count by 1 to compensate
  for the likely unseen lane(s) on the opposite side.

  Returns estimated total lane count (1-6+).
  """
  if not hasattr(model_msg, 'laneLineProbs') or len(model_msg.laneLineProbs) < 4:
    return 1

  probs = model_msg.laneLineProbs
  # Count lane lines with reasonable confidence
  visible_lines = sum(1 for p in probs if p > 0.3)

  # visible_lines → lane estimate:
  #   4 lines = 3 lane gaps visible, likely 4+ lane road
  #   3 lines = 2 lane gaps, likely 3-4 lane road
  #   2 lines (inner pair) = our lane + neighbors, at least 2 lanes
  #   1 or 0 = single lane
  if visible_lines >= 4:
    base_count = 4
  elif visible_lines >= 3:
    base_count = 3
  elif visible_lines >= 2:
    base_count = 2
  else:
    base_count = 1

  # --- Fix G: bounded-road demote — "3 lines with both edges → 2 lanes" -------
  # Canonical rule (user decision, 2026-08-05): when EXACTLY 3 lane lines are
  # visible AND both road edges are "bounded" — each edge nearly-confident (std
  # below DEMOTE_FAR_STD_MAX) AND hugging the outermost visible line on its side
  # (|edge y - outer line y| below DEMOTE_EDGE_GAP_MAX, both read at y-index 2,
  # ~10 m) — the road is physically closed and holds exactly 2 lanes: the count
  # is 2 (→ 40 km/h) and the edge boost below is naturally unreachable (base
  # 2 < 3). Side selection / y-index / visibility mirror _near_road_edge exactly
  # (the replay gate replicated it): outermost left = idx 0 if probs[0]>0.3 else
  # 1; outermost right = idx 3 if probs[3]>0.3 else 2; positions at y-index 2.
  # Config DEMOTE_FAR_STD_MAX=0.9 / DEMOTE_EDGE_GAP_MAX=1.5 is the replay-gated
  # grid point s0.9/g1.5.
  #
  # ACCEPTED TRADE / DESIRED BEHAVIOR (user decision 2026-08-05, made with the
  # replay-gate numbers in view — same precedent style as the edge-boost gate
  # below). The gate catches ~83% of the driver-audited 3e5 ramp exemplar but
  # also fires on barrier/wall-adjacent 3-line highway stretches, in runs that
  # can exceed the 3 s narrow-confirmation threshold (~+5 narrow commits per
  # ~4.5 h battery, each briefly showing 40). Per the user: a wall or barrier
  # hugging the outer line IS a real
  # road edge — most often a construction zone occupying lanes, where the human
  # response is to slow down, so demoting to 40 there is the CORRECT read, not a
  # false positive. The genuine residual cost is only the subset where the
  # barrier is a permanent sound wall / median divider at full lane count; that
  # remains gas-overridable. (Field audits 2026-08-05: both replay-flagged
  # "false fire" specimens — 3d0 seg34 connector, seg56 frontage — proved to be
  # genuine 2-lane roads; the practical residual is smaller than gated.) Pinned in
  # test_demote_accepted_wide_road_characterization AS desired construction-
  # squeeze behavior (with the permanent-barrier residual noted) so any future
  # change to it is a conscious one.
  DEMOTE_FAR_STD_MAX = 0.9   # each edge std must be below this to count as bounded
  DEMOTE_EDGE_GAP_MAX = 1.5  # edge must hug its outermost line within this (m) @ ~10 m
  if (visible_lines == 3 and hasattr(model_msg, 'roadEdges') and
      len(model_msg.roadEdges) >= 2 and hasattr(model_msg, 'roadEdgeStds') and
      len(model_msg.roadEdgeStds) >= 2):
    re_stds = model_msg.roadEdgeStds
    try:
      ll_y = [model_msg.laneLines[i].y[2] for i in range(4)]
      re_y = [model_msg.roadEdges[i].y[2] for i in range(2)]
    except (IndexError, AttributeError):
      ll_y = None
    if ll_y is not None:
      left_idx = 0 if probs[0] > 0.3 else (1 if probs[1] > 0.3 else None)
      right_idx = 3 if probs[3] > 0.3 else (2 if probs[2] > 0.3 else None)
      left_bounded = (left_idx is not None and re_stds[0] < DEMOTE_FAR_STD_MAX and
                      abs(re_y[0] - ll_y[left_idx]) < DEMOTE_EDGE_GAP_MAX)
      right_bounded = (right_idx is not None and re_stds[1] < DEMOTE_FAR_STD_MAX and
                       abs(re_y[1] - ll_y[right_idx]) < DEMOTE_EDGE_GAP_MAX)
      if left_bounded and right_bounded:
        return 2

  # Edge boost: when the car is driving next to the road edge and the vision lane
  # count is >= 3, vision likely misses the far-side lane(s) — assume actual =
  # vision_lane_count + 1 (cap 4). At <= 2 visible lanes next to an edge the
  # evidence indicates a genuinely narrow road/ramp, not a wide road with an
  # unseen far side — no boost (user definition, 2026-08-03). Route 3de seg 19: a
  # >=2 boost inflated an exit link's honest 2-line reading, defeating the narrow
  # confirmation, the lane≤2 G/S escape, and the ramp-40.
  #
  # ACCEPTED TRADE (user decision 2026-08-03, made with the replay + review
  # numbers in view). Deploy-gate replay: gating to >=3 adds ~1 wide-road
  # spurious-40 per ~2 h (龙东大道-class, gas-overridable), and — via a ≥3 s
  # sustained edge-lane MISREAD reading base 2 on a genuine expressway — used to
  # release a 100/120 G/S hold to 40 (review F1). Both were accepted in exchange
  # for the counter reporting what vision actually sees on narrow roads. Since
  # 2026-11-09 (user decision, route 534) the F1 half is closed: a narrow count
  # on a G/S way the tile reader still matches no longer releases the hold (see
  # the gs_released block and test_f1_edge_misread_holds_expressway_promote).
  if base_count >= 3:
    near_left, near_right = _near_road_edge(model_msg)
    if near_left or near_right:
      base_count = min(base_count + 1, 4)

  return base_count


# --- Lateral-acceleration params (2026-07-28 layer contract) ---------------
# speedlimitd owns lateral acceleration via vEgo. Two knobs, both read from the
# persisted plugin param store (config.read_plugin_param) and parsed as a raw
# m/s² value per the README contract. The "Mapd" prefix in both names is
# legacy only: they tune the vision curve caps, and renaming them would orphan
# the values already stored on devices.
#   MapdCurveTargetLatAccel — proactive vision-curve target a_y (default 1.8)
#   MapdReactLatAccel       — reactive measured-a_y threshold (default 2.5, 0=off)
CURVE_LAT_ACCEL_DEFAULT = 1.8
CURVE_LAT_ACCEL_MIN = 1.0
CURVE_LAT_ACCEL_MAX = 3.0
REACT_LAT_ACCEL_DEFAULT = 2.5
REACT_LAT_ACCEL_MIN = 1.8
REACT_LAT_ACCEL_MAX = 3.0
CURVE_SPEED_PARAM = 'CurveSpeedEnabled'   # '0' = curve caps off, upstream CurveSpeed in charge

# Reactive measured-a_y cap tuning.
REACT_TAU = 0.3            # s — low-pass time constant on measured a_y
REACT_ENGAGE_S = 0.5      # s — |a_y| must exceed threshold this long to engage
REACT_QUIET_S = 2.0       # s — |a_y| must stay quiet this long before release
REACT_QUIET_MARGIN = 0.3  # m/s² — release deadband below threshold
REACT_HYST_MS = 1.0       # m/s — extra reduction below the sqrt() cap
REACT_RELEASE_RATE = 1.0  # m/s per s — cap ramp-up rate during release
REACT_MIN_SPEED = 30.0 / 3.6     # m/s (30 km/h) — below this the cap defers to the
                          # driver: prevents ratchet-to-zero when measured a_y
                          # is speed-independent (banking, yaw bias, a
                          # tightening spiral) and kills parking-speed noise
                          # engagement.
REACT_MOTION_STALE_S = 1.0  # s — no deviceMotion update for longer than this
                               # while engaged forces the release ramp: a
                               # stalled localizer must not latch a speed cap
                               # indefinitely. Held-slow is safe briefly; an
                               # unbounded latch is not.


def _parse_lat_accel(raw, default: float, lo: float, hi: float,
                     zero_disables: bool = False) -> float:
  """Parse a lateral-accel param string into a clamped m/s² value.

  Unset (''), unparseable, or non-finite → `default`. A literal 0 → `default`
  unless `zero_disables` (then 0.0, meaning the feature is off). Otherwise the
  value is clamped to [lo, hi].
  """
  try:
    val = float(raw)
  except (TypeError, ValueError):
    return default
  if not math.isfinite(val):
    return default
  if val == 0.0:
    return 0.0 if zero_disables else default
  return min(max(val, lo), hi)


# --- Distance-aware curve approach + tight-curve a_y derating (route 3d0) ---
COMFORT_BRAKE = 0.8  # m/s² — matches DCC's comfortable decel envelope so the
                     # commanded speed profile is actually ACHIEVABLE. Route 3d0
                     # seg 61: the first hairpin leg was entered at 44 km/h
                     # against a 29 km/h cap because nothing planned the
                     # deceleration POINT — DCC bleeds only ~1 m/s², so a
                     # late-seen sharp curve arrives over-speed. v_now =
                     # sqrt(v_curve² + 2·a·d) is the speed at which braking at
                     # COMFORT_BRAKE over the remaining distance d still makes
                     # the curve; the cap thus tightens as the curve nears
                     # instead of issuing an un-followable one-shot drop.
TIGHT_CURVE_FACTOR = 0.75  # a_y target derate at hairpin-class curvature. Route
                           # 3d0 seg 60: even at the comfort target the model
                           # cuts toward the inner line (gap 0.05 m at a correct
                           # 32 km/h); a lower a_y target buys lateral margin and
                           # driver reaction time. The inner-line cut itself is
                           # model-level (0.11.2 is the yardstick) — this only
                           # buys margin around it.


# Curvature below this is a straight road (~330 m radius); the vision curve
# cap's gate.
KAPPA_MEAS_MIN_V = 2.0   # m/s (7.2 km/h): the measured-apex term |yaw|/v is only meaningful above this.
                         # Route 5bb (2026-12-17): at a stop the localizer's yaw noise (median 0.002,
                         # p99 0.013 rad/s) over max(v, 0.1) read as kappa ~0.02 -> cap 30 and a CURVE
                         # label at every traffic light (505 of 556 stop samples, 489 from this term
                         # alone). The model-path cap and the reactive cap are not gated.
CURVE_GATE_KAPPA = 0.003

# Reasons and fit: DESIGN.md "Curve caps".
CURVE_COMP_T = [0.0, 1.0, 2.0, 3.0, 4.0]            # s ahead
CURVE_COMP_GAIN = [1.0, 1.12, 1.19, 1.32, 1.5]      # the model under-reads curvature ahead by this much
CURVE_DELAY_S = 1.0                                 # s of travel at v_ego taken off the braking distance
CURVE_TIGHT_KAPPA = [0.008, 0.015]                  # the target rises by CURVE_TIGHT_BONUS over this range
CURVE_TIGHT_BONUS = 0.2                             # m/s2
CURVE_HOLD_S = 3.0                                  # s the tightest cap is held
CURVE_RELEASE_KPH_S = 5.0                           # km/h per s rise after the hold
CURVE_RELEASE_DT_MAX = 0.5                          # s
CURVE_RELEASE_OFF_KPH = 80.0                        # above this, with no raw cap, the cap ends
CURVE_SEEN_S = 8.0                                  # lane count: "in a curve" this long after the last raw cap


def _interp(x: float, xp: list, fp: list) -> float:
  """Clamped 1-D linear interpolation for a single scalar (no numpy dep)."""
  if x <= xp[0]:
    return fp[0]
  if x >= xp[-1]:
    return fp[-1]
  for i in range(1, len(xp)):
    if x < xp[i]:
      t = (x - xp[i - 1]) / (xp[i] - xp[i - 1])
      return fp[i - 1] + t * (fp[i] - fp[i - 1])
  return fp[-1]


def curve_target_ay(kappa: float, max_lat_accel: float) -> float:
  """Target lateral accel (m/s2) at curvature kappa: a little higher on tighter curves, derated on hairpins."""
  target = _interp(kappa, CURVE_TIGHT_KAPPA,
                   [max_lat_accel, min(max_lat_accel + CURVE_TIGHT_BONUS, CURVE_LAT_ACCEL_MAX)])
  return target * _interp(kappa, [0.02, 0.035], [1.0, TIGHT_CURVE_FACTOR])


def curvature_speed_cap(model_msg, max_lat_accel: float = CURVE_LAT_ACCEL_DEFAULT,
                        kappa_meas: float | None = None, v_ego: float = 0.0) -> int:
  """Cap speed based on predicted path curvature within reliable vision.

  Looks at the model's predicted yaw rate and velocity over a horizon
  bounded by:
    - time:     T_IDXS index 30 (≈ 8.8 s, model's prediction limit)
    - distance: model's confidence boundary (yStd-based, capped at 100 m)
  Whichever bound is tighter wins. Beyond the confidence boundary the
  model extrapolates 'straight ahead' and predictions are noise.

  Distance-aware approach (route 3d0): rather than mapping the single max κ
  to a comfort speed, it makes a per-point pass over the confidence-gated
  path. For each point whose raw curvature passes CURVE_GATE_KAPPA it takes the
  compensated curvature κc_i = κ_i · gain(T_IDXS[i]), the curve speed there —
  v_curve_i = sqrt(curve_target_ay(κc_i) / κc_i) — and the speed allowed NOW so
  a COMFORT_BRAKE deceleration that starts CURVE_DELAY_S from now still bleeds
  down to it by the time the curve is reached:
  v_now_i = sqrt(v_curve_i² + 2·COMFORT_BRAKE·max(d_i − CURVE_DELAY_S·v_ego, 0)),
  d_i = position.x[i]. The binding cap is the minimum v_now over points, so a
  near mild curve and a far sharp curve compete on equal (achievable-profile)
  footing, and the cap tightens as a curve nears.

  `max_lat_accel` (m/s²) comes from the MapdCurveTargetLatAccel param (a
  vision-curve param; the name is legacy), default 1.8, clamped [1.0, 3.0].
  `v_ego` (m/s) is carState.vEgo; not finite or negative counts as 0.
  Non-finite model points and a non-finite kappa_meas are skipped.

  The return value is the RAW ramp value (rounded to 1 km/h, floored at
  30 km/h) — it is NOT snapped to a standard speed. Snapping the enforcement
  value quantized the smooth distance ramp away in the gaps between standard
  speeds (e.g. a real, tightening 92 km/h constraint snapped to 100 — which
  reads as "no constraint yet" — and then cliffed straight to 80 once the
  curve was almost on top of the car, instead of gently tightening 92 → 80).
  Callers that need a display-clean value must call snap_to_standard_speed()
  themselves at the point where the value is shown/published — see
  SpeedLimitMiddleware.update().

  `kappa_meas` (route 3d0 seg 60 apex fix): the driver's OWN measured
  curvature, |yaw_rate|/max(v_ego, 0.1) from the same deviceMotion signal the
  reactive cap already consumes, passed in only when that reading is fresh
  and valid. When given and above CURVE_GATE it is folded in as a virtual
  d=0 path point (no braking-headroom term — the apex itself is the most
  confident path point there is) using the SAME target and floor as every
  other point, never compensated (it is a measurement), and only ever tightens
  the result (min semantics).

  Returns speed cap in km/h, or 0 if no meaningful constraint (including when
  the raw, unsnapped value is >= 100 km/h — the curve is far/mild enough that
  no slowdown is needed yet).
  """
  if not hasattr(model_msg, 'orientationRate') or not hasattr(model_msg, 'velocity'):
    return 0

  try:
    yaw_rates = list(model_msg.orientationRate.z)
    velocities = list(model_msg.velocity.x)
    positions_x = list(model_msg.position.x)
    yStd = list(model_msg.position.yStd)
  except Exception:
    return 0

  if len(yaw_rates) < 10 or len(velocities) < 10 or len(positions_x) < 10:
    return 0

  # Confidence-based vision distance, capped at 100 m
  CONFIDENCE_THRESHOLD = 0.6
  MAX_VISION = 100.0
  conf_dist = MAX_VISION
  for i in range(min(len(positions_x), len(yStd)) - 1, -1, -1):
    conf = 1.0 / (1.0 + yStd[i])
    if conf > CONFIDENCE_THRESHOLD:
      conf_dist = min(MAX_VISION, positions_x[i])
      break

  CURVE_GATE = CURVE_GATE_KAPPA  # negligible curvature (~330 m radius)

  # T_IDXS = 10 * (i/32)^2:  i=10 → 1.0s   i=22 → 4.7s   i=30 → 8.8s
  # Per-point pass within both time AND distance bounds. d_i is position.x[i]
  # (forward distance along the path — adequate at ≤100 m, see note below).
  delay_m = CURVE_DELAY_S * v_ego if math.isfinite(v_ego) and v_ego > 0.0 else 0.0
  cap_ms = None
  for i in range(5, min(31, len(yaw_rates), len(positions_x), len(velocities))):
    d_i = positions_x[i]
    if d_i > conf_dist:
      break  # past confident vision — extrapolation noise
    if not (math.isfinite(d_i) and math.isfinite(velocities[i]) and math.isfinite(yaw_rates[i])):
      continue
    v = max(velocities[i], 5.0)  # floor at 5 m/s to avoid division issues
    kappa = abs(yaw_rates[i]) / v
    if kappa < CURVE_GATE:
      continue  # effectively straight; the gate is on the raw curvature
    kappa_c = kappa * _interp(10.0 * (i / 32.0) ** 2, CURVE_COMP_T, CURVE_COMP_GAIN)
    v_curve = math.sqrt(curve_target_ay(kappa_c, max_lat_accel) / kappa_c)
    # Speed allowed now so COMFORT_BRAKE, starting after the car's delay, still makes the curve at d_i.
    v_now = math.sqrt(v_curve * v_curve + 2.0 * COMFORT_BRAKE * max(d_i - delay_m, 0.0))
    cap_ms = v_now if cap_ms is None else min(cap_ms, v_now)

  # 2026-07-28 (route 3d0 seg 60 apex fix): the sharpest path point the model
  # sees always sits at d>0, so the distance term (2·COMFORT_BRAKE·d_i) keeps
  # inflating v_now above the derated target — the car never actually reaches
  # the intended derated speed until the apex is basically behind the
  # confidence horizon (seg 60: distance term held the cap ~4 km/h above the
  # derated apex target — delivered ~31, intended ~27). The apex itself is
  # the most confident path point there is: measured curvature delivers the
  # derated target exactly where the model's cutting makes margin matter.
  # Division of labor stays clean — this is still the vision/curve cap
  # (target-a_y-based, floored 30); the reactive cap (2.5 m/s² threshold)
  # remains the separate excursion backstop.
  if kappa_meas is not None and math.isfinite(kappa_meas) and kappa_meas > CURVE_GATE:
    v_virtual = math.sqrt(curve_target_ay(kappa_meas, max_lat_accel) / kappa_meas)  # d=0, uncompensated
    cap_ms = v_virtual if cap_ms is None else min(cap_ms, v_virtual)

  if cap_ms is None:  # no meaningfully-curved point and no virtual apex point
    return 0

  safe_speed_kph = cap_ms * 3.6

  if safe_speed_kph >= 100:
    return 0  # curve far/mild enough that no slowdown is needed yet — RAW check

  # Enforcement floor: no real road curve constraint is below the lowest
  # standard speed (30). This used to be provided incidentally by
  # snap_to_standard_speed (30 is the nearest standard for anything below
  # 35) — now that the return value is unsnapped, clamp explicitly.
  CURVE_CAP_FLOOR_KPH = 30
  return max(CURVE_CAP_FLOOR_KPH, round(safe_speed_kph))


def vision_speed_cap(model_msg) -> int:
  """Cap speed when vision confidently sees a narrow road (≤2 lanes).

  When both inner lane lines are detected with high confidence (>0.6),
  the vision model has a clear view of the road. If only ≤2 lanes are
  visible, the road is likely a link/ramp — cap speed accordingly:
    1 lane  → 30 km/h
    2 lanes → 40 km/h (2 × 20)
  Returns 0 if no cap applies (low confidence or wide road).
  """
  if not hasattr(model_msg, 'laneLineProbs') or len(model_msg.laneLineProbs) < 4:
    return 0

  probs = model_msg.laneLineProbs
  # Inner pair = indices 1, 2 (left and right of ego lane)
  inner_confident = sum(1 for i in (1, 2) if probs[i] > 0.6)
  if inner_confident == 0:
    return 0  # not confident enough

  # Count visible lines: inner pair at 0.3, outer pair (indices 0, 3) at 0.5.
  # The higher outer threshold prevents faint echoes of an adjacent main road
  # from counting as a visible lane when entering a link/ramp.
  visible_lines = sum(1 for i, p in enumerate(probs)
                      if p > (0.5 if i in (0, 3) else 0.3))

  if inner_confident >= 2 and visible_lines <= 2:
    return 40  # 2 lanes — link/ramp
  elif inner_confident >= 1 and visible_lines <= 1:
    return 30  # 1 lane — single-lane ramp
  return 0


def infer_speed_from_road_type(highway_type: str, lane_count: int, road_context: str,
                               osm_type: str = '') -> int:
  """Look up fallback speed from road context + highway type + lane count.

  For narrow roads (≤2 lanes), vision cannot distinguish a through road from
  a link/ramp, so road-type tables are not used — speed is derived directly
  from lane count: 2 lanes → 40 km/h, 1 lane → 30 km/h.

  For wider roads (≥3 lanes), the lane count infers a road class; the
  higher-ranked class wins when OSM's highway_type is weak.

  osm_type is the OSM highway=* classification from offline_hw tiles ('' if
  unavailable). Unlike OSM maxspeed (sparse/stale in China), the highway
  classification is structural and reliably mapped, so when present it is
  trusted over the vision-inferred class votes. Vision keeps two safety nets:
  the narrow-road shortcut above, and the ≤2-lane vision cap in update().
  """
  # Narrow roads: use lane count directly, skip table lookup
  if lane_count <= 1:
    return 30
  if lane_count == 2:
    return 40

  # Secondary and below are almost never nonurban high-speed roads (especially
  # in China). Override the tile reader's roadContext to urban when highway
  # type is low.
  URBAN_ONLY_TYPES = {'secondary', 'tertiary', 'residential', 'unclassified', 'living_street', 'service'}
  osm_demotes_context = osm_type in URBAN_ONLY_TYPES and highway_type not in ('motorway', 'trunk')
  if road_context == 'freeway' and (highway_type in URBAN_ONLY_TYPES or osm_demotes_context):
    road_context = 'city'

  if road_context == 'freeway':
    table = SPEED_TABLE_NONURBAN
  else:
    table = SPEED_TABLE_URBAN

  # Infer road class from lane count.
  # Motorway requires freeway context — a 4-lane urban arterial (e.g. 中环路) is trunk, not motorway.
  # Only freeways (expressways with controlled access) can be motorway-grade.
  if lane_count >= 4:
    lane_class = 'motorway' if road_context == 'freeway' else 'trunk'
  elif lane_count >= 3:
    lane_class = 'trunk' if road_context == 'freeway' else 'primary'
  else:
    lane_class = ''

  # When highway type comes from a known G/S expressway ref, trust it directly —
  # don't let lane count promote beyond the ref classification.
  # For inferred/lower types (secondary, primary, etc.), voting still applies.
  EXPRESSWAY_REFS = {'motorway', 'trunk'}
  if highway_type in EXPRESSWAY_REFS:
    effective_type = highway_type
  elif osm_type:
    # Trusted OSM classification. 'motorway' without a G/S ref is an urban
    # elevated expressway (中环路-style) — trunk-grade (80), not 100/120.
    effective_type = 'trunk' if osm_type == 'motorway' else osm_type
  else:
    rank = {'motorway': 4, 'trunk': 3, 'primary': 2, 'secondary': 1, 'tertiary': 0, 'residential': -1}
    hw_rank = rank.get(highway_type, -2)
    lane_rank = rank.get(lane_class, -2)
    voters = [(hw_rank, highway_type), (lane_rank, lane_class)]   # highest rank wins
    _, effective_type = max(voters, key=lambda v: v[0])

  entry = table.get(effective_type)
  if entry:
    return entry['multi']  # lane_count >= 3, always multi-lane

  return DEFAULT_FALLBACK_SPEED


# --- Lane-count-first speed-limit inference (2026-07-28, route 3d0) ----------
# Route 3d0 segs 41–49 (elevated ring road, official 80): the OSM road_id flipped
# 37 times in 8 min among stacked ways — trunk 80 / primary 60 / residential 50
# / trunk_link 40, surface streets 0.2–13 m beneath the elevated way in 2D — while
# the vision lane count sat rock-stable at 4. The offline tiles carry no
# layer/bridge/altitude to disambiguate the stack, so OSM road-type inference is
# pure noise on stacked/elevated geometry. Redesign: the vision lane count drives
# the limit on ordinary roads; OSM is trusted ONLY for G/S expressways, where the
# EXISTING promote mechanism (wayRef class x lane count via
# infer_speed_from_road_type — G+≥3 lanes → 120, S+≥3 lanes → 100) is preserved
# verbatim and made sticky for GS_STICKY_S to ride out momentary flips to a
# stacked non-G/S way (the 100→80 transient).
GS_STICKY_S = 30.0          # absolute ceiling on the sticky expressway hold
GS_RELEASE_CONT_S = 10.0    # release once non-G/S matches have been CONTINUOUS
                            # this long — a genuine exit connector accumulates it
                            # in one run; an alternating stacked flicker keeps
                            # resetting it (stickiness preserved). Bounds a stale
                            # 100/120 hold well under the 30 s ceiling (a wide
                            # gentle exit must not defeat safety caps for 30 s).
GS_RELEASE_MARGIN_M = 8.0   # release when the matched non-G/S way is this much
                            # CLOSER than the held G/S way — the car is decisively
                            # ON another road. An absolute distance gate on the
                            # held way does NOT work: fresh 3de seg 19 tile
                            # measurement shows the held S1 polyline only 13.5 m
                            # away at ramp entry (diverging 0.84 m/s, never past
                            # 21 m in the segment), so a 25 m gate would fire
                            # later than the 10 s timer. The generic
                            # discriminator is instead the MARGIN between the
                            # matched way and the held way: on a genuine exit the
                            # car sits on the ramp (matched ≈ 0.6 m) while the
                            # held expressway recedes (margin ≈ 13 m); a stacked
                            # mis-match matches a way essentially co-located with
                            # the held one (margin 0.2-5 m, 3d0 forensics). Held
                            # way ABSENT from candidates ⇒ margin +inf.
GS_RELEASE_MARGIN_S = 5.0   # seconds the margin must hold CONTINUOUSLY before
                            # releasing — one divergent query could be a single
                            # mis-query; a sustained run is the car committed to
                            # the other road. Time-based since 2026-08-18 (was
                            # GS_RELEASE_MARGIN_QUERIES=2 consecutive queries):
                            # at the old 5 s cadence 2 consecutive queries span
                            # exactly 5.0 s, so this value preserves the
                            # field-validated 3de seg-19 behaviour bit-for-bit
                            # while making the window independent of the query
                            # cadence (now 1 Hz — a count would have shrunk the
                            # evidence window 5x). Still bounded well under the
                            # 10 s absence timer and 30 s ceiling.
GS_LANE_DROP_S = 1.5        # release path 2 (route 3de user addition): while the
                            # held G/S ref has stopped matching (ref-empty absence
                            # run active), a RAW lane count (infer_lane_count) that
                            # holds ≤2 continuously this long is the second,
                            # independent exit signal — two signals agreeing = an
                            # unambiguous exit onto a narrow ramp, needing NO OSM
                            # candidate-distance data. Deliberately HALF the
                            # general 3 s narrow confirmation (NARROW_CONFIRM_S):
                            # that 3 s must reject noise from vision ALONE; here
                            # the ref-empty corroboration is a second independent
                            # signal, so a shorter window is justified. NOTE: on
                            # 3de seg 19 this path would NOT have fired — the
                            # edge-aware lane count read ≥3 on that wide ramp for
                            # ~15 s; the margin rule (path 1) covers that geometry.
                            # This path covers genuinely-narrow exits and is robust
                            # when candidate distances are unavailable.
LANE_COUNT_LIMIT_3 = 60     # 3 confident lanes → 60 km/h
LANE_COUNT_LIMIT_4 = 80     # ≥4 confident lanes → 80 km/h

# CN ramp-sign guard (2026-08-10). The OSM audit found 40 km/h ramp signs
# map-matched onto 高速/高架 mainlines; no safety cap catches a wrong-and-low
# tag on a straight road. No real G/S expressway is posted below this.
GS_OSM_MIN_KPH = 60
OSM_SPEED_FRESH_S = 10.0    # gate freshness: reject a held OSM maxspeed older
                            # than this. ABSOLUTE seconds since 2026-08-18 (was
                            # 2.0 * _osm_query_interval): when the query cadence
                            # moved 5 s → 1 s, the derived form would have
                            # silently shrunk the shipped 10 s gap tolerance to
                            # 2 s — one background tile parse (~1.7 s measured on
                            # a dense Shanghai tile) or GPS glitch would flick
                            # the gate to 'stale' and the indicator to VISION.
                            # The tolerance is about the WORLD (tile loads, GPS
                            # dropouts), not about the query rhythm.

# Noise-tolerant narrow-band (≤2 lane) confirmation (route 3d3 seg 16 / 3d1 seg 29).
# A single directional debounce timer resets on ANY raw-count change, so on a
# genuine 2-lane ramp with brief 3↔4 occlusion spikes the demotion window keeps
# restarting and lane_count_stable never commits to 2 (seg 16: raw ≤2 for 24 s
# continuous, never committed). Instead we integrate a LEAKY "time-in-narrow"
# accumulator: it ADDS dt while raw ≤2 and bleeds back at NARROW_DECAY·dt while
# raw ≥3 (asymmetric — narrow evidence sticks longer than a spike erases it),
# clamped to [0, cap]. Reaching NARROW_CONFIRM_S commits lane_count_stable to the
# sustained narrow value. A genuine ramp (raw ≤2 for seconds, occasional
# single-frame occlusion blip) climbs to the threshold in ~3-4 s; a sub-3 s
# transient dip (occlusion reads cluster at ~0.1 s, 95% of all ≤2 reads) never
# reaches it and is rejected. 3 s cleanly separates the two classes (genuine
# ramps run ≥4 s). Only the DEMOTION-into-narrow path uses this; promotion back
# to ≥3 lanes and 3↔4 transitions keep the existing directional debounce.
NARROW_CONFIRM_S = 3.0      # sustained (leaky) time-in-narrow before committing ≤2
NARROW_ACCUM_CAP = 3.0      # accumulator clamp (== confirm threshold; no banking)
NARROW_DECAY = 0.5          # bleed fraction of dt while raw ≥3 (occlusion spike)

# China expressway ref grammar (国家高速 / 省级高速 numbering system):
#   [GS]\d{1,2}  national/provincial expressway TRUNKS — G2, G15, S1, S20
#   [GS]\d{4}    regional ring / spur expressways      — G1501 (Shenyang ring)
#   [GS]\d{3}    ordinary guodao/shengdao SURFACE highways — G312, S203 — these
#                are NOT controlled-access expressways (official ~80 km/h) and
#                MUST route through lane-count mode, not the OSM promote. The
#                3-digit exclusion is the whole point: it keeps the noisy OSM
#                road-type path away from ordinary national/provincial roads.
_GS_EXPRESSWAY_RE = re.compile(r'^[GS](\d{1,2}|\d{4})$')


def is_gs_expressway_ref(way_ref: str) -> bool:
  """True iff way_ref is a controlled-access G/S expressway ref (see grammar).

  1–2 digit and 4-digit G/S refs are expressways; a 3-digit ref is an ordinary
  guodao/shengdao surface highway and is deliberately excluded.

  OSM joins concurrent designations sharing one carriageway with ';', e.g.
  'G1503;S20' (ring expressway also signed as a spur) or 'G312;S20' (an
  ordinary guodao concurrent with the S20 expressway). The ref is split on
  ';' (each part stripped of surrounding whitespace) and matched against the
  same grammar; ANY part matching wins. A carriageway is unambiguously an
  expressway if even one of its concurrent designations is one — the 3-digit
  exclusion still applies per-part, so a bare 'G312' (no expressway part)
  stays False while 'G312;S20' is True.
  """
  return any(_GS_EXPRESSWAY_RE.match(part.strip()) for part in way_ref.split(';'))


def lane_count_limit(lane_count: int) -> int:
  """Speed limit from the confident vision lane count (non-expressway roads).

  ≤2 lanes: vision can't tell a through road from a link/ramp, so the speed is
  the EXISTING narrow-road sub-table, UNCHANGED — delegated verbatim to
  infer_speed_from_road_type's lane-count shortcut (2 → 40, 1 → 30). 3 → 60,
  ≥4 → 80. See the GS_* block above for the route-3d0 rationale.
  """
  if lane_count <= 2:
    return infer_speed_from_road_type('', lane_count, 'city')
  if lane_count == 3:
    return LANE_COUNT_LIMIT_3
  return LANE_COUNT_LIMIT_4


class SpeedLimitMiddleware:
  def __init__(self):
    # deviceMotion (2026-07-28): lightest single, vehicle-agnostic source of a
    # measured lateral accel — forward speed (velocityDevice.x) and yaw rate
    # (angularVelocityDevice.z) both come from the localizer, no car sensor or
    # steering ratio involved. a_y_meas = v · yaw_rate.
    # Stock services only. OSM road data comes from the local tile reader
    # below, never from a cereal service.
    # carState (vCruise: the driver's set speed, for manual mode) and deviceState
    # (startedMonoTime: the onroad session id for the persistent mode) are stock
    # services too.
    self.sm = messaging.SubMaster(['modelV2', 'gpsLocationExternal', 'deviceMotion',
                                   'carState', 'deviceState'])
    from openpilot.selfdrive.plugins.plugin_bus import PluginPub
    self._sl_pub = PluginPub('speedLimitState')

    # OSM tile reader — speedlimitd's sole OSM source; reads the offline tiles
    # directly.
    _pkg_dir = os.path.dirname(os.path.abspath(__file__))
    if _pkg_dir not in __import__('sys').path:
      __import__('sys').path.insert(0, _pkg_dir)
    from osm_query import OsmTileReader
    self._osm = OsmTileReader()
    self._osm_query_interval = 1.0  # seconds between tile queries (1 Hz;
                                    # 5.0 until 2026-08-18 — at 100 km/h that
                                    # sampled the road every ~150 m, now ~30 m.
                                    # Warm query measured 24.6 ms on the C3's
                                    # densest Shanghai tile (12,349 ways), so
                                    # 1 Hz costs ~2.5% of one core.
    self._osm_last_query_t = 0.0

    self.country_bboxes = load_country_bboxes()
    self.country_detected = False

    # State
    self.last_highway_type: str = ''
    self.last_road_name: str = ''
    self.last_road_id: str = ''        # roadName or wayRef — stable road identity
    self.last_road_context: str = 'unknown'
    self.last_way_ref: str = ''
    self.last_osm_hwtype: str = ''     # OSM highway=* class from offline_hw tiles
    # G/S expressway stickiness (2026-07-28, route 3d0): once a G/S match is
    # seen, hold expressway classification (and its promote-derived limit) for
    # GS_STICKY_S even if the instantaneous match flips to a stacked non-G/S way.
    self._gs_last_seen_t: float = 0.0  # monotonic time of last G/S match
    self._gs_limit_kph: int = 0        # promote-derived limit held during stickiness
    self._gs_absent_since: float | None = None  # start of the current continuous
                                                 # non-G/S run (None ⇒ last match
                                                 # was G/S)
    # Distance-guarded fast release (route 3de seg 19). Held-way identity + the
    # two independent divergence signals that let the sticky hold drop before
    # the 10 s absence timer when the car has clearly left the expressway.
    self._gs_held_ref: str = ''         # ref of the currently-held G/S way
                                        # ('' ⇒ none, or a ref-less motorway hold
                                        # with no trackable identity)
    self._gs_force_release: bool = False  # margin-rule (path 1) divergence latch;
                                          # sticky until a genuine G/S re-match
    self._gs_margin_since: float | None = None  # monotonic t of the FIRST query
                                        # of the current continuous divergent-
                                        # margin run (None ⇒ no run active)
    self._gs_lane_drop_since: float | None = None  # start of the continuous RAW
                                                    # ≤2 lane run (path 2); None ⇒
                                                    # last raw read was ≥3
    self.inference_mode: str = 'lane_count'  # 'gs_osm' | 'lane_count'
    self.lane_count: int = 1
    self.lane_count_stable: int = 1
    self.lane_count_stable_since: float = 0.0
    # Leaky narrow-band (≤2) confirmation state (see NARROW_* constants).
    self._narrow_accum: float = 0.0       # net time-in-narrow, seconds, [0, cap]
    # Fix I1 threshold-hold wide-commit window state (2026-08-05). A window is
    # open whenever raw ≥3 has held continuously; it tracks the MINIMUM raw seen
    # so far. Any raw ≤2 frame closes it. See the modelV2 lane block below.
    self._wide_win_open: bool = False     # True while raw has stayed ≥3
    self._wide_win_start: float = 0.0     # window open time (up-hold clock start)
    self._wide_win_min: int = 9           # minimum raw seen during the open window
    self._lane_last_t: float = 0.0        # last modelV2 tick time, for the accumulator dt
    self.lane_conf: float = 0.0           # smoothed lane line confidence (0.0–1.0)
    self.vision_cap: int = 0
    self.vision_cap_stable: int = 0
    self.vision_cap_stable_since: float = 0.0
    self.curvature_cap: float = 0  # RAW enforcement value (unsnapped, see curvature_speed_cap);
                                    # snapped to a standard speed only where displayed/published
    self._curvature_cap_hold_until: float = 0.0  # monotonic time to hold current cap
    self._curvature_cap_last_t: float = 0.0  # last cap update, for the release ramp's dt
    self._curve_seen_until: float = 0.0  # lane count's own curve flag, independent of the held cap

    # Lateral-accel params (2026-07-28 layer contract). Read at startup and
    # refreshed periodically so a UI change takes effect without a restart.
    self.curve_target_lat_accel: float = CURVE_LAT_ACCEL_DEFAULT
    self.react_lat_accel_threshold: float = REACT_LAT_ACCEL_DEFAULT
    # Driving-panel toggle "Curve Speed (speedlimitd)" (openpilot 1.0): ON (default) = the vision
    # curve cap and the reactive a_y cap below are active and planner_hook neutralises upstream's
    # CurveSpeed; OFF = both caps are off and upstream's CurveSpeed is the only curve slow-down.
    self.curve_speed_enabled: bool = True

    # OSM Data Integration (2026-08-07 spec): use OSM maxspeed as base
    # inference. Param resolved to a region default on first GPS fix
    # (cn → OFF, elsewhere → ON), user-controlled thereafter.
    self.osm_integration_enabled: bool = False
    self._osm_default_resolved: bool = False
    # GPS-detected country code. '' means one of TWO things — distinguish them
    # with self.country_detected, never by testing this field's truthiness:
    #   country_detected False → no valid fix yet, country genuinely unknown.
    #   country_detected True  → a fix landed and matched no bounding box.
    #     Only au/cn/de ship a speed table, so this is the permanent steady
    #     state everywhere else (US, UK, FR, JP, CA...) — resolved, and
    #     definitively not China.
    # The OSM gate is strict-CN only in the first case (fail safe before the
    # fix lands); see _osm_gate.
    self.country: str = ''
    self.last_osm_speed_kph: float = 0.0   # 0 = no usable OSM maxspeed held
    self.last_osm_speed_t: float = 0.0     # monotonic time it was stored
    # Mirrors last_way_ref but follows last_osm_speed_kph's HOLD semantics
    # (held across a no-match query, not cleared) rather than last_way_ref's
    # prompt-clear semantics. _osm_gate needs its two inputs — this and
    # last_osm_speed_kph — to age together on the same 10 s TTL; the G/S
    # release machinery (gs_mode, _eval_gs_margin_release) needs the raw
    # last_way_ref to clear immediately on a no-match query so a tile gap
    # doesn't stall the 30 s sticky ceiling, the absence timer, the lane-drop
    # path or the margin rule. Two fields, two consumers, no shared state.
    self._osm_gate_ref: str = ''
    self._osm_tiles_missing: bool = False
    self._osm_tiles_written: bool = False  # first status write flushes stale param

    self._params_last_read_t: float = 0.0
    self._read_params()

    # Reactive measured-a_y cap state (2026-07-28). A_y ownership is
    # longitudinal: proactive vision capping (curvature_speed_cap) can't see
    # late-appearing curves or plant amplification (route seg-15 measured
    # 3.6 m/s² where vision had capped nothing), and the BMW lateral controller
    # no longer ISO-cancels in curves — so the ISO 3.0 m/s² defense lives HERE
    # now, as a reactive backstop on the *measured* lateral accel.
    self._ay_filt: float = 0.0            # low-pass |a_y_meas| (m/s²)
    self._react_cap_ms: float = 0.0       # engaged reactive cap (m/s), 0 = off
    self._react_over_since: float | None = None   # |a_y| first exceeded threshold
    self._react_quiet_since: float | None = None  # |a_y| first went quiet
    self._react_last_t: float = 0.0       # monotonic time of last reactive tick
    self._react_motion_last_t: float = 0.0  # monotonic time deviceMotion last updated

    # The published limit. Transitions are NOT shaped here — planner_hook ramps
    # the enforced ceiling. This is the sign value: what the road says, now.
    self._displayed_speed_limit: int = 0

    # GPS state
    self._gps_lat: float = 0.0
    self._gps_lon: float = 0.0
    self._gps_valid: bool = False
    self._gps_bearing: float = math.nan
    self._gps_t: float = -1e9            # monotonic time of the last valid fix

    # The ramp rules, the map context of the last fix queried, and the distance travelled
    self._exit = ExitSlow()
    self._ramp = OnRamp()
    self._exit_ramps: list = []
    self._exit_way = None                # (highway class, name or ref, distance_m)
    self._exit_fix_t: float = -1e9       # time of the fix the context belongs to
    self._exit_sample: int = 0           # number of context queries
    self._exit_pos_m: float = 0.0
    self._exit_v: float = 0.0            # last finite speed (m/s)
    self._exit_t = None                  # last tick
    self._car_state_t: float = -1e9

    # Mode state: confirmed == speedlimitd mode, not confirmed == manual. Starts
    # in speedlimitd each onroad session, outside China in manual; a daemon restart
    # mid-session restores the mode from SessionMode (below).
    self.confirmed: bool = True
    self._mode_chosen: bool = False             # the driver changed the mode in this session
    self._start_country_done: bool = False      # the first fix has been applied to the start mode
    self._confirm_debounce_until: float = 0.0   # one 1 s debounce shared by every mode change
    self._max_seq: int = 0                      # +1 per mode change (acks for the card hook)
    self._set_kph: float = 0.0                  # carState.vCruise: the driver's set speed
    self._v_ego: float = 0.0                    # carState.vEgo (m/s), 0 until seen
    self._session_path: str = SESSION_MODE_PATH
    self._session_id = None                     # deviceState.startedMonoTime once known
    self._session_resolved: bool = False
    self._first_update_t = None
    self._vision_hold = VisionHold(VISION_HOLD_S, NAME_GUARD_S)
    self._rhd = False                           # IsRhdDetected (driver seat on the right): the exit side is the LEFT then
    self._rhd_t = -1e9
    self._guard_release = ''                    # why the same-name guard last let a drop through (telemetry)
    self._guard_release_t = -1e9

    # Plugin bus: receive toggle commands from carstate/UI
    # Messages buffered before _cmd_init_t are stale (from a previous session)
    try:
      from openpilot.selfdrive.plugins.plugin_bus import PluginSub
      # speedlimit_cmd_car: toggle_confirm (BMW RESUME).
      # speedlimit_mode_cmd_car / _ui: set_mode (card hook, MAX-box tap). One
      # publisher process per topic, so each sender has its own.
      self._cmd_sub = PluginSub(['speedlimit_cmd_car', 'speedlimit_mode_cmd_car', 'speedlimit_mode_cmd_ui'])
      self._cmd_init_t = time.monotonic()
    except ImportError:
      self._cmd_sub = None

    # YOLO detection state (placeholder for future integration)
    self.yolo_speed: int = 0
    self.yolo_last_seen: float = 0.0
    self.yolo_timeout: float = 120.0  # seconds before YOLO detection expires

  def _read_params(self):
    """Refresh lateral-accel params from the persisted plugin store.

    Uses the persisted plugin param store (config.read_plugin_param, env-
    overridable). Values are interpreted as raw m/s² per the README contract.
    Import is lazy + guarded so a missing config module just keeps the current
    (default) values rather than crashing the daemon.
    """
    try:
      from config import read_plugin_param
    except Exception:
      return
    self.curve_target_lat_accel = _parse_lat_accel(
      read_plugin_param('speedlimitd', 'MapdCurveTargetLatAccel', ''),
      CURVE_LAT_ACCEL_DEFAULT, CURVE_LAT_ACCEL_MIN, CURVE_LAT_ACCEL_MAX)
    self.react_lat_accel_threshold = _parse_lat_accel(
      read_plugin_param('speedlimitd', 'MapdReactLatAccel', ''),
      REACT_LAT_ACCEL_DEFAULT, REACT_LAT_ACCEL_MIN, REACT_LAT_ACCEL_MAX,
      zero_disables=True)
    self.osm_integration_enabled = read_plugin_param(
      'speedlimitd', 'OsmDataIntegration', '') == '1'
    # Only an explicit '0' turns the curve caps off: unset / unreadable keeps today's behaviour.
    self.curve_speed_enabled = read_plugin_param(
      'speedlimitd', CURVE_SPEED_PARAM, '') != '0'

  def _read_rhd_param(self):
    """The stock IsRhdDetected param (set by driver monitoring): True / False, or None when it cannot be read."""
    try:
      from openpilot.common.params import Params
      v = Params().get_bool('IsRhdDetected')
      return v if isinstance(v, bool) else None
    except Exception:
      return None

  def _exit_blinker_is_left(self, now: float) -> bool:
    """Exits / ramps are on the driver's side of the road's outside: right in LHD traffic, left in RHD. The seat
    follows IsRhdDetected, read at start and then every RHD_REFRESH_S (driver monitoring can set it later in the
    drive); a missing param means LHD."""
    if now - self._rhd_t >= RHD_REFRESH_S:
      self._rhd_t = now
      self._rhd = self._read_rhd_param() is True
    return self._rhd

  def _query_exit_context(self):
    """Ramps ahead and the way under the car, once per new fix; nothing known on any error."""
    if self.country != EXIT_COUNTRY or self._gps_t == self._exit_fix_t:
      return
    self._exit_fix_t = self._gps_t
    self._exit_sample += 1
    try:
      self._exit_ramps, self._exit_way = self._osm.exit_context(self._gps_lat, self._gps_lon, self._gps_bearing)
    except Exception:
      self._exit_ramps, self._exit_way = [], None

  def _update_exit(self, now: float, exit_side: bool, other_side: bool, gas: bool, road_limit: int) -> tuple[int, float, bool]:
    """(exit MAX in km/h, descent rate, on a ramp) of this tick; (0, gentle, False) wherever the rules do not apply."""
    dt = min(max(now - self._exit_t, 0.0), MAX_GAP_S) if self._exit_t is not None else 0.0
    self._exit_t = now
    if math.isfinite(self._v_ego):
      self._exit_v = self._v_ego
    self._exit_pos_m += self._exit_v * dt
    if self.country != EXIT_COUNTRY or self.mode != MODE_SPEEDLIMITD or now - self._car_state_t > EXIT_CAR_STATE_MAX_AGE_S:
      self._exit.reset()
      self._ramp.reset()
      return 0, DESCENT_GENTLE, False
    fresh = now - self._exit_fix_t <= EXIT_MAP_MAX_AGE_S
    way = self._exit_way
    way_class = way[0] if way else ''
    near = way is not None and way[2] <= ON_RAMP_M
    on_link = near and way_class.endswith('_link')
    on_ramp = on_link and (fresh or self._exit.phase == 2)      # an old match starts nothing, but does not end step 2
    exit_max, descent = self._exit.update(now, self._v_ego * 3.6, exit_side, other_side, self._exit_ramps if fresh else [],
                                          on_ramp, way, self._exit_sample, self.lane_count_stable, self._exit_pos_m,
                                          road_limit, gas, self.last_osm_hwtype == 'motorway')
    step2 = self._exit.phase == 2
    fast_ramp = near and way_class in RAMP_CLASSES and (fresh or step2)
    return exit_max, descent, self._ramp.update(now, fast_ramp, way_class, fresh, self._exit_sample, step2)

  def _resolve_osm_default(self, country: str) -> bool:
    """One-time region default for OsmDataIntegration (first GPS fix).

    China → OFF (OSM maxspeed unreliable there); anywhere else → ON.
    Never overwrites an existing param file (user-controlled once it exists).
    Returns True when resolved (file exists or write succeeded) so the caller
    can retry on the next fix after a transient write failure.
    """
    try:
      from config import plugin_data_dir, write_plugin_param
      if (plugin_data_dir('speedlimitd') / 'OsmDataIntegration').exists():
        return True
      default = '0' if country == 'cn' else '1'
      write_plugin_param('speedlimitd', 'OsmDataIntegration', default)
      self.osm_integration_enabled = default == '1'
      return True
    except Exception:
      return False

  def _osm_gate(self, now: float, gs_mode: bool) -> tuple[bool, str]:
    """Decide whether the posted OSM maxspeed may serve as the base inference.

    Returns (trusted, reason). reason is '' when trusted, otherwise the FIRST
    failing condition in the fixed order below, so telemetry is deterministic.

    Freshness is OSM_SPEED_FRESH_S (10 s): a few missed/None queries keep the
    limit, a sustained loss falls back to vision inference. 30 km/h floor
    rejects implausible tags (same floor as MIN_SPEED_LIMIT in update()).

    In China — and whenever the country is not yet RESOLVED, which must fail
    safe rather than fall through to the permissive path — the posted value is
    trusted only on a confirmed G/S expressway at >= GS_OSM_MIN_KPH. That
    excludes both audited map-matching failure modes: viaduct tags landing on
    the surface road beneath (no G/S ref) and ramp signs landing on the
    mainline (below the floor). Requiring gs_mode inherits every G/S release
    guard — the narrow-section release, the margin rule, gs_lane_drop and the
    continuous-absence timer — at no extra cost.

    The permissive branch keys on self.country_detected, NOT on self.country
    being truthy. self.country == '' conflates two distinct states and only
    one of them is "unknown":
      - country_detected False: no GPS fix yet. Genuinely unresolved, so a
        driver who happens to be in China must not get the open gate. Strict.
      - country_detected True with country '': a fix landed and matched no
        bounding box. Only au/cn/de ship a bbox, so this is the normal steady
        state for a US, UK, French, Japanese or Canadian driver. The cn bbox
        spans lat 18-54 / lon 73-135 and covers the whole country, so a fix
        that misses it proves the car is NOT in China — non-CN, permissive,
        exactly the pre-2026-08-10 behaviour. Testing self.country truthiness
        here would leave the strict CN grammar (^[GS]...) applied forever to
        every region without a speed table, where no way ref can ever match
        it: the gate would never open and the feature would be dead while its
        toggle still read ON.

    Reads _osm_gate_ref, NOT last_way_ref: the ref must age together with
    last_osm_speed_kph on the same TTL (see _osm_gate_ref's __init__
    comment), whereas last_way_ref clears immediately on a no-match query so
    the gs_mode release machinery above is unaffected by a tile gap.
    See docs/superpowers/specs/2026-08-10-osm-gs-maxspeed-design.md
    """
    if not self.osm_integration_enabled:
      return False, 'disabled'
    if self.last_osm_speed_kph < 30.0:
      return False, 'no_data'
    if now - self.last_osm_speed_t > OSM_SPEED_FRESH_S:
      return False, 'stale'
    if self.country_detected and self.country != 'cn':
      return True, ''                       # non-CN: unchanged, as shipped
    if not (gs_mode and is_gs_expressway_ref(self._osm_gate_ref)):
      return False, 'not_gs'
    if self.last_osm_speed_kph < GS_OSM_MIN_KPH:
      return False, 'low_value'
    return True, ''

  def _update_reactive_cap(self, a_y_meas, v_ego: float, threshold: float,
                           now: float, dt: float,
                           motion_updated: bool = True) -> float:
    """Reactive measured-a_y speed cap (2026-07-28 layer contract).

    Low-passes |a_y_meas| (~0.3 s). When it exceeds `threshold` continuously
    for REACT_ENGAGE_S (and v_ego is at least REACT_MIN_SPEED), engages a cap
    v_react = v_ego·sqrt(threshold/|a_y|) minus a 1 m/s hysteresis margin.
    While engaged the cap may only move DOWN or hold — it never chases a_y
    upward — and is floored at REACT_MIN_SPEED (below that the cap defers to
    the driver rather than ratcheting toward zero; see the constant comment).
    Release ramps the cap back up at REACT_RELEASE_RATE once
    |a_y| < threshold−REACT_QUIET_MARGIN for REACT_QUIET_S, or immediately if
    deviceMotion has gone stale (no update for REACT_MOTION_STALE_S) while
    engaged — a stalled localizer must not latch a cap indefinitely.
    `threshold <= 0` disables the feature entirely.

    State lives on self; returns the current cap (m/s, 0 = disengaged). Kept a
    pure function of its inputs so it is unit-testable without deviceMotion msgs;
    `motion_updated` defaults True so existing pure-function callers/tests
    are unaffected.
    """
    if motion_updated:
      self._react_motion_last_t = now

    if a_y_meas is not None and math.isfinite(a_y_meas):
      mag = abs(a_y_meas)
      alpha = dt / (REACT_TAU + dt) if dt > 0.0 else 1.0
      self._ay_filt += (mag - self._ay_filt) * alpha
    ay = self._ay_filt

    if threshold <= 0.0:  # disabled
      self._react_cap_ms = 0.0
      self._react_over_since = None
      self._react_quiet_since = None
      return 0.0

    # Engage debounce (over threshold) and release debounce (quiet).
    if ay > threshold:
      if self._react_over_since is None:
        self._react_over_since = now
    else:
      self._react_over_since = None
    if ay < threshold - REACT_QUIET_MARGIN:
      if self._react_quiet_since is None:
        self._react_quiet_since = now
    else:
      self._react_quiet_since = None

    # A deviceMotion that has stopped updating while a cap is latched must not be
    # allowed to hold that cap forever — force the release path immediately.
    stale = (self._react_cap_ms > 0.0
             and self._react_motion_last_t > 0.0
             and now - self._react_motion_last_t > REACT_MOTION_STALE_S)

    if self._react_cap_ms <= 0.0:
      # Not engaged — engage after sustained over-threshold, but never below
      # REACT_MIN_SPEED: at parking-lot speeds the driver, not this cap,
      # should be in charge.
      if (self._react_over_since is not None
          and now - self._react_over_since >= REACT_ENGAGE_S
          and ay > 0.0 and v_ego >= REACT_MIN_SPEED):
        v_react = v_ego * math.sqrt(threshold / ay) - REACT_HYST_MS
        self._react_cap_ms = max(v_react, REACT_MIN_SPEED)
    else:
      # Engaged.
      if stale or (self._react_quiet_since is not None
          and now - self._react_quiet_since >= REACT_QUIET_S):
        # Sustained quiet, or a stale localizer — ramp the cap back up,
        # disengage once it no longer constrains (reaches current speed).
        self._react_cap_ms += REACT_RELEASE_RATE * dt
        if self._react_cap_ms >= max(v_ego, 0.0):
          self._react_cap_ms = 0.0
      elif ay > 0.0 and v_ego > 0.0:
        # Still cornering (or not quiet long enough): monotonic-down / hold,
        # floored at REACT_MIN_SPEED while engaged.
        v_react = v_ego * math.sqrt(threshold / ay) - REACT_HYST_MS
        self._react_cap_ms = min(self._react_cap_ms, max(v_react, REACT_MIN_SPEED))
    return self._react_cap_ms

  def _ingest_osm_result(self, result: dict | None):
    """Update road identity state from an OSM tile query result.

    Accepts any matched way that carries identity or classification — refs
    (G2), names (白城路), or a bare highwayType (unnamed service roads).
    """
    prev_road_id = self.last_road_id
    if result and (result['wayRef'] or result['roadName'] or result.get('highwayType')):
      way_ref = result['wayRef']
      self.last_way_ref = way_ref
      self._osm_gate_ref = way_ref
      self.last_road_name = result['roadName']
      self.last_osm_hwtype = result.get('highwayType', '')

      # Road context
      if result['roadContext'] == 0:
        self.last_road_context = 'freeway'
      elif result['roadContext'] == 1:
        self.last_road_context = 'city'

      # Highway type from wayRef — ONLY true G/S expressways promote (same
      # grammar as the gs_mode gate, see is_gs_expressway_ref): G expressway →
      # motorway (120 km/h), S expressway → trunk (100 km/h). Ordinary 3-digit
      # guodao/shengdao (G312, S203) classify as '' so gs_mode never sees them.
      road_id = result['roadName'] or way_ref
      hw = ''
      if is_gs_expressway_ref(way_ref):
        hw = 'motorway' if way_ref[0] == 'G' else 'trunk'
      hw_rank = {'motorway': 4, 'trunk': 3}
      if road_id != self.last_road_id:
        self.last_road_id = road_id
        self.last_highway_type = hw
      elif hw_rank.get(hw, -1) > hw_rank.get(self.last_highway_type, -1):
        self.last_highway_type = hw

      # OSM maxspeed (m/s → km/h). Held across same-road sub-segments that
      # lack the tag (freshness gate expires it); cleared on a road change
      # to a way without maxspeed — the held value belongs to the old road.
      speed_ms = result.get('speedLimit', 0.0) or 0.0
      if speed_ms > 0.0:
        self.last_osm_speed_kph = speed_ms * 3.6
        self.last_osm_speed_t = time.monotonic()
      elif self.last_road_id != prev_road_id:
        self.last_osm_speed_kph = 0.0
    else:
      self.last_way_ref = ''
      self.last_road_name = ''
      self.last_osm_hwtype = ''
      # _osm_gate_ref is deliberately NOT cleared here (2026-08-10) — see its
      # __init__ comment. last_way_ref above IS cleared immediately, exactly
      # as before that date, so every gs_mode release path (sticky ceiling,
      # absence timer, lane-drop, margin rule) keeps behaving bit-identically
      # to the pre-2026-08-10 code on a tile gap.

    # Per-query margin-rule evaluation (route 3de seg 19). _ingest_osm_result is
    # the once-per-OSM-query hook (both on-device and in tests), so the
    # consecutive-query margin count is tracked here, not in the 5 Hz update().
    self._eval_gs_margin_release(result)

  def _eval_gs_margin_release(self, result: dict | None):
    """Margin-rule fast release for the sticky G/S hold (route 3de seg 19).

    Called once per OSM query. While a G/S hold is active and THIS query's best
    match is non-G/S, the car has decisively moved onto another road when the
    matched way is GS_RELEASE_MARGIN_M closer than the held G/S way — or the
    held way has dropped out of the candidate set entirely (margin +inf) — for
    a continuous GS_RELEASE_MARGIN_S run of such queries. An absolute distance
    gate on the held way does not work: at seg-19 ramp entry the held S1
    polyline is only ~13.5 m off (a 25 m gate would fire later than the 10 s
    timer). The MARGIN is the generic discriminator — a genuine exit sits the
    car on the ramp (matched ≈ 0.6 m) while the held expressway recedes
    (margin ≈ 13 m); a stacked mis-match matches a way co-located with the held
    one (margin 0.2-5 m, 3d0 forensics).

    Sets the sticky _gs_force_release latch (cleared only by a genuine G/S
    re-match, below). Distance unavailable (no refDistances / no result / no
    matched distance) ⇒ leave the run start and latch untouched: the 10 s absence
    timer is the fallback.
    """
    current_is_gs = (is_gs_expressway_ref(self.last_way_ref)
                     or self.last_osm_hwtype == 'motorway')
    if current_is_gs:
      # A genuine G/S match (re-)establishes the held identity and clears all
      # margin-divergence evidence — the hold is fresh. A ref-less motorway hold
      # has no trackable ref, so the margin path is disabled for it ('' held
      # ref) and the timer/lane-drop paths govern instead.
      self._gs_held_ref = self.last_way_ref if is_gs_expressway_ref(self.last_way_ref) else ''
      self._gs_force_release = False
      self._gs_margin_since = None
      return
    if not self._gs_held_ref:
      return  # no trackable held identity — margin path disabled
    ref_dists = result.get('refDistances') if result else None
    matched_dist = result.get('distance') if result else None
    if ref_dists is None or matched_dist is None:
      return  # distance unavailable → timer fallback, evidence untouched
    held_dist = ref_dists.get(self._gs_held_ref)
    margin = math.inf if held_dist is None else held_dist - matched_dist
    if margin > GS_RELEASE_MARGIN_M:
      now = time.monotonic()
      if self._gs_margin_since is None:
        self._gs_margin_since = now             # run starts at THIS query
      elif now - self._gs_margin_since >= GS_RELEASE_MARGIN_S:
        self._gs_force_release = True
    else:
      self._gs_margin_since = None

  # --- mode / session -------------------------------------------------------

  @property
  def mode(self) -> str:
    return MODE_SPEEDLIMITD if self.confirmed else MODE_MANUAL

  def _write_session_mode(self):
    """Persist the mode with the onroad session id, so a daemon restart in the
    same session keeps it. Best effort: the mode itself never depends on it."""
    if self._session_id is None:
      return
    try:
      os.makedirs(os.path.dirname(self._session_path), exist_ok=True)
      tmp = self._session_path + '.tmp'
      with open(tmp, 'w') as f:
        json.dump({'session': self._session_id, 'mode': self.mode}, f)
      os.replace(tmp, self._session_path)
    except OSError:
      pass

  def _resolve_session(self, now: float):
    """Restore the mode of THIS onroad session (deviceState.startedMonoTime), or
    start in speedlimitd (manual when the last drive was outside China). Until
    resolved the daemon publishes maxKph 0, so no consumer acts on a mode that
    might still be restored."""
    if self._session_resolved:
      return
    if self._first_update_t is None:
      self._first_update_t = now
    if self.sm.updated.get('deviceState', False):
      try:
        self._session_id = int(self.sm['deviceState'].startedMonoTime)
      except (TypeError, ValueError, AttributeError):
        self._session_id = None
    elif now - self._first_update_t < SESSION_GRACE_S:
      return
    self._session_resolved = True
    if self._session_id is None:
      return
    try:
      with open(self._session_path) as f:
        saved = json.load(f)
      if saved.get('session') == self._session_id and saved.get('mode') in (MODE_SPEEDLIMITD, MODE_MANUAL):
        self.confirmed = saved['mode'] == MODE_SPEEDLIMITD
        self._mode_chosen = True
        return
    except (OSError, ValueError, AttributeError):
      pass
    # No fix yet: where the last drive was. Unknown counts as China.
    if not self.country_detected and self._saved_country() not in ('', 'cn'):
      self.confirmed = False

  def _saved_country(self) -> str:
    try:
      from config import read_plugin_param
      return read_plugin_param('speedlimitd', 'LastCountry')
    except Exception:
      return ''

  def _save_country(self):
    """For the next drive's start mode: a country code, or 'other'. Best effort."""
    country = self.country or 'other'
    if country == self._saved_country():
      return
    try:
      from config import write_plugin_param
      write_plugin_param('speedlimitd', 'LastCountry', country)
    except Exception:
      pass

  def _apply_start_country(self, now: float):
    """First fix of the drive, outside China: manual, unless the driver has chosen a mode. There is no
    limit source there (map tiles cover China only). Never switches to speedlimitd by itself."""
    if self._start_country_done or not self.country_detected:
      return
    self._start_country_done = True
    if self.country != 'cn' and not self._mode_chosen:
      self._set_mode(MODE_MANUAL, now)

  def _set_mode(self, mode: str, now: float):
    """Idempotent; shared 1 s debounce across set_mode and toggle_confirm."""
    if mode == self.mode or now <= self._confirm_debounce_until:
      return
    self._mode_chosen = True
    self.confirmed = mode == MODE_SPEEDLIMITD
    self._confirm_debounce_until = now + 1.0
    self._max_seq += 1
    self._write_session_mode()
    try:
      from openpilot.common.swaglog import cloudlog
      cloudlog.info(f"speedlimitd: mode -> {self.mode} (seq {self._max_seq})")
    except Exception:
      pass

  def _process_commands(self, now: float):
    if self._cmd_sub is None:
      return
    for _ in range(32):          # bounded: every queued command is seen, none starves the tick
      try:
        msg = self._cmd_sub.recv()
      except Exception:
        return
      if not isinstance(msg, tuple) or len(msg) != 2:
        return
      _, data = msg
      if time.monotonic() - self._cmd_init_t <= 2.0 or not isinstance(data, dict):
        continue                 # startup grace: ignore anything buffered from a previous session
      action = data.get('action')
      if action == 'toggle_confirm':
        self._set_mode(MODE_MANUAL if self.confirmed else MODE_SPEEDLIMITD, now)
      elif action == 'set_mode' and data.get('mode') in (MODE_SPEEDLIMITD, MODE_MANUAL):
        self._set_mode(data['mode'], now)

  def update(self):
    global SPEED_TABLE_URBAN, SPEED_TABLE_NONURBAN, DEFAULT_FALLBACK_SPEED
    self.sm.update(0)

    now = time.monotonic()

    if self.sm.updated.get('carState', False):
      self._car_state_t = now
      try:
        self._set_kph = float(self.sm['carState'].vCruise)
      except (TypeError, ValueError, AttributeError):
        pass
      try:
        self._v_ego = float(self.sm['carState'].vEgo)
      except (TypeError, ValueError, AttributeError):
        self._v_ego = 0.0

    # --- Refresh lateral-accel params (5 s cadence, UI-change friendly) ---
    if now - self._params_last_read_t >= 5.0:
      self._params_last_read_t = now
      self._read_params()

    # --- Auto-detect country from GPS ---
    if self.sm.updated.get('gpsLocationExternal', False):
      gps = self.sm['gpsLocationExternal']
      if gps.flags % 2 == 1:  # valid fix
        self._gps_lat = gps.latitude
        self._gps_lon = gps.longitude
        self._gps_valid = True
        self._gps_bearing = getattr(gps, 'bearingDeg', math.nan)
        self._gps_t = now
        if not self.country_detected:
          country = country_from_gps(gps.latitude, gps.longitude, self.country_bboxes)
          if country:
            try:
              SPEED_TABLE_URBAN, SPEED_TABLE_NONURBAN, DEFAULT_FALLBACK_SPEED = load_speed_table(country)
            except FileNotFoundError:
              pass
          self.country_detected = True
          self.country = country or ''
          self._save_country()
        if not self._osm_default_resolved:
          self._osm_default_resolved = self._resolve_osm_default(self.country)

    # --- Query OSM tiles at 1 Hz ---
    if self._gps_valid and now - self._osm_last_query_t >= self._osm_query_interval:
      self._osm_last_query_t = now
      try:
        result = self._osm.query(self._gps_lat, self._gps_lon)
      except Exception:
        result = None

      self._ingest_osm_result(result)
      self._query_exit_context()

      # Missing-tiles status → persisted param for the Driving-panel warning.
      # Written on first query and on every change (not every cycle).
      tiles_missing = bool(getattr(self._osm, 'tile_missing', False))
      if not self._osm_tiles_written or tiles_missing != self._osm_tiles_missing:
        self._osm_tiles_missing = tiles_missing
        self._osm_tiles_written = True
        try:
          from config import write_plugin_param
          write_plugin_param('speedlimitd', 'OsmTilesMissing', '1' if tiles_missing else '0')
        except Exception:
          pass

    # --- Reactive measured-a_y cap + measured-curvature apex point (2026-07-28) ---
    # Read ahead of the modelV2 block below so this tick's measured curvature
    # is available to curvature_speed_cap() as a same-tick virtual apex point
    # (route 3d0 seg 60 apex fix — see kappa_meas there). Runs every tick (not
    # gated on modelV2) off the localizer's measured yaw. a_y_meas = v · yaw_rate;
    # both from deviceMotion (vehicle-agnostic, no steering ratio). Catches curves
    # the proactive vision cap missed and plant amplification — the ISO
    # 3.0 m/s² defense lives here (see __init__).
    react_dt = min(max(now - self._react_last_t, 0.0), 1.0) if self._react_last_t else 0.2
    self._react_last_t = now
    a_y_meas = None
    v_ego_meas = 0.0
    kappa_meas = None  # |yaw_rate| / v_ego, only when v_ego >= 2 m/s — reused below as the
                        # curvature_speed_cap() virtual apex point; stays None
                        # (no virtual point) unless deviceMotion is fresh and valid
                        # THIS tick — reusing the exact same freshness/validity
                        # check as a_y_meas, no separate staleness tracking added.
    motion_updated = self.sm.updated.get('deviceMotion', False)
    if motion_updated:
      try:
        lp = self.sm['deviceMotion']
        av = lp.angularVelocityDevice
        vd = lp.velocityDevice
        if getattr(av, 'valid', True) and getattr(vd, 'valid', True):
          v_dm = abs(float(vd.x))
          v_ego_meas = v_dm if math.isfinite(v_dm) else 0.0
          a_y_meas = v_ego_meas * float(av.z)
          if v_ego_meas >= KAPPA_MEAS_MIN_V:
            kappa_meas = abs(float(av.z)) / v_ego_meas
      except Exception:
        a_y_meas = None
        v_ego_meas = 0.0
        kappa_meas = None
    self._update_reactive_cap(a_y_meas, v_ego_meas,
                              self.react_lat_accel_threshold if self.curve_speed_enabled else 0.0,
                              now, react_dt, motion_updated)

    # --- Read lane data from vision model ---
    if self.sm.updated['modelV2']:
      model = self.sm['modelV2']
      raw_lane_count = infer_lane_count(model)

      # Per-tick dt for the leaky narrow-confirmation accumulator below. Clamp to
      # guard a stalled tick; 0 on the first sample.
      dt = min(max(now - self._lane_last_t, 0.0), 0.5) if self._lane_last_t > 0.0 else 0.0
      self._lane_last_t = now

      # Release path 2 (route 3de user addition) — RAW-lane-drop run timer. Track
      # a continuous raw ≤2 run off infer_lane_count directly (NOT the debounced
      # lane_count_stable), reset on any raw ≥3. Consumed only in conjunction with
      # the ref-empty absence condition in the G/S release block below; see
      # GS_LANE_DROP_S for why RAW + a 1.5 s window is safe here.
      if raw_lane_count <= 2:
        if self._gs_lane_drop_since is None:
          self._gs_lane_drop_since = now
      else:
        self._gs_lane_drop_since = None

      # Committing UP / between wide counts. Fix I1 threshold-hold wide commit
      # (2026-08-05, route 3e6 seg12/13 S20 merge, replay-gated). The old up
      # debounce required raw to hold the SAME EXACT value for the full 1.5 s
      # interval — raw != lane_count reset the clock. On the S20 merge raw
      # oscillated 2↔3↔4 and starved that exact-match hold, leaving 11.4 s of
      # unjustified 40 after the driver was established on the 4-lane mainline.
      # New UP semantics: a wide-commit window opens when raw ≥3; while EVERY
      # frame stays ≥3 the window persists, tracking the MINIMUM raw seen; after a
      # sustained 1.5 s it commits lane_count_stable = that minimum (3 when mixed
      # 3/4 — conservative). Any raw ≤2 frame closes the window. After a commit the
      # window re-arms (a fresh 1.5 s hold is required for the next up step — this
      # is how a 3→4 promotion stays threshold-held). Replay-gated: +8.5 s exit
      # gain; accepted ~+18 s false-60-band on 3e1 ghost links (user decision) and
      # +0.7–1.5 s min-raw reach-80 on genuine exits. Wide→less-wide DOWN drops
      # that stay ≥3 keep the demotion window (2 s curving / 5 s straight);
      # demotion INTO the narrow band (≤2) is handled by the leaky accumulator
      # below instead (a single debounce timer never commits on a noisy 2-lane
      # ramp, route 3d3 seg 16).
      curving = now < self._curve_seen_until
      # Exact-match tracker: drives the DOWN-among-wide demotion clock. Resets the
      # stability clock whenever raw changes. The UP window below runs off raw
      # directly and is independent of this, so oscillation no longer starves it.
      if raw_lane_count != self.lane_count:
        self.lane_count = raw_lane_count
        self.lane_count_stable_since = now

      committed_down = False
      # DOWN-among-wide demotion (wide → less-wide, staying ≥3) — unchanged.
      if raw_lane_count >= 3 and raw_lane_count == self.lane_count:
        going_down = raw_lane_count < self.lane_count_stable
        if going_down:
          demotion_window = 2.0 if curving else 5.0
          if now - self.lane_count_stable_since > demotion_window:
            self.lane_count_stable = self.lane_count
            self._narrow_accum = 0.0
            committed_down = True

      # UP threshold-hold window (min-raw commit).
      if raw_lane_count >= 3:
        if not self._wide_win_open:
          self._wide_win_open = True
          self._wide_win_start = now
          self._wide_win_min = raw_lane_count
        else:
          self._wide_win_min = min(self._wide_win_min, raw_lane_count)
        if not committed_down and now - self._wide_win_start >= 1.5:
          target = self._wide_win_min
          if target > self.lane_count_stable:
            self.lane_count_stable = target
            # A committed widening is positive evidence the narrow section ended —
            # zero the leaky narrow accumulator (route 3e0 seg 33, 2026-08-04).
            # Without this the residual (it only drains 0.5·dt during wide
            # stretches) lets a stray ≤2 edge-lane dip re-commit narrow in ~2-3 s;
            # on the 五洲大道 exit that repeatedly yanked the climbing limit back
            # to 40-60, gating acceleration for 20.8 s (car crept 59→77). With the
            # reset, a re-narrow after a committed widening needs a fresh full
            # NARROW_CONFIRM_S (3.0 s).
            self._narrow_accum = 0.0
          # Re-arm: a fresh 1.5 s hold is required before the next up-commit.
          self._wide_win_start = now
          self._wide_win_min = raw_lane_count
      else:
        self._wide_win_open = False

      # Committing DOWN into the narrow band (≤2): leaky NARROW_CONFIRM_S confirmation
      # (see NARROW_* constants). ADD dt while raw ≤2, bleed NARROW_DECAY·dt while
      # raw ≥3, clamp [0, cap]. A genuine 2-lane ramp climbs to the threshold in
      # ~3-4 s and commits; a sub-3 s transient dip never reaches it.
      # Commit to a FIXED 2 (→40), NOT the min raw seen while narrow: the commit
      # fires during the noisiest lane-loss moment, where a single occluded frame
      # can read raw=1, and both verified ramps (3d3 seg16 / 3d1 seg29) commit on
      # exactly such a frame — committing to that raw would read 30 instead of 40
      # on the very ramps this fixes. A true 1-lane→30 road would need its own
      # separate confirmation; 2→40 is the correct choice for the 2-lane target.
      if raw_lane_count <= 2:
        self._narrow_accum = min(self._narrow_accum + dt, NARROW_ACCUM_CAP)
      else:
        self._narrow_accum = max(self._narrow_accum - NARROW_DECAY * dt, 0.0)
      if self._narrow_accum >= NARROW_CONFIRM_S:
        self.lane_count_stable = 2

      # Fix F post-narrow ceiling (592d39f) removed 2026-08-05 per user decision —
      # exit-release hold cost outweighed ghost-link protection (see project
      # record); ghost-link false-80s are accepted modelV2 artifacts pending a
      # better model.

      # Lane line confidence: sum of all probs divided by line count.
      # Scales with both the number of visible lines and their individual strength.
      probs = list(model.laneLineProbs) if hasattr(model, 'laneLineProbs') else []
      if probs:
        raw_conf = sum(min(p, 1.0) for p in probs) / len(probs)
        # Exponential smoothing (α=0.2) — fast enough to track real changes,
        # slow enough to suppress single-frame noise.
        self.lane_conf = 0.8 * self.lane_conf + 0.2 * raw_conf

      # Vision speed cap for narrow roads (links/ramps)
      raw_cap = vision_speed_cap(model)
      if raw_cap != self.vision_cap:
        self.vision_cap = raw_cap
        self.vision_cap_stable_since = now
      elif now - self.vision_cap_stable_since > 1.0:
        self.vision_cap_stable = self.vision_cap

      # Curvature lookahead cap from model predicted path.
      # The model's curvature prediction is noisy — the cap can flicker between
      # 0 and a valid value frame-to-frame. Smooth by:
      #   1) holding the lowest recent cap for CURVE_HOLD_S (locks in the tightest
      #      reading against single-frame dropouts),
      #   2) after the hold, raising it by CURVE_RELEASE_KPH_S, never above a raw
      #      cap that is still there; without one it ends above CURVE_RELEASE_OFF_KPH.
      # A tighter reading during the rise latches again.
      raw_curv_cap = curvature_speed_cap(model, self.curve_target_lat_accel, kappa_meas, self._v_ego)
      cap_dt = min(max(now - self._curvature_cap_last_t, 0.0), CURVE_RELEASE_DT_MAX)
      self._curvature_cap_last_t = now
      if raw_curv_cap > 0:
        self._curve_seen_until = now + CURVE_SEEN_S
      if not self.curve_speed_enabled:
        # Toggle OFF: upstream's CurveSpeed owns curves. Drop any held cap at once, so the two
        # are never both holding the car.
        self.curvature_cap = 0
        self._curvature_cap_hold_until = 0.0
        self._curve_seen_until = 0.0
      elif raw_curv_cap > 0 and (raw_curv_cap <= self.curvature_cap or self.curvature_cap == 0):
        # Curve actively detected (tighter, equal, or first) — apply and refresh hold
        self.curvature_cap = raw_curv_cap
        self._curvature_cap_hold_until = now + CURVE_HOLD_S
      elif self.curvature_cap > 0 and now >= self._curvature_cap_hold_until:
        # Hold expired, raw is looser or 0 — ramp up
        cap = self.curvature_cap + CURVE_RELEASE_KPH_S * cap_dt
        if raw_curv_cap > 0:
          cap = min(cap, raw_curv_cap)
        elif cap > CURVE_RELEASE_OFF_KPH:
          cap = 0
        self.curvature_cap = cap

    # --- YOLO timeout ---
    if self.yolo_speed > 0 and (now - self.yolo_last_seen) > self.yolo_timeout:
      self.yolo_speed = 0

    # --- Priority cascade ---
    yolo_speed = self.yolo_speed

    # --- Base speed-limit inference — lane-count-first (2026-07-28, route 3d0) ---
    # OSM road-type inference is REMOVED for ordinary roads: on stacked/elevated
    # geometry the matched way churns 37×/8min while the vision lane count is
    # rock-stable, so the lane count drives the limit. OSM is trusted ONLY for
    # G/S expressways, where the EXISTING promote mechanism
    # (infer_speed_from_road_type — G/S ref × lane count) is preserved verbatim
    # and made sticky. A way is in G/S mode iff its ref is 'G'/'S'+digit OR its
    # OSM highway class is 'motorway'. G/S classification is sticky for
    # GS_STICKY_S so a momentary flip to a stacked non-G/S way can't drop the
    # expressway limit under the car (the 100→80 transient).
    is_gs_now = (is_gs_expressway_ref(self.last_way_ref)
                 or self.last_osm_hwtype == 'motorway')
    if is_gs_now:
      # Urban elevated expressways without a G/S ref (中环路, 北翟高架路) can carry
      # a 'freeway' context but are trunk-class (80), not motorway (120) — demote
      # their context to 'city' for the promote, exactly as before.
      road_ctx_for_infer = self.last_road_context
      if not self.last_way_ref and road_ctx_for_infer == 'freeway':
        road_ctx_for_infer = 'city'
      # A narrow (≤2) lane count must not take a wide promote down while the
      # tile reader still matches the G/S way (route 534: camera ≤2-lane
      # readings on 4-lane S20 → 100→40). Only a wide count recomputes it, or
      # a fresh stretch (0, reset on release below) entered on a narrow road.
      if self.lane_count_stable >= 3 or self._gs_limit_kph == 0:
        self._gs_limit_kph = infer_speed_from_road_type(
          self.last_highway_type, self.lane_count_stable, road_ctx_for_infer,
          osm_type=self.last_osm_hwtype,
        )
      self._gs_last_seen_t = now
      self._gs_absent_since = None        # a G/S match resets the absence run
      self._gs_lane_drop_since = None     # ...and the path-2 lane-drop run
    elif self._gs_last_seen_t > 0.0 and self._gs_absent_since is None:
      self._gs_absent_since = now         # first non-G/S tick of a new run

    # Path 2 (route 3de user addition) — ref-empty + narrow-drop conjunction:
    # the held G/S ref has stopped matching (absence run active) AND the RAW lane
    # count has held ≤2 for GS_LANE_DROP_S. Two independent signals agreeing = an
    # unambiguous exit onto a narrow ramp, with NO dependence on OSM candidate
    # distances (robust when refDistances is unavailable). See GS_LANE_DROP_S for
    # why RAW lane count and the half-length 1.5 s window are justified, and why
    # this path would NOT have fired on the (wide) 3de seg 19 ramp — the margin
    # rule (path 1, _gs_force_release) covers that geometry.
    gs_lane_drop = (self._gs_absent_since is not None
                    and self._gs_lane_drop_since is not None
                    and now - self._gs_lane_drop_since >= GS_LANE_DROP_S)

    # Release the sticky expressway hold on ANY of:
    #   - absolute ceiling (GS_STICKY_S) since the last G/S match;
    #   - the margin rule (path 1): the matched way is decisively closer than the
    #     held G/S way for a GS_RELEASE_MARGIN_S continuous run (_gs_force_release);
    #   - the ref-empty + narrow-drop conjunction (path 2, gs_lane_drop above);
    #   - non-G/S matches CONTINUOUS for GS_RELEASE_CONT_S — a genuine exit
    #     accumulates it in one run; an alternating stacked flicker keeps
    #     resetting _gs_absent_since so it never accumulates (stickiness kept).
    #     This is the fallback when candidate distances are unavailable;
    #   - a narrow section (lane_count_stable ≤ 2, already debounced) once the
    #     tile reader has stopped matching the G/S way (absence run active): a
    #     ramp/exit must obey the narrow-road limit the moment the map agrees.
    #     Camera-only narrowing on a still-matched G/S way does NOT release
    #     (route 534, 2026-11-09): 214 such releases across 138 routes were
    #     mid-road flaps (occlusion, merges, jams) that dropped 100/120 → 40
    #     for seconds; on real exits the tile reader left a median ~4 s later,
    #     and planner_hook's same-road floor already waited for that before
    #     braking, so the release now waits for the same signal.
    gs_released = (
        self._gs_last_seen_t == 0.0
        or now - self._gs_last_seen_t > GS_STICKY_S
        or self._gs_force_release
        or gs_lane_drop
        or (self._gs_absent_since is not None
            and now - self._gs_absent_since >= GS_RELEASE_CONT_S)
        or (self.lane_count_stable <= 2 and self._gs_absent_since is not None))
    gs_mode = not gs_released
    if gs_released:
      self._gs_limit_kph = 0              # next G/S stretch promotes afresh

    # OSM Data Integration: a fresh posted limit replaces the base inference
    # entirely (vision stays the fallback; safety caps below still min() over
    # it). The G/S bookkeeping above keeps ticking — its hold is simply not
    # consulted while OSM carries the expressway's real limit.
    osm_trusted, osm_reject_reason = self._osm_gate(now, gs_mode)
    osm_base = osm_trusted
    if osm_base:
      inferred_speed = int(round(self.last_osm_speed_kph))
      self.inference_mode = 'osm'
    elif gs_mode:
      # Hold the last promote-derived limit through momentary non-G/S flips.
      inferred_speed = self._gs_limit_kph
      self.inference_mode = 'gs_osm'
    else:
      # Lane-count debounce is the EXISTING lane_count_stable directional
      # hysteresis (up 1.5 s, down 2 s curving / 5 s straight) — the limit only
      # moves after a lane-count change has held, so a momentary lane-prob dip
      # can't flicker it.
      inferred_speed = lane_count_limit(self.lane_count_stable)
      self.inference_mode = 'lane_count'

    # Vision cap: when vision confidently sees ≤2 lanes, cap inferred speed.
    # Only apply when lane_count_stable < 3 — on confirmed multi-lane roads the
    # outermost lane line probability naturally fluctuates below the cap threshold
    # without implying a narrow road, so the cap would fire spuriously. Also
    # skipped when OSM carries the base — the ≤2-lane narrow-road heuristic
    # must not defeat an authoritative posted limit (rural 2-lane roads are
    # legitimately 90-100 in the US/EU). Skipped in G/S mode too: the held
    # promote already carries the narrow limit for a stretch entered narrow,
    # and a wide promote must not be defeated by a camera ≤2-lane reading on
    # a way the tile reader still matches (route 534).
    if (not osm_base and not gs_mode and self.vision_cap_stable > 0
        and self.lane_count_stable < 3):
      inferred_speed = min(inferred_speed, self.vision_cap_stable)

    MIN_SPEED_LIMIT = 30   # km/h — no real road is below this

    # OSM maxspeed is consumed as the base when OsmDataIntegration is ON (see
    # osm_base above). With the toggle OFF (CN default) OSM contributes only
    # road context, G/S classification, and road name.

    # Reactive measured-a_y cap (2026-07-28): enters the SAME min() path as the
    # proactive curve cap, as a safety-class source (source 4). That inheritance
    # is deliberate — planner_hook's gas-override suspends it and, crucially, its
    # lead-override protection (route 2fd) does NOT bypass safety-class caps, so
    # a faster lead can never lift the reactive curve cap (even when the cap is
    # above a guessed limit: see safetyCap below).
    react_cap_kph = self._react_cap_ms * 3.6 if 0.0 < self._react_cap_ms < math.inf else 0.0
    react_active = react_cap_kph >= MIN_SPEED_LIMIT
    curve_cap_kph = float(self.curvature_cap) if MIN_SPEED_LIMIT <= self.curvature_cap < math.inf else 0.0
    curve_active = curve_cap_kph > 0.0

    # Take minimum across all available sources — most conservative valid reading wins.
    candidates = []
    safety_vals = []   # safety-class candidate values (km/h) -> published safetyCap
    if yolo_speed >= MIN_SPEED_LIMIT:
      candidates.append((float(yolo_speed), 1, 0.8))    # yoloDetection
    if curve_active:
      candidates.append((curve_cap_kph, 4, 0.7))  # curvatureLookahead
      safety_vals.append(curve_cap_kph)
    if react_active:
      candidates.append((react_cap_kph, 4, 0.7))  # reactiveLatAccel (safety class)
      safety_vals.append(react_cap_kph)
    candidates.append((float(max(inferred_speed, MIN_SPEED_LIMIT)), 2, round(self.lane_conf, 2)))  # base inference (lane-count / gs_osm), source 2

    speed_limit, source, confidence = min(candidates, key=lambda x: x[0])

    # --- Publish the fused limit directly ---
    # No transition shaping here. The daemon answers "what is the limit";
    # planner_hook owns "how we get there" and ramps the enforced ceiling under
    # a jerk limit. The ladder that used to live here set both, which meant the
    # sign's step interval was also the brake schedule.
    # OSM-sourced base carries the exact posted value — the CN ladder would
    # round a US 45 mph (72 km/h) limit UP to 80, so round to 5 km/h instead.
    osm_display = osm_base and source == 2
    if osm_display:
      self._displayed_speed_limit = int(round(speed_limit / 5.0) * 5)
    else:
      self._displayed_speed_limit = snap_to_standard_speed(int(speed_limit))

    # Safety cap override — clamp the published limit to the snapped cap, so a
    # tightening curve cap takes effect without lag. Both the
    # proactive curve cap and the reactive measured-a_y cap are safety-critical.
    if curve_active:
      cap_snapped = snap_to_standard_speed(curve_cap_kph)
      if cap_snapped < self._displayed_speed_limit:
        self._displayed_speed_limit = cap_snapped
    if react_active:
      react_snapped = snap_to_standard_speed(int(react_cap_kph))
      if react_snapped < self._displayed_speed_limit:
        self._displayed_speed_limit = react_snapped

    # safetyCap (2026-11-12): the lowest safety-class candidate, to 1 km/h (not
    # snapped), whether or not it is the minimum. The published speedLimit is only
    # the min(), so a curve cap ABOVE a guessed (source 2) limit is otherwise
    # invisible to planner_hook, and a lead override of that guess would lift it
    # (route 2fd class). The hook bounds its output by this. 0 = no safety candidate.
    safety_cap = round_half_up(min(safety_vals)) if safety_vals else 0

    # --- Mode management ---
    # Commands arrive from carstate (RESUME: toggle_confirm), the card hook and
    # the UI (set_mode). The mode is sticky: it changes only on an explicit
    # command, never on a limit change, disengage or (same-session) restart.
    self._resolve_session(now)
    if self._session_resolved:
      self._process_commands(now)
      self._apply_start_country(now)

    # --- The MAX the driving screen shows and the planner targets ---
    # Road limit = min over the NON-curve candidates (yolo, base inference),
    # rounded as the displayed limit is; the VISION hold sits on this alone.
    base_val = float(max(inferred_speed, MIN_SPEED_LIMIT))
    road_val, road_is_base = base_val, True
    if yolo_speed >= MIN_SPEED_LIMIT and yolo_speed < base_val:
      road_val, road_is_base = float(yolo_speed), False
    if osm_base and road_is_base:
      road_val, road_label = int(round(road_val / 5.0) * 5), 'OSM'
    else:
      road_val, road_label = snap_to_standard_speed(int(road_val)), 'VISION'
    # The same-name guard keys on the matched OSM way's name (last_road_name, published as roadName).
    # Lane change = the EXIT-side blinker on carState, which this daemon already subscribes to (user rule
    # 2026-12-18: fewer lanes + a signal toward the exit side = exit / ramp, whatever the road name says; right
    # in LHD traffic, left in RHD, per IsRhdDetected). Not
    # modelV2.meta.laneChangeState: it lags the signal and also fires on ordinary lane changes (5a0-5bd replay:
    # 35 % of its releases were real drops against 48 % for the blinker). Only a real True counts.
    lane_change = other_blinker = gas = False
    try:
      cs_ = self.sm['carState']
      exit_side, other_side = ('leftBlinker', 'rightBlinker') if self._exit_blinker_is_left(now) else ('rightBlinker', 'leftBlinker')
      lane_change = getattr(cs_, exit_side, False) is True     # only the exit side counts
      other_blinker = getattr(cs_, other_side, False) is True
      gas = getattr(cs_, 'gasPressed', False) is True
    except Exception:
      pass
    road_limit, road_label = self._vision_hold.update(road_val, road_label, now, self.last_road_name, lane_change)
    if self._vision_hold.last_release:
      self._guard_release, self._guard_release_t = self._vision_hold.last_release, now
    try:
      exit_max, descent, on_ramp = self._update_exit(now, lane_change, other_blinker, gas, int(road_limit))
    except Exception:
      self._exit.reset('error')
      self._ramp.reset()
      exit_max, descent, on_ramp = 0, DESCENT_GENTLE, False
    # The ramp floor: not while a sign value is active
    ramp_max = (self._session_resolved and on_ramp and yolo_speed < MIN_SPEED_LIMIT
                and ramp_raises(road_limit, road_label))
    if self._session_resolved:
      max_kph, max_label = compute_max(self.mode, road_limit, road_label, safety_cap, self._set_kph, exit_max, ramp_max)
    else:
      max_kph, max_label = 0, 'MANUAL'
    safety_capped = max_label == 'CURVE'   # planner_hook assigns such a MAX directly and allows no lead override

    # --- Publish ---
    self._sl_pub.send({
      'speedLimit': self._displayed_speed_limit,
      'source': source,
      'confirmed': self.confirmed,
      # MAX block: roadLimit/roadLabel = the road limit after the VISION hold
      # (no offset, no curve cap); maxKph/maxLabel = what the screen shows and
      # the planner targets (0 = nothing to show); mode = confirmed as a word;
      # maxSeq +1 per mode change.
      'roadLimit': int(road_limit),
      'roadLabel': road_label,
      'nameGuardRelease': self._guard_release if now - self._guard_release_t <= 5.0 else '',   # why the guard last released (5 s): lane_change | name_change | empty_name | expiry
      'nameGuard': round(self._vision_hold.guard_remaining, 1),   # s of same-name guard left on a VISION drop (0 = not holding)
      'maxKph': int(max_kph),
      'maxLabel': max_label,
      # Exits: phase 0 none / 1 main road / 2 ramp, what holds or ended it, and the planner's descent rate (m/s2)
      'exitPhase': self._exit.phase,
      'exitWhy': self._exit.why,
      'descent': descent,
      'rampMax': ramp_max,                           # the ramp floor raised the road MAX (DESIGN.md "MAX on ramps")
      'mode': self.mode,
      'maxSeq': self._max_seq,
      'confidence': confidence,
      # Base-inference mode: 'gs_osm' (G/S expressway promote, sticky) or
      # 'lane_count' (vision lane-count table). Telemetry/observability only.
      'inferenceMode': self.inference_mode,
      'yoloSpeed': yolo_speed,
      'inferredSpeed': inferred_speed,
      'highwayType': self.last_highway_type,
      'osmHwType': self.last_osm_hwtype,
      'wayRef': self.last_way_ref,
      'roadName': self.last_road_name,
      'laneCount': self.lane_count_stable,
      # Sign value: snapped, same as speedLimit. The enforced cap is safetyCap / maxKph.
      'curvatureCap': snap_to_standard_speed(curve_cap_kph) if curve_active else 0,
      'safetyCapped': safety_capped,
      'safetyCap': safety_cap,                       # km/h to 1 km/h, 0 = no safety candidate
      # Reactive measured-a_y cap telemetry (2026-07-28).
      'reactCapEngaged': self._react_cap_ms > 0.0,
      'reactCap': round(react_cap_kph, 1),          # km/h, 0 = disengaged
      'reactLatAccel': round(self._ay_filt, 2),     # measured filtered |a_y| (m/s²)
      # True while this daemon's curve caps run: planner_hook only neutralises upstream's
      # CurveSpeed against this confirmation, never on the toggle alone.
      'curveCaps': self.curve_speed_enabled,
      # OSM Data Integration telemetry
      'osmSpeedLimit': round(self.last_osm_speed_kph, 1),
      'osmTilesMissing': self._osm_tiles_missing,
      # Gate outcome (2026-08-10). osmSpeedLimit above stays unconditional, so
      # an rlog records what OSM claimed even when the gate rejected it —
      # 'low_value' counts measure how live the ramp-sign mis-attribution is.
      'osmTrusted': osm_trusted,
      'osmRejectReason': osm_reject_reason,
    })


def main():
  middleware = SpeedLimitMiddleware()
  rk = Ratekeeper(5, print_delay_threshold=None)  # 5 Hz

  while True:
    middleware.update()
    rk.keep_time()


if __name__ == "__main__":
  main()
