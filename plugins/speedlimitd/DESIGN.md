# Speed Limit Daemon — Design & Implementation

`speedlimitd` is a **hybrid plugin**: a background process (`speedlimitd.py`,
5 Hz, `only_onroad`) that fuses several speed sources into a single
`speedLimitState` message on the plugin bus, plus a set of UI/planner **hooks**
that read that message to draw the MAX block and set the cruise speed. It has
no required process dependencies (`dependencies: []`) — it reads pre-downloaded
offline OSM tiles directly (`osm_query.OsmTileReader`). That tile reader is
speedlimitd's **sole OSM source**: road identity, highway class and posted
`maxspeed` all come from it, and no OSM data arrives over a cereal service.
speedlimitd subscribes only to stock services: `modelV2`,
`gpsLocationExternal`, `deviceMotion`, `carState` (the driver's set speed, the
blinkers, the gas pedal and the speed) and `deviceState` (the onroad session id for the persistent mode).

The governing constraint is **vision-only by default in China**: OSM
*maxspeed* and OSM *geometry* are treated as unreliable there (roads stack in
2D on elevated sections; posted limits are sparse/stale), so by default OSM
is used only for **road identity** — name, and whether the way is a numbered
G/S expressway — and everything about the actual limit on ordinary roads
comes from the camera. An opt-in `OsmDataIntegration` toggle (default ON
outside China, OFF inside — see [OSM Data
Integration](#osm-data-integration-opportunistic-base-source) below) lets
OSM's posted `maxspeed` become the base source directly; vision remains the
fallback whenever OSM isn't fresh, plausible, or enabled.

## Signal flow

```
gpsLocationExternal ─► country auto-detect (bbox) ─► per-country speed table
                    └► OSM tile query (1 Hz) ─► wayRef / name / G|S class
                                            └► ramp starts ahead, way under the car ─► exit rule, ramp rule ─► exit MAX, descent rate, on a ramp

modelV2 ─► infer_lane_count ─► lane_count_stable ─► lane_count_limit ─┐
        ├► vision_speed_cap (≤2-lane narrow cap) ────────────────────┤
        └► curvature_speed_cap (distance-aware curve cap) ───────────┤
                                                                      ├─► min() ─► speedLimitState (5 Hz, plugin bus)
deviceMotion ─► measured a_y ─► reactive-a_y cap ─────────────────────────┤            │
        └► measured κ ─► curve-cap virtual apex point ────────────────┘            │
                                                                                   ▼
                                          planner.v_cruise hook ─► set cruise speed to MAX
                                          ui.hud_set_speed_override / ui.render_overlay ─► MAX block + label + tap
```

The daemon never *is* the speed source in the controller; it publishes
`speedLimitState`, and the planner hook (`planner_hook.on_v_cruise`) decides
the cruise speed from it. The MAX-block overlay (`ui_overlay.py`) reads the same
message, draws MAX and its source label, and handles the mode tap (see
[MAX block (UI)](#max-block-ui)).

## Source fusion — "lowest valid reading wins"

The live logic (`update()`) is a **`min()` over candidate speeds**, not a
priority cascade. Each candidate is
`(speed_kph, source_id, confidence)`; the lowest speed wins:

| Candidate | source id | confidence | Included when |
|---|---|---|---|
| YOLO sign reading | 1 | 0.80 | `yolo_speed ≥ 30` — **placeholder, currently always 0** |
| Curvature look-ahead cap | 4 | 0.70 | `curvature_cap ≥ 30` |
| Reactive measured-a_y cap | 4 | 0.70 | `react_cap ≥ 30` |
| Base inference (OSM / G-S promote / lane-count) | 2 | `lane_conf` | always (`max(inferred, 30)`) |

OSM *maxspeed* is **not** a candidate in its own right — it never gets its own
source id. When `OsmDataIntegration` is on and a fresh, plausible reading
exists, it instead supplies the *value* the base-inference candidate (source
id 2) carries, ahead of the G-S promote and lane-count paths — see [OSM Data
Integration](#osm-data-integration-opportunistic-base-source) below. Source id
4 is the safety class (any curve cap); it has no entry in the `slot0.capnp`
`Source` enum (which predates it) because the live message is a plain dict on
the plugin bus, not the capnp struct. `MIN_SPEED_LIMIT = 30` km/h floors every
source — no real road is lower.

## Lane-count-first inference and the ×20 rule

`infer_lane_count(model_msg)` counts lane lines from `modelV2.laneLineProbs`
(confidence > 0.3): 4 lines → base 4, 3 → 3, 2 → 2, else 1. Two corrections:

- **Bounded-road demote (Fix G):** exactly 3 visible lines *and*
  both road edges "bounded" (each `roadEdgeStd < 0.9` and hugging its outermost
  line within 1.5 m at ~10 m) → force **2 lanes**. A physically closed 3-line
  road holds two lanes; construction squeezes and barriers read here too, which
  is accepted (slowing for them is correct). Pinned by
  `test_demote_accepted_wide_road_characterization`.
- **Edge boost:** base ≥ 3 *and* the car sits next to a confident road edge
  (`_near_road_edge`) → `+1` lane (cap 4), compensating for an unseen far side.
  Deliberately gated at base ≥ 3 (not ≥ 2) so an honest 2-line ramp reading is
  never inflated.

`lane_count_limit(lane_count_stable)` then maps the debounced count to a limit.
The design law for **non-expressway** roads is roughly *lane_count × 20 km/h*,
with a 30 floor:

| Stable lane count | Limit |
|---|---|
| 1 | **30** km/h (floored, not 20) |
| 2 | **40** km/h |
| 3 | **60** km/h (`LANE_COUNT_LIMIT_3`) |
| ≥4 | **80** km/h (`LANE_COUNT_LIMIT_4`) |

The ≤2 branch delegates verbatim to `infer_speed_from_road_type`'s narrow-road
shortcut (2 → 40, 1 → 30), because vision can't distinguish a through road from
a link/ramp at ≤2 lanes.

### Narrow-road vision cap

`vision_speed_cap` is a separate, stricter ≤2-lane cap for links/ramps. With
both **inner** lane lines (indices 1, 2) above 0.6 and at most 2 visible lines
it returns **40 km/h**; with one inner line above 0.6 and no other visible line,
**30**. The outer lines (0, 3) count as visible only above 0.5, which rejects
faint echoes of an adjacent main road. It is applied
(as a further `min`) only when `lane_count_stable < 3`, so a genuinely
multi-lane road whose outer line probability momentarily dips isn't capped —
and never while OSM carries the base or G/S mode is held (see [Vision
narrow-cap skip](#vision-narrow-cap-skip-under-osm-base-and-in-gs-mode)).

## G/S expressway promotion + sticky hold

On stacked/elevated geometry the matched OSM way churns (field-measured at
~37 flips in 8 min) while the vision lane count stays stable, so OSM road-type is trusted
**only** for controlled-access expressways. A way is in **G/S mode** iff its ref
matches the expressway grammar `^[GS](\d{1,2}|\d{4})$` (`is_gs_expressway_ref`
— note 3-digit G312/S203 *surface* guodao/shengdao are excluded; a joined ref
such as `G312;S20` counts if any part matches) **or** its OSM highway class is
`motorway`.

In G/S mode the limit comes from the existing `infer_speed_from_road_type`
promote (ref class × lane count, `lane_count_stable ≥ 3`). It is recomputed on
a G/S match only while `lane_count_stable ≥ 3`, or when a stretch starts
(`_gs_limit_kph == 0`, reset on every release): a camera ≤2-lane reading inside
a held stretch keeps the last wide promote, while a stretch entered on a road
already read as narrow promotes from that count (→ 40). See the *Narrow section*
release below.

- **G** ref → `motorway` → nonurban table → **120 km/h**
- **S** ref with 1-2 digits → `trunk` → nonurban table → **100 km/h**
- **S** ref with 4 digits (`S1501`), or a joined ref that starts with S
  (`S20;G15`) → `trunk`, but `osm_query._is_expressway_ref` gives it city context
  → urban table → **80 km/h**
- ref-less `motorway` OSM class (urban elevated expressway, 中环路-style) has its
  context demoted freeway→city → **80 km/h** (trunk-grade), never 120.

The G/S classification is **sticky** so a momentary flip to a stacked non-G/S
way can't drop the expressway limit out from under the car (the 100→80
transient). Release happens on **any** of:

| Release path | Constant | Meaning |
|---|---|---|
| Absolute ceiling | `GS_STICKY_S = 30 s` | time since last G/S match |
| Continuous absence | `GS_RELEASE_CONT_S = 10 s` | non-G/S matches unbroken this long (an alternating flicker keeps resetting it → stickiness preserved) |
| Margin rule (path 1) | `GS_RELEASE_MARGIN_M = 8 m`, `GS_RELEASE_MARGIN_S = 5 s` | matched way is decisively closer than the held G/S way (or held ref absent → +inf) continuously for 5 s. Uses `refDistances` from `osm_query`; an absolute distance gate on the held way is not enough (held S1 only 13.5 m off at ramp entry) |
| Lane-drop (path 2) | `GS_LANE_DROP_S = 1.5 s` | matched way not G/S **and** raw lane count ≤2, continuous — two independent exit signals, no OSM-distance dependence |
| Narrow section | — | `lane_count_stable ≤ 2` **and** the tile reader no longer matching the G/S way (absence run active) releases immediately. Camera-only narrowing on a still-matched G/S way neither releases the hold nor takes a wide promote down, and the ≤2-lane vision cap is skipped in G/S mode (route 534: camera-only release gives 214 mid-road 100/120→40 flaps over 138 routes; on real exits the tile reader leaves the G/S way a median ~4 s after the narrowing). A stretch entered narrow still promotes from the narrow count (40); `_gs_limit_kph` resets on release |

`_eval_gs_margin_release` runs once per OSM query (in `_ingest_osm_result`); a
genuine G/S re-match clears the force-release latch and re-establishes the held
ref.

## OSM Data Integration (opportunistic base source)

An opt-in extension of the same OSM tile read that already runs for G/S
identity above: `osm_query.py` has always returned a `speedLimit` field on
every query; when this feature is on, that value is stored and, if fresh and
plausible, replaces the base-inference candidate (source id 2) outright,
ahead of the G-S promote and lane-count paths. It adds no new candidate/source
id — it changes what value source id 2 carries.

### Param + first-fix region default

`OsmDataIntegration` (`'1'`/`'0'`) lives in speedlimitd's own data dir
(`plugin_data_dir('speedlimitd')`, survives `Params::clearAll`) and is
re-read on the same 5 s cadence as the lateral-accel params (`_read_params`),
so a UI toggle takes effect without a restart.

While the param file is absent, `_resolve_osm_default` writes a **one-time**
region default on the first valid GPS fix (inside `update()`'s country
auto-detect block): `'0'` if the GPS-detected country is `cn`, `'1'`
otherwise. It **never overwrites an existing file** — once set (by the
daemon or by the user), the param is purely user-controlled from then on. A
write failure leaves `_osm_default_resolved` False, so the daemon retries the
default on the next GPS fix; until it resolves, `osm_integration_enabled`
stays at its initial `False` (safe/OFF).

### Storage (`_ingest_osm_result`)

Every OSM query result carrying `speedLimit > 0` (m/s) is converted to km/h
(`speed_ms * 3.6`) and stored as `last_osm_speed_kph` / `last_osm_speed_t`
(`time.monotonic()`) — **regardless of whether the toggle is on**, since the
underlying query always runs (it's also how G/S identity is read):

- **Holds across same-road sub-segments that lack the tag.** A query that
  matches the *same* `road_id` but returns no `speedLimit` leaves the prior
  value in place; the freshness gate below is what eventually expires it.
- **Clears on a road change to a way without `maxspeed`.** When the matched
  `road_id` changes and the new result has no `speedLimit`,
  `last_osm_speed_kph` resets to `0.0` — the held value belonged to the old
  road.

### Freshness gate + floor

Outside China, OSM replaces the base only when **all** of:

- the toggle (`osm_integration_enabled`) is on,
- `last_osm_speed_kph >= 30.0` — the same 30 km/h floor as `MIN_SPEED_LIMIT`,
  rejecting implausible tags,
- `now - last_osm_speed_t <= OSM_SPEED_FRESH_S` (10 s, absolute, independent of
  the 1 s query cadence). A few
  missed/`None` queries keep the limit; no reading for more than 10 s falls
  back to vision.

In China — and until the first GPS fix has *resolved* a country — two further
conditions apply on top of these. All of it is one predicate, `_osm_gate`; see
the next section.

### OSM maxspeed gate (CN)

`_osm_gate(now, gs_mode) -> (trusted, reason)` is the single predicate deciding
whether a posted OSM maxspeed replaces the base inference. It feeds arbitration,
the ≤2-lane vision-cap bypass, display rounding and telemetry, so those four
cannot drift apart.

Outside China the gate is toggle + 30 km/h floor + 10 s freshness. In China — and until the first GPS fix has resolved a
country (`country_detected` still `False`), which fails safe rather than
falling through to the permissive path — the posted value must additionally sit
on a confirmed G/S expressway (`gs_mode` true **and**
`is_gs_expressway_ref(self._osm_gate_ref)`) and be at least `GS_OSM_MIN_KPH`
(60).

**The test is `country_detected`, NOT `self.country` being non-empty** — do not
"simplify" it back. `country_from_gps` only matches the bboxes it has tables for
(`cn`, `de`, `au`), so a fix in the US, UK, France or Canada resolves to
`country == ''` **permanently**, with `country_detected` `True`. Keying the
permissive branch on the string being non-empty would apply the China-only G/S
restriction to most of the world forever — no US/EU way ref matches
`^[GS](\d{1,2}|\d{4})$`, so the gate would never open while the toggle still
reads as ON. A resolved-but-unmatched country is *definitively not China* and
takes the permissive path; only the genuinely unresolved boot window is strict.

The reverse does not hold. The CN box (lat 18-54, lon 73-135) is a rectangle and
also covers Korea, Taiwan, western Japan, northern Vietnam and much of India:
`country` is `cn` there, with everything that depends on it (this gate, the OFF
default, the exit and ramp rules).

`_osm_gate_ref` is a gate-scoped mirror of the matched way ref, not
`last_way_ref` itself. It's written alongside `last_osm_speed_kph` in the same
branch of `_ingest_osm_result`, so the gate's two inputs can never diverge in
age: it follows `last_osm_speed_kph`'s HOLD semantics (written on a match,
deliberately **not** cleared on a no-match tile query) rather than
`last_way_ref`'s prompt-clear semantics. That's what stops a single missed
tile query from flipping the trust decision and wobbling the enforced limit,
without freezing the release paths below — `last_way_ref` itself keeps
clearing immediately on a no-match, because the `gs_mode` release machinery
depends on that prompt clear: the 30 s sticky ceiling, the absence timer, the
lane-drop path, and the margin rule all key off it, and holding it would stall
all four during a tile gap.

This targets the two systematic map-matching failures found in the 2026-08-07
audit, neither of which any safety cap can catch, since both are wrong numbers
on straight roads:

| Failure mode | Excluded by |
| --- | --- |
| Viaduct tag matched to the surface road beneath (华夏中路, 金海路, 申江路) | no G/S ref on the surface way |
| 40 km/h ramp sign matched to a 高速/高架 mainline | the 60 km/h floor |

Requiring `gs_mode` rather than the ref alone inherits every G/S release guard:
the narrow-section release, the margin rule, `gs_lane_drop`, and the continuous-absence
timer.

`osmTrusted` and `osmRejectReason` (`''｜disabled｜no_data｜stale｜not_gs｜low_value`)
are published every tick, alongside the unconditional `osmSpeedLimit`, so rlogs
record what OSM claimed even when it was rejected. The CN default for
`OsmDataIntegration` remains OFF; `low_value` and `not_gs` rates are the evidence
for ever revisiting that.

### Base-priority order

In `update()`, `gs_mode` (the G/S sticky-hold release state) is computed
first, then `osm_trusted, osm_reject_reason = self._osm_gate(now, gs_mode)`
decides whether OSM replaces the base. `osm_base = osm_trusted` is then
checked **before** `gs_mode` in the `if`/`elif` that picks `inferred_speed`:

```
osm_base  → inferred_speed = round(last_osm_speed_kph);  inference_mode = 'osm'
gs_mode   → inferred_speed = self._gs_limit_kph;          inference_mode = 'gs_osm'
otherwise → inferred_speed = lane_count_limit(...);       inference_mode = 'lane_count'
```

i.e. **`osm` > `gs_osm` > `lane_count`**. The G/S sticky-hold bookkeeping
(`_gs_limit_kph`, absence timers, margin release) keeps running unconditionally
underneath — it simply isn't consulted for the displayed value while OSM base
is active, so a toggle-off or a freshness drop falls straight back into
whatever G/S state it had been tracking.

### Vision narrow-cap skip under OSM base and in G/S mode

The ≤2-lane `vision_cap_stable` cap is applied only when `not osm_base and
not gs_mode and self.vision_cap_stable > 0 and self.lane_count_stable < 3`. An
authoritative posted OSM limit is not overridden by the narrow-road heuristic —
a legitimate 2-lane rural road is 90–100 km/h in the US/EU, well above the
40 km/h the heuristic would otherwise impose. In G/S mode (route 534) the held promote already carries 40 for a stretch entered narrow,
and a wide promote must not be capped by a camera ≤2-lane reading on a way the
tile reader still matches.

### CN-ladder snap bypass

`_STANDARD_SPEEDS = [30, 40, 50, 60, 80, 100, 120]` is a China-specific
display ladder. Snapping an OSM value to it is actively wrong outside China —
snapping *rounds toward the nearest rung*, and for a value like a US 45 mph
limit (72 km/h) the nearest rung is **up**, to 80: speedlimitd would display
and enforce a higher number than what's actually posted. When the active base
is OSM (`osm_display = osm_base and source == 2`):

- **Published value** is the OSM speed rounded to the nearest 5 km/h
  (`round(speed_limit / 5.0) * 5`), not snapped to the ladder.
- Every other source (lane-count, G-S, YOLO) keeps the CN-ladder snap.
- Neither path shapes the *transition* — the value is published at once and `planner_hook` ramps the enforced ceiling. See §Enforcement.

### Safety caps unchanged and always winning

The proactive curvature cap and reactive measured-a_y cap are computed
exactly as before and enter the same `candidates` `min()` (source 4) and the
same immediate clamp of the published limit, **regardless of `osm_base`**.
OSM can lower the effective limit but can never raise a value past an active
safety cap — an OSM-posted 100 km/h limit still yields to a 60 km/h curve cap.

### `OsmTilesMissing` mechanism

`osm_query.OsmTileReader.tile_missing` is set True when a query finds
no `offline_hw` tile file on disk for the current
position (distinct from "tile exists but is still loading in the background",
which is *not* missing). On every OSM query cycle (1 Hz, gated on GPS
validity — independent of the toggle), the daemon reads that flag and writes
it to the `OsmTilesMissing` param (`'1'`/`'0'`) **only on the first query or
when the value changes** (not every cycle, to avoid needless param-file
churn). Nothing in speedlimitd itself reads this param back — it exists
purely for ui_mod's Driving-panel warning (see `plugins/ui_mod/DESIGN.md`).

## Curve caps

### Proactive: `curvature_speed_cap` (distance-aware braking)

Reads the model's predicted `orientationRate.z` / `velocity.x` over the path,
bounded by the tighter of a time horizon (T_IDXS index ≤30, ≈8.8 s) and a
**confidence distance** (first point from the far end with `1/(1+yStd) > 0.6`,
capped 100 m). Beyond that, predictions are extrapolation noise.

Rather than mapping the single max curvature to a speed, it makes a **per-point
pass**. For each point *i* whose raw curvature `κ = |yaw|/v` passes
`CURVE_GATE_KAPPA = 0.003`:

- `κc = κ · gain(t_i)`, the curvature **compensated** for what the model under-reads
  ahead: gain 1 / 1.12 / 1.19 / 1.32 / 1.5 at 0 / 1 / 2 / 3 / 4 s (`CURVE_COMP_*`,
  linear between, 1.5 beyond), `t_i = T_IDXS[i]`. Everything below uses `κc`; only the
  gate uses the raw value, so the compensation never turns a straight road into a curve.
- `target_ay = interp(κc, [0.008, 0.015], [T, min(T + 0.2, 3.0)]) · interp(κc,
  [0.02, 0.035], [1.0, 0.75])` (`curve_target_ay`) — `T` is the
  `MapdCurveTargetLatAccel` param (default 1.8, clamp [1.0, 3.0]); a little more is
  accepted on tighter curves, and hairpin-class curvature is derated toward
  `TIGHT_CURVE_FACTOR = 0.75`.
- `v_curve = sqrt(target_ay / κc)` — comfortable speed *at* the curve.
- `v_now = sqrt(v_curve² + 2·COMFORT_BRAKE·max(d_i − 1.0 s·v_ego, 0))` with
  `COMFORT_BRAKE = 0.8` m/s² and `d_i = position.x[i]` — the speed allowed **now** so a
  comfortable deceleration that starts after the car's own delay (`CURVE_DELAY_S`) still
  bleeds to `v_curve` by the time the curve is reached. `v_ego` is `carState.vEgo` (0 when
  missing, negative or not finite), not the `deviceMotion` speed, which is 0 on a tick
  without an update.

The binding cap is `min(v_now)` over points, so a near-mild and a far-sharp
curve compete on an achievable-profile footing and the cap **tightens as the
curve nears** instead of a last-second one-shot drop.

**Why (2026-12-23, routes 5cb, 5e7, 5e9, 5eb, 5ef, Scarab).** Predicted / measured peak
curvature was 0.88 at 1 s, 0.84 at 2 s, 0.76 at 3 s and 0.66 at 4 s (median, about 32 real
curves with R < 167 m), and braking starts about 0.9 s after the ask; without both in the
formula, curves are seen late and braked for hard. The target is 1.8 / 2.0 because a cap at 1.5
gets overridden with the gas on tight ramps (cap 30 at R 50 m, driven at 37-45 km/h). A longer
look-ahead or a looser confidence cut-off changes nothing. The table
is fitted on one driving model; another model may need another table. Known limits: the cap
never exceeds about 88 km/h at the default target (80 at 1.5, 93 at 2.0), so above that speed
it starts with a step, and a curve the model sees too late is still braked for hard.

A **measured-curvature virtual apex point** is folded in at
`d=0` (no braking-headroom term, **not compensated**: it is a measurement) using the
driver's own `κ_meas = |yaw|/v` from
`deviceMotion`, but only when that reading is fresh this tick — it delivers the
target exactly at the apex, where the model tends to cut the inner line.

The function returns a **raw, unsnapped** km/h value (rounded to 1 km/h) floored at 30, and
0 when the raw value is ≥100 (curve far/mild enough to need no slowdown). Non-finite model
points are skipped.

**Hold and release.** A tighter, equal or first reading applies at once and refreshes a 3 s
hold (`CURVE_HOLD_S`). After the hold the cap rises by 5 km/h per s (`CURVE_RELEASE_KPH_S`,
tick length clamped to 0.5 s), never above a raw cap that is still there; with none it ends
above 80 km/h. The rise is linear because a ladder of standard speeds at the same average rate
lifts the cap by up to 20 km/h in the middle of a long curve and the next reading drops it
again (69 times in the five routes).

### Reactive: measured-a_y backstop (`_update_reactive_cap`)

Proactive capping can't see late-appearing curves or plant amplification (a
recorded curve measured 3.6 m/s² where vision capped nothing), and the BMW
lateral controller does not ISO-cancel in curves, so the **ISO 3.0 m/s²
defense lives here**. It low-passes measured `|a_y| = |v·yawRate|` from
`deviceMotion` (`REACT_TAU = 0.3 s`). When it exceeds the threshold
(`MapdReactLatAccel`, default 2.5, clamp [1.8,3.0], 0 disables) continuously for
`REACT_ENGAGE_S = 0.5 s` and `v_ego ≥ REACT_MIN_SPEED (30 km/h)`, it engages
`v = v_ego·sqrt(threshold/|a_y|) − REACT_HYST_MS (1 m/s)`. While engaged the cap
only **moves down or holds** (never chases a_y up), floored at `REACT_MIN_SPEED`.
Release ramps back up at `REACT_RELEASE_RATE = 1 m/s²` after
`REACT_QUIET_S = 2 s` below `threshold − 0.3`, or immediately if `deviceMotion` goes
stale (`REACT_MOTION_STALE_S = 1 s`) — a stalled localizer must not latch a
cap forever.

Both curve caps enter the same `min()` as **safety-class** (source 4) sources:
they inherit the planner hook's gas-suspend and are in the lead-override-
protected class — a faster lead never lifts a curve cap (route 2fd). The
daemon also publishes `safetyCap`: the lowest safety-class candidate
(curve cap ≥ 30, reactive cap when engaged), rounded half up to 1 km/h and **not
snapped**, 0 when none, published **even when a guessed limit is lower than it**.
`speedLimit` alone hides a cap above the guess, and a lead override of that guess would
lift it; the hook bounds its output by `safetyCap` (immediate) — see Lead override. A
non-finite cap counts as none.

**One number.** `safetyCap` is also the curve value in the [MAX rule](#max-rule-daemon), so
the planner, the seeded set speed and the screen use the same exact cap. It is not snapped:
the planner assigns a CURVE MAX directly and on the BMW it becomes the DCC setpoint, past the
planner's own -0.5 m/s² floor, so each step between standard speeds (69 -> 60) would be a
brake pulse of up to 2 m/s². Only the sign values `speedLimit` and `curvatureCap` are snapped.

## Slowing down for exits

### What the map says: `osm_query.OsmTileReader.exit_context`

`exit_context(lat, lon, bearing_deg) -> (ramps, way)` reads the tile that `query()` already
holds in memory and works in the car's frame (metres ahead, metres to the right):

- `ramps`: sorted `[(ahead_m, side_m)]` for every `*_link` way whose first node is 40 m behind
  to 400 m ahead and whose first segment is within 45° of the heading. A way is drawn in its
  driving direction, so this is the point where a ramp leaves the road.
- `way`: `(highway class, name or ref, distance_m)` of the nearest way with a segment within 30° of
  the heading (up to 99 m), or None. The heading test is what separates it from `query()`: a street
  crossing under a viaduct, or the opposite carriageway, is never the way the car is on. The caller
  decides from the class and the distance whether the car is on a ramp.
- No tile, a tile still loading, an unusable position or bearing, or any error: `([], None)`.
  It never blocks and never raises.

Only a ramp's **start point, road class and name** are used, never its curve shape: map curves
are unreliable here (user rule 2026-07-28), curves stay with the camera. A ramp that starts in the
next tile (0.25° grid) is not seen.

### The rule: `exit_slow.ExitSlow`

**Why (2026-12-23, routes 5cb, 5e7, 5e9, 5eb, 5ef, 5f0, 197 min).** Without it the ramp limit reaches
MAX a median 7.5 s after the driver signals (same-name guard, expressway hold, 3 s VISION hold), then
MAX falls at 0.5 m/s² and the car follows about 3 s behind; the model sees a ramp curve late as well
(5f0, S20 exit: first curve cap 63 m before the curve at 80 km/h, braked at 2.0 m/s²). This driver
does not normally signal when only passing an exit, so an exit-side blinker near a ramp is the
earliest sign. In a closed-loop simulation on 26 signalled exits (2026-12-24, with 60 on the ramp) the median
speed at the ramp's first curve is 59 km/h, the same as without the rule, but the hardest braking is -1.41
instead of -2.00 m/s² and the highest a_y 2.38 instead of 3.29: the early easing on the main road keeps that
gain.

`ExitSlow` is pure (the clock is passed in) and returns an exit MAX (0 = none) and a descent rate.

| Step | Starts | Holds | Ends |
|---|---|---|---|
| 1, by map | exit-side blinker, ≥ 50 km/h, no gas, not on a ramp, a ramp start -25..300 m ahead within 10 m sideways | MAX 60, 0.5 m/s² | 60 m past the ramp start, gas, other-side blinker |
| 1, by camera | the published lane count falls from ≥ 3 to ≤ 2 within 7 s of the last exit-side blinker tick; same speed, gas and ramp conditions; `osmHwType` not `motorway` | MAX 60, 0.5 m/s² | lanes ≥ 3 again, 5 s, gas, other-side blinker, `motorway` |
| 2, on the ramp | from step 1 by map only: matched on a ramp, no more than 30 m before its start | MAX 60 for any lane count; 0.8 m/s² | main road matched again, 20 s, 3 s off the ramp with ≥ 3 lanes, other-side blinker |

- **Step 1 only eases.** 60 km/h at the ordinary comfort rate is what a wrong guess may cost: a lane
  change to the exit side within 300 m before a ramp looks the same as an exit (5ef: 89 -> 63 km/h,
  3.5 s lost). Accepted by the user.
- **60 on the ramp** (`EXIT_KPH`, both steps; the user's choice).
  A lower road MAX still wins: 35 once a one-lane ramp's limit is 30. Curves are the curve cap's job.
- **The camera start** covers exits the map does not know. Alone it is right for about 14 of 30 signals,
  so it never leads to step 2, and 5 s is enough for the normal road limit to follow (3 s hold). It
  is off on expressways, where the camera undercounts lanes (route 534).
- **Main road matched again:** two map queries in a row whose way is not a link and has the name the main
  road had when step 1 started. It goes back to step 1, or ends when the ramp start is
  60 m behind. It does not depend on the lane count: where the map takes a through road for a ramp (五洲大道 at
  X610, `trunk_link` for 9 s) the camera may read 2 lanes all the way. A main road without a name, or
  whose name changes there, leaves only the other three ends.
- **Gas** ends step 1 until a new signal (blinker off for more than 1.5 s); a blinker still held does not start it
  again. In step 2 gas only suspends, as everywhere else (planner_hook).
- **Hazard lights** (both sides) are no signal of either side.
- **Firm descent.** A drop of the normal road limit within 10 s after an exit-side signal descends at 0.8 instead of
  0.5 m/s² for 20 s, or until the limit is above what it dropped to. *When* it drops is not changed.
- **Clock.** A gap of more than 3 s between updates, or a clock that goes back, forgets
  everything, old signals included. A speed that is not finite starts nothing.

`why` names what holds MAX down (`map`, `camera`, `ramp`) and afterwards what ended it (`passed`, `gas`,
`other side`, `main road`, `done` = 20 s, `wide road`, `lanes back`, `time` = 5 s, `expressway`, `gap`).

### In the daemon

- `exit_context` runs with the 1 Hz tile query, once per new GPS fix and with that fix's bearing. A
  query on a repeated fix is not a new one, so a GPS loss cannot count as two matches of the main road.
- **On a ramp**, for the exit rule, = the way under the car is a `*_link` at most 15 m away (`ON_RAMP_M`).
  [MAX on ramps](#max-on-ramps) counts `motorway_link` and `trunk_link` only.
- A context older than 2 s (`EXIT_MAP_MAX_AGE_S`) starts neither step 1 nor step 2, and no ramp. In step 2 the
  last match keeps counting, for both rules: a GPS loss under a viaduct must not change MAX on the ramp; the
  20 s still end step 2.
- The distance travelled integrates `carState.vEgo`; while the speed is not finite it goes on
  with the last finite one, so step 1 still ends.
- The exit rule sees what is published: `laneCount`, `osmHwType` and `roadLimit`, the last one before the exit
  MAX is applied. The two rules change `maxKph`, `maxLabel`, `descent` (exit rule only) and `rampMax` only.
  `roadLimit`, `speedLimit` and `safetyCap` never depend on them, and `safetyCapped` stays CURVE only.
- **Exit side** = `_exit_blinker_is_left`, the same as for the same-name guard (right in LHD, left in RHD traffic).
- Both rules run only in China (60 is a Chinese ramp speed; an unresolved country counts as another one)
  and in speedlimitd mode; a switch to manual, or no new `carState` for 1 s, resets them. An exception
  in either resets both (`exitWhy` = `error`) and leaves the normal MAX.

The numbers were chosen in a simulation on the six routes; plan, variants and costs:
`docs/superpowers/plans/2026-12-23-exit-slowdown.md`.

**Known limits.** An exit that is neither signalled, nor on the map, nor narrowing is slowed no earlier than
before. A ramp the map match misses ends step 1 at 60 m, and MAX goes up until the curve cap or the limit arrives.
A match that returns to the main road on a real ramp lifts MAX to the road MAX, as before.

## MAX on ramps

**Why (2026-12-24, routes 5cb, 5e7, 5e9, 5eb, 5ef, 5f0, 5f2; user: "MAX on ramps from 46 to 60").** A ramp has
one or two lanes, so the lane guess is 40 and MAX 46. 95 of 192 gas presses came at MAX 46 or lower, 68 of
them on ramps, and with MAX 46 on a ramp the car was above 50 km/h 54 % of the time. Curves stay with the
curve cap, which passed its road check on 5f2.

`exit_slow.OnRamp` (pure, like `ExitSlow`) says whether the car is on a ramp; `max_rule.compute_max` then
raises a road MAX that comes from a `VISION` limit of 40 or more to at least `RAMP_MAX_KPH = 60`, without an
offset on top. The label stays `VISION`, so a lead above 63 km/h is followed above it. The exit MAX and a
curve cap are compared with the raised value as usual: a cap of 59 wins as `CURVE`, 60 does not.

- **Starts** with two map queries in a row (`RAMP_START_QUERIES`) on a `motorway_link` or `trunk_link` at most
  15 m away, so a single wrong fix does nothing. In exit step 2 one is enough.
- **Ends at once** with a fresh match of any class other than `motorway`, `trunk` and their links, also in
  exit step 2: the car is on an ordinary road, often before a turn.
- **Otherwise ends 10 s after the last ramp match** (`RAMP_END_S`): on a fast road, with no match or no GPS.
  That gives the road limit time to rise at a merge, and a gap in the match does not flicker. With no GPS the
  last context still counts for 2 s, so 60 lasts up to about 12 s after the last fix.
- **Not raised:** a limit of 30 (one lane, MAX 35), an `OSM` limit, a limit while a YOLO sign value is active
  (`yolo_speed >= 30`), and any road that is not a motorway or trunk ramp: two-lane streets keep 46, and so do
  `primary_link` and below (short slip roads at junctions).
- `rampMax` is true on the ticks where this raised the road MAX (also when a curve cap below then wins).
  `roadLimit`, `speedLimit`, `safetyCap`, `roadLabel` and `descent` never depend on it. The planner eases
  down from 60 as from any MAX.

**Cost, measured** in a closed-loop simulation of the rule on 70 ramp stretches of the seven drives (no lead
cars, run 20 s past the last ramp match; about 14 are short passes where nothing changes), before -> after:
a_y p50 / p90 1.58 / 2.25 -> 1.73 / 2.39 m/s²; stretches above 2.0: 16 -> 21, above 2.5: 5 -> 6 (the five
are turns below 32 km/h); braking harder than 1.2 m/s²: 11 -> 12, harder than 1.5: 2 -> 5, worst -1.80 in
both; 376 s saved. The end of the ramp decides most of it: a plain 3 s hold gave a_y 4.16 at 55 km/h at a
turn right after a ramp and 12 merges where the car first slowed by more than 3 km/h (4 before); ending at
once on a slower road and holding 10 s otherwise gives 2.98 and 5.

**Known limits.**
- **A queue at the end of a ramp** is met at 60 instead of 46. Seven drives had four stops on ramps, all
  braked by the driver, the hardest -2.2 to -3.2 m/s². The driver brakes as before, from a higher speed.
- **A turn right after the ramp** is met faster (5eb +525: 46 instead of 39 km/h, a_y 2.98 instead of 2.10).
  The curve cap sees such a turn about 1 s before it.
- **A second curve on an S-shaped ramp:** the car speeds up between the curves and the camera's cap comes late
  (5eb +1064, 77 -> 34 in about 2 s): a_y from 2.03 at 46 km/h to 2.79 at 53 km/h, against 1.70 to 1.96 with
  MAX 46, depending on where the simulated run starts (4, 8 or 14 s before the ramp).
- **A way tagged wrongly** as a ramp for its whole length gets 60 on a two-lane road; only single wrong fixes
  are filtered.
- **Posted limits:** many ramps are signed 40 or lower. The map carries 30 on 2 of the 58 raised stretches (175 s) and
  40 for 13 s, and the OSM gate does not trust these in China. User's decision 2026-12-24: 60.
- A road limit still held from a YOLO sign after the sign value timed out counts as the guess (YOLO is never
  assigned today).
- **MAX dips to 46 inside a ramp** for 1 to 7 s where the map tags a short piece of it as an ordinary road
  (`tertiary`, `primary`): 14 times in the seven drives, always at the same places (S20 to 龙东大道, 杨高中路,
  申江路, 津行路). The price of ending at once on a slower road.
- GPS loss next to a ramp did not occur in the seven drives: those rules rest on unit tests.

## Curve speed ownership on 1.0

openpilot 1.0 added `CurveSpeed` to the e2e candidate (-0.5 m/s² at a_y >= 2.8 within
6 s). Layer contract: speedlimitd owns vEgo / a_y, so by default the two curve caps
above are the only curve slow-down and `CurveSpeed` is switched off through the
catpilot hook `planner.curve_speed_enabled`. The Driving-panel toggle **Curve Speed
(speedlimitd)** (`CurveSpeedEnabled`, `ui.vehicle_settings` row in `ui_overlay.py`)
hands curves back to upstream:

| Toggle | Daemon (`speedlimitd.py`) | `planner_hook.on_curve_speed_enabled` |
|---|---|---|
| ON (default) | vision curve cap + reactive a_y cap run; publishes `curveCaps: true` | returns `False` (CurveSpeed off), but only while the daemon pid is alive and a `speedLimitState` newer than 3 s says `curveCaps: true` |
| OFF | `curvature_cap` forced to 0 at once (no release ramp), reactive threshold 0; publishes `curveCaps: false` | returns `enabled` (CurveSpeed on) |

The hook never acts on the toggle alone: a dead, hung, old (no `curveCaps` field) or
absent daemon, an unreadable param, or an exception leaves upstream's CurveSpeed on,
and the planner only honours an explicit `False`. Toggle changes overlap rather than
leave a gap: turning ON, CurveSpeed stays until the daemon (5 s param refresh) confirms its
caps; turning OFF, CurveSpeed returns within 1 s while the caps drop within 5 s. Either way
the planner takes the `min()` of its candidates, so an overlap is a slightly firmer slow-down,
never a missing one.

## Temporal accumulators

Vision is noisy, so nearly every input is debounced before it moves the limit:

- **Lane-count debounce.** Widening (UP) uses a **threshold-hold window** (Fix
  I1): a window opens while raw ≥3, tracks the *minimum* raw seen, and commits
  that minimum after a sustained 1.5 s (conservative — commits 3 on mixed 3/4);
  any raw ≤2 frame closes it, then it re-arms. Narrowing among wide counts
  (staying ≥3) keeps a directional debounce: **2 s window while curving, 5 s
  straight**. "Curving" = a raw curve cap within the last `CURVE_SEEN_S = 8 s`, not the held
  cap, so the cap's release cannot move the road limit. Replayed on 172 segments, 4, 6, 8, 10
  and 12 s all give the same lane counts and road limits.
- **Leaky narrow-band (≤2) accumulator.** Demotion *into* the narrow band uses a
  leaky integrator, not a single timer: `+dt` while raw ≤2, bleed
  `NARROW_DECAY·dt (0.5)` while raw ≥3, clamped `[0, NARROW_ACCUM_CAP = 3]`.
  Reaching `NARROW_CONFIRM_S = 3 s` commits `lane_count_stable = 2` (a fixed 2,
  not the min raw — the commit fires during the noisiest lane-loss frame). A
  committed widening zeroes the accumulator so a re-narrow needs a fresh 3 s.
- **Vision narrow cap** holds 1 s of stability (`vision_cap_stable`).
- **Curvature cap hold + release ramp.** 3 s hold, then +5 km/h per s, see
  [Curve caps](#curve-caps).
- **No display ladder.** The published limit is the fused value, applied at
  once (CN-ladder snapped, or rounded to 5 km/h under an OSM base). Transition
  shaping lives in `planner_hook`, which ramps the *enforced* ceiling — see
  below. One number for both the sign's step interval and the brake schedule
  causes brake spikes. Safety caps clamp the published limit down immediately.

## MAX rule (daemon)

`max_rule.py` (pure functions) turns the fused limit into the **MAX** the screen
shows and the planner targets; `speedlimitd.py` publishes it as `maxKph` (integer
km/h, 0 = nothing to show, use the manual value), `maxLabel` (`OSM` / `VISION` /
`EXIT` / `CURVE` / `MANUAL`) and `mode`.

- **speedlimitd mode:** road limit + offset (+15 % below 80 km/h, +10 % from 80,
  rounded half up; always applied). On a motorway or trunk ramp a `VISION` limit of 40 or more gives at
  least 60, no offset on top, still labelled `VISION` ([MAX on ramps](#max-on-ramps)). An exit MAX (60, no
  offset, see [Slowing down for exits](#slowing-down-for-exits)) below that replaces it, labelled `EXIT`; it does
  not touch the road limit. The curve cap (`safetyCap`, to 1 km/h) wins, labelled
  `CURVE`, when it is below that, or when there is no road limit. On limit 60 (MAX 69) a cap
  of 69 changes nothing and 68 shows CURVE 68, so during a curve MAX counts down in 1 km/h
  steps. It can move up by 1 and back, and the label can alternate while the cap sits at the
  road MAX.
- **manual mode:** MAX is the driver's own set speed (`maxKph` 0); only a curve cap
  below the set speed shows, as `CURVE`, in both modes.
- `safetyCapped` = the published label is `CURVE`.
- **Steadiness.** An `OSM` limit change applies at once. A `VISION` change, up or
  down, applies only after the raw value has stayed on one side of the applied value for
  `VISION_HOLD_S = 3.0 s` (`VisionHold`): a drop once it was continuously below (the
  highest raw seen in that window is applied), a rise once continuously above (the
  lowest); a staircase 80 -> 70 -> 60 applies 3.0 s after it first went below, and a
  flicker back to the applied value restarts the wait. The first value ever seen applies
  immediately. A hold of
  4.5 s removes 93 % of the VISION flickers that return within 5 s (routes 5a0-5ba) but is
  slow on the road; 3.0 s with the same-name guard (below) gives the same false-drop count
  as 4.5 s without it on 5a0-5bb (hold 2.5 / 3.0 / 3.5 / 4.5 s without a guard: 43 / 38 / 30 / 24 false drops).
- **Same-name guard.** A VISION *drop* is ignored while the matched road
  name (`last_road_name` from the OSM tile reader's matched way, published as `roadName`;
  no new subscription) is unchanged since the current limit was last seen on it (the last non-empty name that stayed steady for the hold while raw equals the applied limit), for at most
  `NAME_GUARD_S = 15 s` of continuous raw drop; after that it applies through the normal
  path. An empty name at either end, a name change, a rise and an OSM limit are not
  guarded. **Lane-change release** (user rule 2026-12-18): exits and ramps change the road
  name late but the driver signals first, so the EXIT-side blinker (`carState`, already
  subscribed: the right one in LHD traffic, the left one in RHD, by the stock `IsRhdDetected`
  param - read at start and every 30 s, missing = LHD; the other side is an ordinary lane
  change and does not release) seen at any time from 3 s before the raw drop first appeared until now (i.e.
  also any time during the 15 s guard, broader than "within 3 s" but only ever toward
  slowing) releases the
  guard and the drop applies through the normal 3 s hold. `speedLimitState.nameGuardRelease`
  says why a drop last got through (5 s): `lane_change` | `name_change` | `empty_name` |
  `expiry`. Data (5a0-5bd, 3 s window): about half of the lane-change releases were real
  drops (persisted >= 30 s); a 5 s window adds only false ones; `laneChangeState` is worse
  than the blinker (35 % real). `speedLimitState.nameGuard` is the seconds of guard left while it holds (0 =
  not holding). On route 5bb it blocked 6 of the 7 false 88 -> 46 drops (lane count 4 -> 2
  for 6-20 s on 杨高北路 / 金海路); on 5a0-5ba, at hold 3.0 s, it cut false drops >= 20 km/h (undone within 30 s) from 38 of
  78 to 24 of 61 - the count of hold 4.5 s without a guard (24 of 61). Only ~41 % of the
  blocked dips recovered within 15 s, so it is a delay more than a filter.
- **Drops** are gentle: the planner descends to a lower MAX at
  `CEIL_A_DOWN = 0.5` m/s², or 0.8 at an exit (below); curve caps are assigned directly. The same holds for
  every other transition that lowers an output that was above the set speed (stale
  state, heartbeat loss, a lead release): an
  output guard (`_guard_output`) anchors at the previous output and descends on the
  jerk-limited profile, never a one-tick step beyond what the car is doing: the held output is
  anchored at min(previous output, max(v_ego, target)), so a car below it is never let
  accelerate (curve / safety caps stay immediate). A switch to manual is not eased: the
  set speed becomes the current speed, the manual path uses it directly (and, if that seed
  reaches the planner a tick late, outputs v_ego for that tick, not the old target).
- `gs_osm` (expressway promote) keeps mapping to the `VISION` label.

## Enforcement (`planner_hook.on_v_cruise`)

The hook drains `speedLimitState` and returns the set speed the planner uses.
The daemon decides the MAX (see [MAX rule](#max-rule-daemon)); the hook only
follows it. Key rules:

- **Fresh state only.** One max-age, `STATE_MAX_AGE_S = 1.0` s from receipt. Stale,
  missing, or a payload without the MAX fields (older daemon) behaves as if
  speedlimitd were off: the set speed passes through unchanged.
- **Manual mode** is a passthrough. The only exception is a CURVE cap, which is
  assigned directly (`min(v_cruise, maxKph)`); a gas press suspends it.
- **speedlimitd mode** targets `maxKph` (already offset by the daemon). The output
  may be **raised above the driver's set speed** — the car drives up to MAX — but
  only while the card-process hook vouches that it keeps the set speed at MAX: a
  fresh heartbeat on `speedlimit_seed_alive` (`HEARTBEAT_MAX_AGE_S = 1.0`). Without
  it the hook is lower-only (`min(v_cruise, ceiling)`), so a missing or crashed
  card hook can never make the car speed up. A raise never exceeds the stock
  set-speed range (`RAISE_MAX_KPH = 145`).
- **Jerk-limited ceiling.** The enforced target does not jump between limits.
  `_ceiling_ms` slides toward MAX (`maxKph`) under a trapezoidal acceleration
  profile (`_advance_ceiling`), so both its value and its slope stay continuous
  and it arrives with zero slope. Descent `CEIL_A_DOWN = 0.5` m/s² at
  `CEIL_J_DOWN = 0.5` m/s³ (~24 s for 80 → 40). Setpoint *gap* is what drives
  DCC deceleration on this car (corr +0.746), so a step in the target is a
  brake spike.

  **Only the descent is shaped.** A rising MAX is applied at once; DCC's own
  ~+0.5 m/s² envelope shapes the acceleration from there, and ramping the rise
  would only delay it. A safety cap lifts on the tick the curve ends, instead of
  holding the car down while a ramp catches up.

  The stop budget is measured against the error remaining **after** the tick's
  travel (`|err| - |rate|·dt`). The textbook `sqrt(2·j·|err|)` is optimistic by
  one tick and the shortfall compounds: with it, on 88 → 46, the ceiling lands
  still carrying −0.15 m/s², a 6× jerk violation on the final tick — the same
  spike, relocated to the end of the ramp. On overshoot the value is pinned to
  the target and the slope bleeds out over the following ticks rather than
  being zeroed outright, for the same reason.

  Between anchors (below) the ceiling is a **pure function of the limit
  history**: it does not read `v_ego` or `v_cruise`, so a given limit change
  always produces the same trajectory. It keeps advancing while the gas is pressed (the gas press only
  suspends the output), and it survives a `road_id` change — resetting it
  there would reintroduce the jump. `_reset_all()` clears it, so the next valid
  limit is applied immediately rather than ramped from stale state.

  **Safety caps bypass the ramp** — `safetyCapped` assigns the target directly.
  A tightening curve cannot wait out a 24 s ramp. The descent rate is never above
  `COMFORT_BRAKE` (0.8), so a safety cap's own distance-aware profile is never gentler
  than the ramp and the two can never fight.

  **Published descent rate.** `descent` in `speedLimitState` (0.5, or 0.8 at an
  [exit](#slowing-down-for-exits)) sets the peak rate of the ramp and of the output guard, clamped to
  `CEIL_A_DOWN..CEIL_A_DOWN_MAX` (0.5..0.8). It counts only from a fresh state with a fresh
  heartbeat: a missing field (older daemon), a value that is not a finite number, stale state, no data and heartbeat
  loss all give 0.5. When the rate falls from 0.8 to 0.5 in the middle of a descent, the slope follows at the jerk
  limit (0.6 s); the output guard allows for the ceiling's own slope, or it would take that as a step and make the
  car's deceleration dip to 0.3.

  The descent rate is the comfort knob: 0.8 (= `COMFORT_BRAKE`) is too firm for
  an ordinary drop, and on route 45f the ramp is binding on real drops. The cost
  of 0.5 is overspeed distance: 80 → 40 (MAX 88 → 46) takes ~24 s / ~450 m, and
  120 → 40 (132 → 46) ~49 s / ~1.2 km. Do not lower it further without weighing
  that.

  **Descent anchor.** On the tick the target *drops*, the ceiling is clamped to
  `min(ceiling, max(v_ego, target))`. Without it every descent begins at the old
  MAX, and the ceiling spends seconds in dead air above the car before the cap
  reaches it and anything happens — on route 45f, ~20 s and ~300 m inside the 40
  zone with the car untouched for 80 → 40 at 55 km/h, and ~35 s for 100 → 30 at
  48 km/h.

  This is a step in the **cap**, not in the setpoint **gap**: clamping 88 → 55
  while the car is doing 55 leaves zero error, so there is nothing for DCC to
  react to. `max(v_ego, target)` keeps it from dragging a slower driver down and
  holding them there; `min` keeps it from ever handing out a *higher* cap.

  It fires only on the tick the target drops. Re-anchoring every tick would
  ratchet the cap down with a decelerating car. The pure-function property is
  given up only at the anchors: a fresh drop, a gas release, a switch from
  manual and a lead release. The bite delay on the route-45f drops is one tick,
  against 3.7–22.2 s without the anchor.

  **Gas release.** The ceiling keeps descending under the pedal. On the tick the
  pedal is released above the ceiling there is no hold floor: the ceiling
  re-anchors at `v_ego` and descends to MAX at `CEIL_A_DOWN`, so the car eases
  back instead of braking to MAX in one step. The same anchor is used when
  switching from manual back to speedlimitd while above MAX.
  Logged in `anchored`/`anchorFrom`/`anchorTo`.
- **Offset and curve caps.** The offset (+15 % below 80 km/h, +10 % from 80) is
  applied by the daemon (`max_rule.offset_percent`), not here. A CURVE MAX or a
  `safetyCapped` tick is assigned directly, immediately, with no ramp.
- **Gas override.** `carState.gasPressed` suspends enforcement (all sources, incl.
  safety caps) and returns the set speed unchanged.
- **Lead override (VISION only).** A faster car ahead is a hint that a guessed
  limit is too low. When the MAX label is `VISION` (not a safety cap) and the lead
  is above MAX (enter at ×1.05, stay at ×1.00), the car may follow it above MAX —
  never faster than the lead's **last** speed (decision C), held through the
  override hold, bounded by the daemon's `safetyCap` when > 0. `OSM`, `EXIT` and `MANUAL`
  MAX are hard limits and `CURVE` is a safety cap: none can be overridden, and a
  fast lead never lifts a curve/reactive cap (route 2fd). Debounce: ON after
  `LEAD_OVERRIDE_ENTER_S = 0.5` s of continuous qualifying ticks, OFF
  `LEAD_OVERRIDE_HOLD_S = 1.0` s after the last. On release the ceiling re-anchors
  once at `min(held output, max(v_ego, MAX))` and descends to MAX at `CEIL_A_DOWN`.
  A safety-capped tick or a gas press clears it at once. A payload without
  `safetyCap` fails closed (nothing qualifies). Without the heartbeat the override
  output is also bounded by the set speed. The lead is read from `leadOne.present`.
- **Mode** (`speedlimitd` / `manual`) is sticky and starts in speedlimitd on each
  onroad session in China, in manual elsewhere (below). It changes only on an explicit command: UI MAX-box tap (`set_mode`
  on `speedlimit_mode_cmd_ui`), short steering-wheel RESUME (`toggle_confirm` on
  `speedlimit_cmd_car`), or a stalk +/- press in speedlimitd mode (card hook,
  `set_mode` manual on `speedlimit_mode_cmd_car`). Changes are debounced 1 s and never
  happen on a limit change or disengage. A daemon restart within the same onroad
  session restores the mode (persisted with the session id). **Start mode outside
  China: manual** (user, 2026-12-30), because no limit source works there (see
  [Per-country speed tables](#per-country-speed-tables)). The first fix of a drive
  stores the country in `LastCountry`; the next drive starts from it, before any fix.
  When the first fix shows another country and the driver has not changed the mode in
  this session, the daemon switches to manual once, as a tap would. A missing file
  counts as China, and the daemon never switches to speedlimitd by itself, so coming
  back to China takes effect on the next drive. A switch to manual starts at the current speed (user, 2026-12-17): in
  speedlimitd mode, while engaged, the card hook keeps openpilot's set speed equal to
  MAX; on a tap / RESUME (the daemon reports manual with a newer `maxSeq`) it seeds
  vEgo, rounded to the display unit, once; on a stalk press it seeds vEgo before the
  stock step (vEgo 90 + press = 91) and then asks for manual. Not while disengaged (the
  stock box would show MAX as set) and not when cruise is unavailable; only a set speed
  inside the stock range counts as a driver change (DSC off sets 255).

**Safety-cap bound.** The daemon publishes `safetyCap`, the
lowest safety-class candidate, even when a guessed limit is lower than it. With
`safetyCap` > 0 the ceiling is clamped to it once (`_ceiling_ms = cap`, rate 0)
and the output never exceeds it (immediately), including on the lead
override path. Telemetry `safetyBound` marks those ticks. A missing field or 0
leaves the path unchanged (the override still fails closed).

### Enforcement telemetry (`speedLimitEnforce` topic)

`speedLimitState` describes what the **limit** is, not what the planner does
with it (the ceiling, the anchor, whether the cap even bound), and
`longitudinalPlan.aTarget` has lead-following mixed in. `on_v_cruise` therefore publishes one sample per tick on **every** path
(no gaps in the series), best-effort — a publish failure can never disturb
enforcement.

| field | meaning |
|-------|---------|
| `state` | `no_data` / `stale` / `manual` / `no_limit` / `gas` / `lead_override` (ON and qualifying) / `lead_hold` (ON, inside the 1 s hold) / `capped` / `raised` (output above the set speed, heartbeat fresh) / `not_binding` |
| `safetyBound` | True on a tick where the safety-cap bound moved the ceiling or lowered the output (False on every other tick, incl. gas / no_data); also True on `lead_override` / `lead_hold` ticks whose output the cap lowered below `v_cruise` |
| `leadKph` | `leadOne.vLead` in km/h when `present`, else 0.0 |
| `vEgo`, `vCruiseIn`, `vCruiseOut` | km/h; `capActive` = did the hook actually lower it |
| `limit`, `source`, `safetyCapped`, `safetyCap` | echo of the driving `speedLimitState` sample, so the series is self-contained (`safetyCapped` and `safetyCap` in speedlimitd mode only) |
| `target` | `maxKph` in speedlimitd mode, km/h — the ramp's destination; 0 in `manual`, `no_limit`, `stale` and `no_data` |
| `ceiling`, `ceilingRate` | the ramped cap (km/h) and its slope (m/s²) — jerk compliance is directly measurable |
| `anchored`, `anchorFrom`, `anchorTo` | one-tick anchor event; invisible otherwise |
| `maxKph`, `maxLabel`, `mode`, `raiseAllowed` | echo of the MAX the hook followed, and whether the card-hook heartbeat allowed a raise |

`bus_logger` discovers topics by scanning `/tmp/plugin_bus/` and re-scans
periodically, so this needs no registration — samples land in `pluginBusLog`
in the rlog.

## Hooks (from `plugin.json`)

| Hook | Module.function | Role |
|---|---|---|
| `planner.v_cruise` | `planner_hook.on_v_cruise` | Target MAX in speedlimitd mode (may raise above the set speed while the card-hook heartbeat is fresh; lower-only otherwise); curve cap only in manual mode |
| `planner.curve_speed_enabled` | `planner_hook.on_curve_speed_enabled` | Switch upstream's CurveSpeed off while this plugin's curve caps are confirmed running (see [Curve speed ownership on 1.0](#curve-speed-ownership-on-10)) |
| `car.v_cruise_update` | `cruise_hook.on_v_cruise_update` | Before the stock set-speed step: keep the set speed at MAX in speedlimitd mode, seed vEgo on a switch to manual, publish the `speedlimit_seed_alive` heartbeat |
| `car.v_cruise_updated` | `cruise_hook.on_v_cruise_updated` | After the stock step: notice a driver change of the set speed and ask the daemon for manual mode |
| `ui.vehicle_settings` | `ui_overlay.on_vehicle_settings` | Add the "Curve Speed (speedlimitd)" toggle to ui_mod's Driving panel |
| `ui.render_overlay` | `ui_overlay.on_render_overlay` | Draw the MAX source label and handle the MAX-box tap, only while longitudinal control is active (not LKA mode, not disengaged) |
| `ui.hud_set_speed_override` | `ui_overlay.on_hud_set_speed_override` | Put `maxKph` (display units) in the stock MAX box while cruise is set; stock otherwise |
| `device.health_check` | `planner_hook.on_health_check` | Report whether the `speedlimitd` process is alive; a warning only while onroad (`deviceState.started`), since the process is `only_onroad` |

The process itself (`speedlimitd`, `only_onroad`) is declared under
`processes`. No cereal subscription hook is needed: speedLimitState is on the plugin bus.

## MAX block (UI)

The stock MAX box is the one speed block. `ui_overlay.py`:

- **Number.** `ui.hud_set_speed_override` (called by the HUD only while cruise is set)
  returns `set_speed_text` = `maxKph` in display units (km/h, or mph converted and
  rounded) when `speedLimitState` is fresh and `maxKph > 0`; otherwise the stock
  set speed shows. `maxKph == 0` means "use the manual value".
- **Label.** `ui.render_overlay` (cruise set only) draws `maxLabel` (`OSM` / `VISION` / `EXIT` /
  `CURVE` / `MANUAL`) centred just under the box; in manual mode it reads `MANUAL` (or
  `CURVE` when a curve cap is the shown value).
- **Longitudinal not active** (user decisions 2026-12-18). MAX means nothing unless
  DCC / openpilot is controlling speed, so the box carries no speedlimitd
  information: the stock "-" (grey / dark grey, as before engagement), no label (no
  CURVE or any other source), no tap zone, and a tap publishes nothing (it falls
  through to the stock sidebar toggle). The mode cannot be switched there (RESUME is a plain
  resume on BMW in LKA / disengaged) and persists. Signal: `_long_active()` = `ui_state.engaged and
  carState.cruiseState.enabled`, true exactly while DCC / openpilot drives speed.
  It is false in **BMW LKA mode** (openpilot steers, DCC off, the driver owns
  speed), and when disengaged. It is not `carControl.longActive`, which also drops
  under a gas press (gasPressedOverride) where MAX must stay. Two cases:
  *cruise never set* (stock set speed unset): the HUD does not call the override
  hook and the stock box already shows "-"; *set speed left over* after a
  disengage or in LKA (stock keeps showing the last number): the override hook
  returns "-" with the stock disabled colors (`COLORS.GREY` / `DARK_GREY`), while
  state is fresh. Stale state stays fully stock.
- **Tap.** A tap released inside the box publishes
  `{'action': 'set_mode', 'mode': <opposite of the published mode>}` on
  `speedlimit_mode_cmd_ui` (this UI process is that topic's only publisher). The
  command is idempotent, so a double tap cannot flip back. The box is registered
  as an overlay zone so the tap does not toggle the sidebar.
- **Freshness.** One max-age, `STATE_MAX_AGE_S = 1.0` s, measured from the UI's
  receipt of the message. Stale or missing state: stock block, no label, taps
  ignored.
- **Geometry** mirrors `hud_renderer._draw_set_speed`: x = `rect.x + 60 +
  (172 - w) // 2`, y = `rect.y + 45`, w = 200 (metric) / 172 (imperial), h = 204.
  If the stock box moves, `_MAX_*` in `ui_overlay.py` must follow.

## `speedLimitState` telemetry (plugin bus dict, 5 Hz)

Published by `_sl_pub.send({...})`; this dict is the authoritative payload.
`cereal/slot0.capnp` is not part of it: it is the schema of the cereal message
(slot 0) used until 2026-05-26, kept to decode old rlogs. `plugin.json` does not
declare it, so it is not injected and slot 0 is free.

| Field | Meaning |
|---|---|
| `speedLimit` | fused limit (km/h, CN-ladder snapped, or rounded to 5 km/h when the OSM base is the source), before offset and VISION hold |
| `source` | winning source id: 1 = YOLO, 2 = base inference, 4 = safety cap |
| `confirmed` | mode as a bool (True = speedlimitd mode; sticky) |
| `mode` | the same as a word: `speedlimitd` or `manual` |
| `maxSeq` | +1 on every mode change (the card hook's acknowledgement) |
| `maxKph`, `maxLabel` | what the screen shows and the planner targets, see [MAX rule](#max-rule-daemon) (0 / `MANUAL` = nothing to show) |
| `exitPhase` | the exit rule: 0 = none, 1 = easing on the main road, 2 = on the ramp (see [Slowing down for exits](#slowing-down-for-exits)) |
| `exitWhy` | what holds it (`map`, `camera`, `ramp`), or what ended it last (`''` = nothing yet) |
| `descent` | the peak rate (m/s²) at which the planner descends to a lower MAX: 0.5, or 0.8 at an exit |
| `rampMax` | the ramp floor raised the road MAX to 60 (see [MAX on ramps](#max-on-ramps)) |
| `roadLimit`, `roadLabel` | the road limit after the VISION hold, without offset, exit MAX or curve cap, and its label (`OSM` / `VISION`) |
| `nameGuard` | seconds of same-name guard left on a VISION drop (0 = not holding) |
| `nameGuardRelease` | why the guard last let a drop through (shown for 5 s): `lane_change`, `name_change`, `empty_name`, `expiry` |
| `curveCaps` | this daemon's curve caps are running (`CurveSpeedEnabled`); `planner.curve_speed_enabled` keys on it |
| `confidence` | winning candidate's confidence (0–1) |
| `inferenceMode` | `'osm'` (OSM maxspeed base), `'gs_osm'` (expressway promote), or `'lane_count'` |
| `yoloSpeed` | YOLO reading (km/h; placeholder, 0) |
| `inferredSpeed` | base limit (OSM, G/S or lane count, after the ≤2-lane cap), before the curve caps (km/h) |
| `highwayType` | ref-derived class (`motorway`/`trunk`/`''`) |
| `osmHwType` | OSM `highway=*` class from offline_hw tiles |
| `wayRef` | matched OSM ref (e.g. `G2`) |
| `roadName` | matched OSM road name |
| `laneCount` | `lane_count_stable` (debounced) |
| `curvatureCap` | proactive curve cap as a sign value: snapped (km/h, 0 = none); the enforced value is `safetyCap` / `maxKph` |
| `safetyCapped` | a curve / reactive cap is the MAX (`maxLabel` is `CURVE`) |
| `safetyCap` | lowest safety-class candidate to 1 km/h, not snapped (0 = none), published even when a guessed limit is lower; bounds the hook's output, lead override included |
| `reactCapEngaged` | reactive a_y cap engaged |
| `reactCap` | reactive cap value (km/h, 0 = off) |
| `reactLatAccel` | filtered measured `|a_y|` (m/s²) |
| `osmSpeedLimit` | held OSM maxspeed (km/h, 0 = none held), published every tick whatever the toggle; not cleared when it goes stale, see `osmRejectReason` |
| `osmTilesMissing` | no offline_hw tile file for the current area |
| `osmTrusted` | `_osm_gate` verdict — whether `osmSpeedLimit` is driving the base inference |
| `osmRejectReason` | `''｜disabled｜no_data｜stale｜not_gs｜low_value` — why the gate rejected it, when it did |

## Configuration

Params are files in the plugin's `data/` dir (runtime
`/data/plugins-runtime/speedlimitd/data/`), read via `config.read_plugin_param`;
`_read_params` (the two lateral-accel params, `CurveSpeedEnabled` and `OsmDataIntegration`)
re-reads every 5 s so a UI change applies without a
restart.

| Param | Default | Note |
|---|---|---|
| `MapdCurveTargetLatAccel` | `1.8` (also for a stored `0`) | Proactive vision curve-cap target a_y (m/s²), clamp [1.0, 3.0]; up to 0.2 more on tighter curves, see [Curve caps](#curve-caps). Set by Connect-on-Device's "Curve Comfort" tile (1.5 / 1.8 / 2.0) |
| `MapdReactLatAccel` | `2.5` | Reactive measured-a_y threshold (m/s²), clamp [1.8, 3.0]; **0 disables** the reactive cap. No UI |
| `CurveSpeedEnabled` | `1` (only an explicit `0` is off) | Driving-panel toggle "Curve Speed (speedlimitd)" (openpilot 1.0): ON = both curve caps run and upstream's CurveSpeed is neutralised; OFF = both caps off, upstream CurveSpeed is the only curve slow-down. See [Curve speed ownership on 1.0](#curve-speed-ownership-on-10) |
| `OsmDataIntegration` | `'0'` (China) / `'1'` (elsewhere), region-resolved once on first GPS fix | Use OSM `maxspeed` as the base speed source when fresh — see [OSM Data Integration](#osm-data-integration-opportunistic-base-source) |
| `OsmTilesMissing` | daemon-written only, no default file | Last `OsmTileReader.tile_missing` reading; consumed by ui_mod's Driving-panel warning, not read back by speedlimitd |
| `SessionMode` | daemon-written only, no default file | JSON `{session, mode}`: the mode of this onroad session, so that a daemon restart keeps it |
| `LastCountry` | daemon-written only, no default file | `cn`, `de`, `au` or `other`: the country of the last first fix, for the next drive's start mode |

The two lateral-accel params keep a legacy `Mapd` prefix: they tune the vision
and reactive curve caps only, and renaming them would orphan the values already
stored on devices.

The whole plugin is enabled/disabled from **Settings → Plugins** (framework
toggle), not a param.

## Per-country speed tables

`speed_tables/*.toml` — `cn` (China, GB 5768), `de` (Germany, StVO), `au`
(Australia). Selected by GPS `bbox` (`country_from_gps`); default is China. Each
holds `urban`/`nonurban` road-class → `{multi, single}` limits (`single` is not
read), a `default_fallback` and the country `bbox`.

**The tables alone do not make another country work.** They are read only in G/S
mode, and the rest of the logic is Chinese everywhere: the lane-count ladder
(30/40/60/80), the display ladder and the G/S ref grammar. Outside China a
`motorway` way gets city context, so its limit is the urban `trunk` value (a
German A9 with four lanes: 70, published as 60), and without tiles, which are
published for China only, every road gets the lane-count ladder, at most 80. Only
a posted OSM limit gives the right number there. A new country needs a TOML and
these parts made country-dependent.

Only `cn` is road-validated (Shanghai). `de` and `au` have never been driven —
treat them as starting points, not tuned configurations, and say so if anyone
reports behavior there.

## Known modelV2 limitations

- **Ghost lane lines on parallel carriageways.** On roads running beside a
  parallel carriageway the model can hallucinate extra lane lines, over-counting
  lanes and briefly showing a too-high limit (false 80s). These are accepted
  modelV2 artifacts pending a better model: a post-narrow ceiling would guard
  against them, but it holds the limit down after real exits.
- **Edge-lane vs middle-lane counts.** From an edge lane the far side of the
  road is hard to see, so the raw count under-reads; the edge boost compensates
  but only from a base of 3 lines, so a sustained edge-lane misread (base 2 for
  ≥3 s) on an ordinary wide road still gives a spurious 40 — an accepted trade
  for the counter reporting what vision actually sees on narrow roads, damped by
  the 3 s narrow accumulator and the VISION hold. On an expressway it does not
  release a 100/120 G/S hold while the tile reader still matches the G/S way
  (see *Narrow section* above).
- **Stacked/elevated OSM geometry.** Offline tiles carry no layer/bridge/
  altitude, so the matched way flickers among vertically-stacked roads; this is
  exactly why ordinary-road inference is lane-count-first and OSM road-type is
  trusted only for sticky G/S expressways.
