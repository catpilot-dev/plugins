# Pace Lift

Speeds the car up toward the planner's speed target when the driving model is
slower than it. Strength follows Driving Personality: strongest on Aggressive,
off on Relaxed. While the toggle is on it also replaces openpilot's own
AccelBoost, so the two never stack.

Design: `docs/superpowers/specs/2026-11-19-pace-lift-design.md`.

## What it does

The planner hook `planner.e2e_accel` hands this plugin the e2e accel ask. The
plugin adds a small, rate-limited lift to it and returns the sum. Nothing else
changes: the MPC, the cruise candidate, speedlimitd's target and the BMW DCC
law are untouched, and the planner still takes the minimum of its candidates.

Since openpilot 1.0 there is no experimental mode: e2e is always a planner
candidate, and the lift runs whenever openpilot drives the longitudinal axis
(`carControl.longActive`).

### No stacking with AccelBoost

openpilot 1.0's AccelBoost lifts the same open-road acceleration (standard
+0.15 m/s2 and +10 %, aggressive +0.3 m/s2 and +20 %). The hook
`planner.accel_boost_enabled` returns False while `PaceLiftEnabled` is `1`, so
the planner drops AccelBoost and the lift is the only one. The bypass follows the
toggle, not the gates, so AccelBoost does not flick back on whenever a gate
trips. Fail-safe: the planner honours only an explicit False. Toggle off or
unreadable, plugin disabled or not loaded, or a lift call that raised in the
last cycle all leave AccelBoost on.

### The law (`lift.py`)

    gap    = v_cruise - v_ego                        (m/s)
    target = strength * ramp(gap, 1..4 m/s) * ramp(v_ego, 13.89..16.67 m/s)

`v_cruise` is the planner's speed target after the `planner.v_cruise` hook
(speedlimitd's cap, or the set speed). The speed ramp fades the lift in over
50-60 km/h.

Strength by personality: Aggressive 0.40, Standard 0.20, Relaxed 0.0 m/s2
(unknown personality 0.0).

### Gates

Hard resets (output = the ask, lift state = 0, same tick): `disabled`, `off`
(`carControl.longActive` false: not engaged, or longitudinal overridden), `gas`, `brake`, `standstill`, `stop` (model
shouldStop), `ask_decel` (ask at or below -0.10 m/s2), `no_model` (short or
non-finite inputs, including a_cruise).

Soft gates (target 0, the lift falls at up to 1.0 m/s3), first match reported:
`plan_decel` (model plan drops more than 2 m/s below v_ego within 6 s), `curve`
(planned lateral accel 1.5 m/s2 or more within 6 s), `lead_gap` (lead closer
than T_FOLLOW * v + 6 m + 0.5 s * v; T_FOLLOW 1.25 / 1.45 / 1.45 s), `lead_closing`
(lead closing faster than 0.5 m/s), `none_needed` (the ramps give 0).

Lead hysteresis: a tripped `lead_gap` clears only at T_FOLLOW * v + 6 m + 0.8 s * v;
a tripped `lead_closing` clears only when the closing speed is under 0.2 m/s.
Both latches reset when there is no lead. After any soft gate trips, the target
stays 0 until no soft gate has tripped for 2.0 s (hard resets are never delayed).

### Bounds and rates

- The lift state is clamped to strength * ramp(ask, -0.10..0 m/s2) on every
  tick, so a model easing off cuts the lift at once.
- Rise at most 0.25 m/s3, fall at most 1.0 m/s3; dt comes from a monotonic
  clock, clamped 0 to 0.2 s.
- output = max(a_e2e, min(a_e2e + lift, a_cruise)): never lowers the ask,
  never pushes above the cruise candidate.

## Params

Plugin data dir (`PLUGINS_RUNTIME_DIR/pace_lift/data/`), re-read at most once a
second, so a change applies within 1 s, also while driving.

| Param | Type | Default | Meaning |
|---|---|---|---|
| `PaceLiftEnabled` | bool | false | off by default; only an explicit `1` turns the lift on (Driving panel toggle "Pace Lift"). A missing or empty value counts as off |
| `PaceLiftAggressive` | string | `0.40` | strength on Aggressive, parsed as float, clamped 0 to 0.6 |
| `PaceLiftStandard` | string | `0.20` | strength on Standard, same parsing |

Bad or missing strength values fall back to the defaults. A param read that
fails for any reason other than a missing file counts as disabled.

## Telemetry

Every call publishes `paceLift` on the plugin bus (lands in `pluginBusLog`):
`aIn`, `aOut`, `lift`, `target`, `gap`, `strength`, `gate`. Publishing never
raises.

## Way back

- From the car: the Driving panel's Pace Lift toggle, or Relaxed personality.
- On the device: a `.disabled` marker in the plugin dir.
