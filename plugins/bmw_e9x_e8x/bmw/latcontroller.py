"""BMW E9x/E8x lateral controller — Direct Tracking of controlsd's desired curvature.

Hook target for controls.lat_controller_init (plugin.json): always patches
lac.update with this controller; it depends on no other plugin.

The law, its formulas, constants, evidence and failed experiments are in
LATERAL_CONTROLLER.md; comments here cite its sections as doc: "title".

WARNING: this controller never gives up in a turn. Never drain torque here to
limit lateral acceleration (doc: "P gain and authority cap").

WARNING: the plugin registry loads this file under its canonical name. Never
import it as `bmw.latcontroller` from other modules: a second module instance
would carry its own state dict.
"""
import os
import sys
from collections import deque

# Needed for `from bmw.values import ...` whatever the load order (this file lives in bmw/).
_PLUGIN_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _PLUGIN_DIR not in sys.path:
  sys.path.insert(0, _PLUGIN_DIR)

import numpy as np

# doc: "Low-speed gain and the two speeds"
V_GAIN_FLOOR = 2.778  # m/s (10 km/h): gain reference speed floor

# doc: "LKA speed band"
LKA_MAX_V = 8.5  # m/s (30 km/h): lower edge of the blend band; DCC cannot engage below it
LKA_BLEND_V = 12.0  # m/s (43 km/h): upper edge of the blend band
UNWIND_STEP_GAIN = 3.0  # step-cap multiplier while shedding torque (doc: "Step cap")


def gain_reference_speed(v_true):
  """Speed the torque parameters (gains and caps) reference; identity above V_GAIN_FLOOR."""
  return max(float(v_true), V_GAIN_FLOOR)


# doc: "Lateral Damping"
DAMP_LEVELS = (0.0, 0.25, 0.5, 1.0)  # fractions of DAMP_TD_MAX: Off / Low / Medium / High; never above 1.0

DAMP_GATE_KAPPA = [0.0005, 0.001]  # 1/m, on low-passed |desired|: gate 0 up to [0], 1 from [1] on
DAMP_GATE_TAU_S = 1.0  # s: low-pass of |desired|


def _damping_level():
  """Lateral Damping level, 0..3 (index into DAMP_LEVELS), from data/LateralDamping (written by register.py). A missing,
  unreadable, unparsable or out-of-range value is 0 (Off). Read once per engagement, never per tick."""
  try:
    with open(os.path.join(_PLUGIN_DIR, 'data', 'LateralDamping')) as f:
      txt = f.read().strip()
    level = int(txt)
  except (OSError, ValueError):
    return 0
  return level if 0 <= level < len(DAMP_LEVELS) else 0


def _damping_gated():
  """Hidden switch data/LateralDampingGate (no UI): '0' = ungated damping; an absent, unreadable or any other value =
  gated. Read once per engagement, like the level."""
  try:
    with open(os.path.join(_PLUGIN_DIR, 'data', 'LateralDampingGate')) as f:
      return f.read().strip() != '0'
  except (OSError, ValueError):  # ValueError: undecodable bytes; update() must never raise here
    return True


def curve_ff_nm(a_ref):
  """Steady curve torque (Nm) for a reference lateral accel a_ref (m/s^2, + = right)."""
  mag = max(abs(float(a_ref)) - CF_AY0, 0.0)
  return float(np.clip(CF_GAIN * np.sign(a_ref) * mag, -CF_MAX_NM, CF_MAX_NM))

# doc: "Timing". Fixed: never derive it from lat_delay.
CONTROL_HORIZON_S = 0.65  # s: cadence and ramp spread are each half of it

# doc: "Curve feed-forward". Keep it below the measured need, so P never has to fight it.
CF_AY0 = 0.2  # m/s^2: deadband on a_ref
CF_GAIN = 1.4  # Nm per m/s^2 beyond the deadband
CF_MAX_NM = 2.0  # Nm: cap


def on_lat_controller_init(result, lac, CP):
  """Install the Direct Tracking controller as lac.update. Returns result unchanged.

  update() returns (-torque fraction, 0.0, pid_log): deviceMotion ticks (20 Hz) compute
  the demand and, every ACTION_CADENCE_TICKS while active, a decision; CAN ticks
  (100 Hz) ramp the torque to it. Inactive: torque, target and ramp are zero, so each
  engagement ramps from 0.
  """
  import math
  from openpilot.cereal import log
  from openpilot.cereal import messaging
  from bmw.values import CarControllerParams as CCP
  from bmw.takeup import SignGuard, ContactLearner, FreePlayTakeUp

  # doc: "Timing"
  DT_DEVICE_MOTION = 0.05  # s: one deviceMotion tick
  DT_CAN_TICK = 0.01  # s: one CAN tick (100 Hz)
  ACTION_CADENCE_TICKS = max(1, round(0.5 * CONTROL_HORIZON_S / DT_DEVICE_MOTION))
  SPREAD_FRAMES = ACTION_CADENCE_TICKS * round(DT_DEVICE_MOTION / DT_CAN_TICK)
  # doc: "P gain and authority cap"
  T_CAP_BASE_NM = 2.0  # Nm: cap on a straight
  T_CAP_SLOPE_BASE = 1.0  # -: t_cap and P gain, times kappa_scale * v^2
  T_CAP_SCALE_KAPPA = [0.001, 0.01, 0.02]  # 1/m: |kappa_ref| breakpoints
  T_CAP_SCALE_BP    = [1.5, 2.5, 3.0]  # -: scale on T_CAP_SLOPE_BASE

  # doc: "Step cap"
  STEP_MAX_V  = [15.0, 28.0]  # m/s: gain reference speed breakpoints
  STEP_MAX_BP = [0.10, 0.05]  # torque fraction per decision; [0] is the cap in lane changes
  # doc: "Lane changes"
  LANE_CHANGE_STATES = ('laneChangeStarting', 'laneChangeFinishing')  # drivingModelData.meta
  YAW_PRED_TICKS = 6  # deviceMotion ticks (0.3 s = wheel -> yaw lag)
  YAW_PRED_SR = 25.0  # wheel deg per front-wheel deg, incl. understeer

  # doc: "Lateral Damping"
  DAMP_TD_MAX = 0.20  # s: derivative time of the High level (largest sim-safe value)
  DAMP_TAU_S = 0.15  # s: low-pass of the wheel rate

  # doc: "Relax-dwell"
  RELAX_DWELL_TICKS = 20  # deviceMotion ticks (1.0 s)
  RELAX_DWELL_KAPPA = 0.010  # 1/m: |kappa_meas| of a deep curve

  L = float(CP.wheelbase)  # wheelbase (m), kappa <-> delta

  _sm = messaging.SubMaster(['deviceMotion', 'drivingModelData'])
  _learner = ContactLearner()

  state = {
    'torque': 0.0,  # commanded torque fraction, + = right
    'target_frac': 0.0,  # last decision, torque fraction
    'ramp_step': 0.0,  # torque fraction per CAN tick
    'ramp_frames': 0,  # CAN ticks left in the ramp
    'tick_count': ACTION_CADENCE_TICKS,  # deviceMotion ticks since the last decision; primed
    'action': 'init',  # debug label, LATERAL_CONTROLLER.md §8
    'delta_err': 0.0,  # front-wheel-angle error (rad)
    'lat_pub': None,
    'desired': 0.0, 'measured': 0.0,
    'relax_ticks': 0,  # deviceMotion ticks of overshoot-side error in a deep curve
    'was_active': False,  # for the engagement edge
    'guard': SignGuard(),
    'learner': _learner,
    'takeup': FreePlayTakeUp(_learner, CCP.STEER_MAX),
    'tu_resume': 'init',  # decision label under 'take_up', restored when it ends
    'tu_demand': 0.0,  # last decision's target before STEP_MAX (take-up size gate)
    'a_ref': 0.0,  # reference lateral accel (m/s^2)
    'ff_nm': 0.0,  # curve feed-forward (Nm)
    'demand_nm': 0.0,  # what the decision targets (Nm)
    'lane_change': False,  # model runs a lane change (LANE_CHANGE_STATES)
    'wheel_hist': deque(maxlen=YAW_PRED_TICKS + 1),  # wheel angle (deg), last deviceMotion ticks
    'kappa_pred': 0.0,  # yaw predictor, 1/m
    'damp_on': False,  # level > 0; latched at the engagement edge
    'damp_level': 0,  # selector level 0..3; latched
    'damp_td': 0.0,  # its derivative time (s)
    'damp_prev': None,  # previous tick's front-wheel angle (rad, + = right)
    'omega_fw_f': 0.0,  # low-passed front-wheel angle rate (rad/s, + = right)
    'd_nm': 0.0,  # damping torque in the demand (Nm)
    'damp_gated': True,  # curvature gate on; latched
    'damp_kappa_g': 0.0,  # gate input: low-passed |desired| (1/m)
    'damp_gate': 0.0,  # damping scale 0..1
  }
  DAMP_ALPHA = DT_DEVICE_MOTION / (DAMP_TAU_S + DT_DEVICE_MOTION)
  DAMP_GATE_ALPHA = DT_DEVICE_MOTION / (DAMP_GATE_TAU_S + DT_DEVICE_MOTION)

  def update(active, CS, VM, params, steer_limited_by_safety, desired_curvature, curvature_limited, lat_delay):
    pid_log = log.ControlsState.LateralTorqueState.new_message()
    pid_log.version = 11

    # Engagement edge: the guard starts uncommitted; the damping level and gate switch are latched.
    if active and not state['was_active']:
      state['guard'].reset()
      state['damp_level'] = _damping_level()
      state['damp_td'] = DAMP_TD_MAX * DAMP_LEVELS[state['damp_level']]
      state['damp_on'] = state['damp_td'] > 0.0
      state['damp_gated'] = _damping_gated()
      state['damp_kappa_g'] = abs(float(desired_curvature))    # this call's reference (state['desired'] is refreshed below)
      state['damp_prev'] = None
      state['omega_fw_f'] = 0.0
    elif not active:
      # Inactive: zero the state so the next engagement ramps from 0, not from torque the rack never received.
      state.update(torque=0.0, target_frac=0.0, ramp_step=0.0, ramp_frames=0)
      state['takeup'].reset()
      if state['action'] == 'take_up':
        state['action'] = state['tu_resume']
    state['was_active'] = active

    # getattr: CS is a stub in some test paths. steeringAngleDeg (+ = LEFT) carries a constant alignment
    # offset: use differences only.
    _angle = float(getattr(CS, 'steeringAngleDeg', 0.0))
    _gap = float(getattr(CS, 'steeringAngleOffsetDeg', 0.0))
    _rate = float(getattr(CS, 'steeringRateDeg', 0.0))
    _pressed = bool(getattr(CS, 'steeringPressed', False))

    _sm.update(0)
    lp = _sm['deviceMotion']
    motion_updated = _sm.updated['deviceMotion']

    if motion_updated:
      # No filtering here: this controller tracks the reference faithfully.
      state['desired'] = float(desired_curvature)

      # Two speeds: v_true for the measurement and a_ref, v (floored) for gains and caps. Never swap them
      # (doc: "Low-speed gain and the two speeds").
      v_true = max(float(lp.velocityDevice.x) if _sm.seen['deviceMotion'] else CS.vEgo, 1.0)
      v = gain_reference_speed(v_true)
      state['measured'] = float(lp.angularVelocityDevice.z) / v_true

      # Lane change: gates the step cap and the yaw predictor.
      state['lane_change'] = bool(
        _sm.seen['drivingModelData']
        and str(_sm['drivingModelData'].meta.laneChangeState) in LANE_CHANGE_STATES)
      _hist = state['wheel_hist']
      _hist.append(_angle)
      state['kappa_pred'] = 0.0
      if state['lane_change'] and len(_hist) == _hist.maxlen:
        # angle + = left, kappa + = right.
        state['kappa_pred'] = -math.radians(_hist[-1] - _hist[0]) / (YAW_PRED_SR * L)

      # Front-wheel-angle error (rear-axle bicycle model).
      delta_des = math.atan(state['desired'] * L)
      delta_meas = math.atan((state['measured'] + state['kappa_pred']) * L)
      delta_err = delta_des - delta_meas
      state['delta_err'] = delta_err

      kappa_scale = float(np.interp(abs(state['desired']),
                                    T_CAP_SCALE_KAPPA, T_CAP_SCALE_BP))

      # Feed-forward from v_true: the floored speed would invent lateral accel at walking pace.
      a_ref = v_true * v_true * state['desired']
      state['a_ref'] = a_ref
      state['ff_nm'] = curve_ff_nm(a_ref)
      _p_nm = T_CAP_SLOPE_BASE * kappa_scale * v * v * delta_err

      state['demand_nm'] = state['ff_nm'] + _p_nm

      # Damping: in lane changes and below the LKA band only the output is off, the filter keeps tracking.
      state['d_nm'] = 0.0
      if active:
        state['damp_kappa_g'] += DAMP_GATE_ALPHA * (abs(state['desired']) - state['damp_kappa_g'])
      state['damp_gate'] = 0.0
      if state['damp_on']:
        state['damp_gate'] = (float(np.interp(state['damp_kappa_g'], DAMP_GATE_KAPPA, [0.0, 1.0]))
                              if state['damp_gated'] else 1.0)
        delta_fw = -math.radians(_angle) / YAW_PRED_SR
        if _pressed:
          # Pressed (LC button / gas): zero the rate but track the angle, so the release has no kick.
          state['omega_fw_f'] = 0.0
        elif state['damp_prev'] is not None:
          omega = (delta_fw - state['damp_prev']) / DT_DEVICE_MOTION
          state['omega_fw_f'] += DAMP_ALPHA * (omega - state['omega_fw_f'])
        state['damp_prev'] = delta_fw
        if not state['lane_change'] and not _pressed:
          fade = float(np.interp(v_true, [LKA_MAX_V, LKA_BLEND_V], [0.0, 1.0]))
          state['d_nm'] = (-T_CAP_SLOPE_BASE * kappa_scale * v * v * state['damp_td'] * state['omega_fw_f'] * fade
                           * state['damp_gate'])
          state['demand_nm'] += state['d_nm']

      # Judge the sign of the whole demand, not of delta_err (doc: "Noise guard").
      state['guard'].observe(state['demand_nm'])

      # Hold the torque through a reference dip in a MEASURED deep curve (doc: "Relax-dwell").
      deep_relax = (v_true >= LKA_MAX_V
                    and abs(state['measured']) > RELAX_DWELL_KAPPA
                    and state['desired'] * state['measured'] > 0.0
                    and delta_err * delta_des < 0.0)
      state['relax_ticks'] = state['relax_ticks'] + 1 if deep_relax else 0
      dwell_ticks = float(np.interp(v_true, [LKA_MAX_V, LKA_BLEND_V],
                                    [0.0, float(RELAX_DWELL_TICKS)]))
      dwelling = 0 < state['relax_ticks'] <= dwell_ticks

      state['tick_count'] += 1
      # Expire transient labels once their ramp completes (telemetry occupancy); holds keep theirs.
      if state['ramp_frames'] == 0 and state['action'] in ('ramp', 'relax_dwell'):
        state['action'] = 'idle'

      if active and state['tick_count'] >= ACTION_CADENCE_TICKS:
        state['tick_count'] = 0

        # The full error, no on-target band.
        target_frac = state['demand_nm'] / CCP.STEER_MAX
        state['action'] = 'ramp'
        t_cap_nm = min(CCP.STEER_MAX,
                       T_CAP_BASE_NM + T_CAP_SLOPE_BASE * kappa_scale * v * v * abs(delta_des))
        t_cap_frac = t_cap_nm / CCP.STEER_MAX
        target_frac = float(np.clip(target_frac, -t_cap_frac, t_cap_frac))
        # Dwelling: an overshoot-side dip may not command below the current torque (within t_cap).
        if dwelling:
          target_frac = math.copysign(min(abs(state['torque']), t_cap_frac), state['torque'])
          state['action'] = 'relax_dwell'
        # Exempt while dwelling (ruling R3): that target keeps the current torque's sign.
        if not dwelling:
          target_frac = state['guard'].allow(target_frac)
        # Sizes the take-up: must be the demand before STEP_MAX, or step-capped crossings are missed.
        state['tu_demand'] = target_frac
        # doc: "Step cap"
        step_max = float(np.interp(v, STEP_MAX_V, STEP_MAX_BP))
        if state['lane_change']:
          step_max = STEP_MAX_BP[0]
        # Unwind boost, only while shedding: it must end at zero, never carry torque onto the new side.
        if (target_frac - state['torque']) * state['torque'] < 0.0:
          shed_max = step_max * float(np.interp(v_true, [LKA_MAX_V, LKA_BLEND_V],
                                                [UNWIND_STEP_GAIN, 1.0]))
          step_max = max(step_max, min(shed_max, abs(state['torque'])))
        step = float(np.clip(target_frac - state['torque'], -step_max, step_max))
        target_frac = float(np.clip(state['torque'] + step, -t_cap_frac, t_cap_frac))

        state['target_frac'] = target_frac
        state['ramp_step'] = (target_frac - state['torque']) / SPREAD_FRAMES
        state['ramp_frames'] = SPREAD_FRAMES

    # Contact learning under the torque commanded last tick (state['torque'] has not advanced yet).
    # Guarded (ruling R12): an exception here must never break lateral.
    try:
      state['learner'].observe(_gap, state['torque'] * CCP.STEER_MAX, _rate,
                               ok=active and not _pressed)
    except Exception:
      pass

    # doc: "Contact learning and free-play take-up"
    _ramp_held = False
    tu = state['takeup']
    # Pressed (LC button or gas, never hands on the wheel) ends the take-up; the held ramp resumes.
    if tu.state == 'taking_up' and _pressed:
      tu.reset()
      if state['ramp_frames'] > 0:
        state['ramp_step'] = (state['target_frac'] - state['torque']) / state['ramp_frames']
    _was_taking = tu.state == 'taking_up'
    if state['action'] != 'take_up':
      state['tu_resume'] = state['action']
    # Only a ramp to a non-zero target on its own side counts: a shed to 0 can land an epsilon past zero.
    _heading = state['ramp_step'] if (state['ramp_frames'] > 0
                                      and state['target_frac'] * state['ramp_step'] > 0.0) else 0.0
    # Guarded: a take-up fault drops to the plain ramp, never out of lateral.
    try:
      _tu_frac = tu.step(state['torque'], _heading, state['target_frac'], _gap, _angle,
                         blocked=_pressed,
                         demand_frac=state['tu_demand'])
    except Exception:
      tu.reset()
      _tu_frac = None
    if _tu_frac is not None:
      state['torque'] = _tu_frac
      state['action'] = 'take_up'
      _ramp_held = True
    else:
      if state['action'] == 'take_up':
        state['action'] = state['tu_resume']
      if _was_taking and state['ramp_frames'] > 0:
        # Capped target below the take-up level, demand at or above it: hold the level, or the torque
        # ramps down off the flank just closed.
        _t = state['torque']
        if (state['target_frac'] * _t > 0.0 and abs(state['target_frac']) < abs(_t)
            and state['tu_demand'] * _t > 0.0 and abs(state['tu_demand']) >= abs(_t)):
          state['target_frac'] = _t
        state['ramp_step'] = (state['target_frac'] - state['torque']) / state['ramp_frames']

    # Held while a take-up commands the torque; panda enforces the wire rate downstream.
    if state['ramp_frames'] > 0 and not _ramp_held:
      state['torque'] = float(np.clip(state['torque'] + state['ramp_step'], -1.0, 1.0))
      state['ramp_frames'] -= 1
      # Snap to exactly 0.0: a +/-eps residue on the new side silently loses the next take-up.
      if state['ramp_frames'] == 0 and state['target_frac'] == 0.0:
        state['torque'] = 0.0

    err = state['desired'] - state['measured']  # for logging only
    output = 0.0 if not active else float(np.clip(state['torque'], -1.0, 1.0))

    pid_log.actualLateralAccel = float(state['measured'])
    pid_log.desiredLateralAccel = float(state['desired'])
    pid_log.error = float(err)
    pid_log.active = active
    pid_log.output = float(output)
    pid_log.saturated = bool(abs(output) > 0.99)

    # Telemetry, 20 Hz. Fields: LATERAL_CONTROLLER.md §9; the set is pinned by test_payload_exact_key_set.
    if motion_updated:
      try:
        if state['lat_pub'] is None:
          from openpilot.selfdrive.plugins.plugin_bus import PluginPub
          state['lat_pub'] = PluginPub('bmw_lat_control')
        _contacts = state['learner'].contacts()
        payload = {
          'desired': float(state['desired']),
          'measured': float(state['measured']),
          'err': float(err),
          'delta_err': float(state['delta_err']),
          'target_frac': float(state['target_frac']),
          'ramp_step': float(state['ramp_step']),
          'ramp_frames': int(state['ramp_frames']),
          'action': state['action'],
          'torque': float(state['torque']),
          'output': float(output),
          'vEgo': float(CS.vEgo),
          'active': active,
          'ff_nm': float(state['ff_nm']),
          'a_ref': float(state['a_ref']),
          'relax_ticks': int(state['relax_ticks']),
          'angle': _angle,
          'servo_gap': _gap,
          'steer_rate': _rate,
          'pressed': _pressed,
          'lat_delay': float(lat_delay) if lat_delay else 0.0,
          'tu_state': state['takeup'].state,
          'c_right': float(_contacts[0]) if _contacts else 0.0,
          'c_left': float(_contacts[1]) if _contacts else 0.0,
          'tu_fires': int(state['takeup'].fires),
          'tu_ms': float(state['takeup'].last_ms),
          'tu_timeouts': int(state['takeup'].timeouts),
          'tu_guarded': int(state['guard'].suppressed),
          'kappa_pred': float(state['kappa_pred']),
          'damp_level': int(state['damp_level']),
          'damp_td': float(state['damp_td']),
          'd_nm': float(state['d_nm']),
          'omega_fw_f': float(state['omega_fw_f']),
          'damp_gate': float(state['damp_gate']),
          'damp_kappa_g': float(state['damp_kappa_g']),
          'damp_gated': bool(state['damp_gated']),
        }
        state['lat_pub'].send(payload)
      except Exception:
        pass

    return -output, 0.0, pid_log

  lac.update = update
  return result
