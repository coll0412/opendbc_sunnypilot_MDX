import numpy as np

from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, rate_limit, make_tester_present_msg, structs
from opendbc.car.carlog import carlog
from opendbc.car.honda import hondacan
from opendbc.car.honda.values import CAR, CruiseButtons, HondaFlags, CarControllerParams, SERIAL_STEERING, SerialSteeringLimits
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.lateral import apply_driver_steer_torque_limits

from opendbc.sunnypilot.car.honda.mads import MadsCarController
from opendbc.sunnypilot.car.honda.gas_interceptor import GasInterceptorCarController
from opendbc.sunnypilot.car.honda.icbm import IntelligentCruiseButtonManagementInterface
from opendbc.sunnypilot.car.honda.eps_mod import EpsModCarController
from opendbc.sunnypilot.car.honda.nidec_long import NidecLongMode, get_mode as get_nidec_long_mode
from opendbc.sunnypilot.car.honda.nidec_long.mapped import mapped_pcm_commands
from opendbc.sunnypilot.car.honda.nidec_long.road_load import wind_brake as mdx_wind_brake
from opendbc.sunnypilot.car.honda.nidec_long.adaptive import NidecAdaptiveLongitudinal
from opendbc.sunnypilot.car.honda.nidec_long.coast_logger import CoastDetector
from opendbc.sunnypilot.car.honda.nidec_long.accel_logger import AccelLogger

VisualAlert = structs.CarControl.HUDControl.VisualAlert
LongCtrlState = structs.CarControl.Actuators.LongControlState


def compute_gb_honda_bosch(accel, speed):
  # TODO returns 0s, is unused
  return 0.0, 0.0


def compute_gb_honda_nidec(accel, speed):
  creep_brake = 0.0
  creep_speed = 2.3
  creep_brake_value = 0.15
  if speed < creep_speed:
    creep_brake = (creep_speed - speed) / creep_speed * creep_brake_value
  gb = float(accel) / 4.8 - creep_brake
  return np.clip(gb, 0.0, 1.0), np.clip(-gb, 0.0, 1.0)


def compute_gas_brake(accel, speed, CP):
  if CP.flags & HondaFlags.BOSCH:
    return compute_gb_honda_bosch(accel, speed)
  else:
    return compute_gb_honda_nidec(accel, speed)


# TODO not clear this does anything useful
def actuator_hysteresis(brake, braking, brake_steady):
  # hyst params
  brake_hyst_on = 0.02    # to activate brakes exceed this value
  brake_hyst_off = 0.005  # to deactivate brakes below this value
  brake_hyst_gap = 0.01   # don't change brake command for small oscillations within this value

  # *** hysteresis logic to avoid brake blinking. go above 0.1 to trigger
  if (brake < brake_hyst_on and not braking) or brake < brake_hyst_off:
    brake = 0.
  braking = brake > 0.

  # for small brake oscillations within brake_hyst_gap, don't change the brake command
  if brake == 0.:
    brake_steady = 0.
  elif brake > brake_steady + brake_hyst_gap:
    brake_steady = brake - brake_hyst_gap
  elif brake < brake_steady - brake_hyst_gap:
    brake_steady = brake + brake_hyst_gap
  brake = brake_steady

  return brake, braking, brake_steady


def brake_pump_hysteresis(apply_brake, apply_brake_last, last_pump_ts, ts):
  pump_on = False

  # reset pump timer if:
  # - there is an increment in brake request
  # - we are applying steady state brakes and we haven't been running the pump
  #   for more than 20s (to prevent pressure bleeding)
  if apply_brake > apply_brake_last or (ts - last_pump_ts > 20. and apply_brake > 0):
    last_pump_ts = ts

  # once the pump is on, run it for at least 0.2s
  if ts - last_pump_ts < 0.2 and apply_brake > 0:
    pump_on = True

  return pump_on, last_pump_ts


def process_hud_alert(hud_alert):
  alert_fcw = False
  alert_steer_required = False

  # Make sure FCW is prioritized over steering required
  # TODO: implement separate available LDW alert
  if hud_alert == VisualAlert.fcw:
    alert_fcw = True
  elif hud_alert in (VisualAlert.steerRequired, VisualAlert.ldw):
    alert_steer_required = True

  return alert_fcw, alert_steer_required


def apply_serial_steering_torque_limits(apply_torque, apply_torque_last, driver_torque, LIMITS):
  # Same as apply_driver_steer_torque_limits, but the driver-torque limit is applied to both directions:
  # whichever direction is reduced the most sets the limit for both
  driver_max_torque = LIMITS.STEER_MAX + (LIMITS.STEER_DRIVER_ALLOWANCE + driver_torque * LIMITS.STEER_DRIVER_FACTOR) * LIMITS.STEER_DRIVER_MULTIPLIER
  driver_min_torque = -LIMITS.STEER_MAX + (-LIMITS.STEER_DRIVER_ALLOWANCE + driver_torque * LIMITS.STEER_DRIVER_FACTOR) * LIMITS.STEER_DRIVER_MULTIPLIER
  max_steer_allowed = max(min(LIMITS.STEER_MAX, driver_max_torque), 0)
  min_steer_allowed = min(max(-LIMITS.STEER_MAX, driver_min_torque), 0)
  symmetric_limit = min(max_steer_allowed, -min_steer_allowed)
  apply_torque = np.clip(apply_torque, -symmetric_limit, symmetric_limit)

  # the stock function then applies the (now looser) driver limits and the rate limits
  return apply_driver_steer_torque_limits(apply_torque, apply_torque_last, driver_torque, LIMITS)


def update_serial_steering_request_release(released, fault_hold, driver_torque, eps_fault, LIMITS):
  # Returns (released, fault_hold). STEER_TORQUE_REQUEST may only be sent when not released and fault_hold is 0.
  # Released on a hard take-over, resumed with hysteresis once the driver eases off; held off briefly after EPS faults
  driver_torque = abs(driver_torque)
  if driver_torque >= LIMITS.REQUEST_RELEASE_TORQUE:
    released = True
  elif driver_torque < LIMITS.REQUEST_RESUME_TORQUE:
    released = False
  fault_hold = LIMITS.EPS_FAULT_HOLD_FRAMES if eps_fault else max(fault_hold - 1, 0)
  return released, fault_hold


def serial_steering_pulse(apply_torque, near_max_frames, LIMITS):
  # Returns the torque to send: apply_torque, or a short higher pulse after it has stayed near the limit.
  # Only ever increases the magnitude of an already-limited torque, so driver override still cancels it
  if near_max_frames < LIMITS.PULSE_ARM_FRAMES:
    return apply_torque
  if (near_max_frames - LIMITS.PULSE_ARM_FRAMES) % LIMITS.PULSE_PERIOD >= LIMITS.PULSE_FRAMES:
    return apply_torque
  return LIMITS.PULSE_TORQUE if apply_torque > 0 else -LIMITS.PULSE_TORQUE


class CarController(CarControllerBase, MadsCarController, GasInterceptorCarController, IntelligentCruiseButtonManagementInterface,
                    EpsModCarController):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    MadsCarController.__init__(self)
    GasInterceptorCarController.__init__(self, CP, CP_SP)
    IntelligentCruiseButtonManagementInterface.__init__(self, CP, CP_SP)
    EpsModCarController.__init__(self, CP, CP_SP)
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.params = CarControllerParams(CP)
    self.CAN = hondacan.CanBus(CP)
    self.tja_control = bool(CP.flags & HondaFlags.BOSCH_TJA_CONTROL)

    self.braking = False
    self.brake_steady = 0.
    self.brake_last = 0.
    self.apply_brake_last = 0
    self.last_pump_ts = 0.
    self.stopping_counter = 0

    self.accel = 0.0
    self.speed = 0.0
    self.gas = 0.0
    self.brake = 0.0
    self.last_torque = 0.0
    self.apply_torque_last = 0
    self.steer_request_released = False
    self.steer_request_fault_hold = 0
    self.near_max_frames = 0

    # ADAPTIVE longitudinal mode: created on first use; the openpilot side injects a persistent store
    self.nidec_adaptive = None
    self.nidec_adaptive_failed = False
    self.nidec_long_store = None
    # MDX data collection; the openpilot side injects the CSV writers (.sink), None = collection off
    self.coast_detector = CoastDetector()
    self.accel_logger = AccelLogger()

  def update(self, CC, CC_SP, CS, now_nanos):
    MadsCarController.update(self, self.CP, CC, CC_SP)
    actuators = CC.actuators
    hud_control = CC.hudControl
    hud_v_cruise = hud_control.setSpeed / CS.v_cruise_factor if hud_control.speedVisible else 255
    pcm_cancel_cmd = CC.cruiseControl.cancel

    if CC.longActive:
      accel = actuators.accel
      gas, brake = compute_gas_brake(actuators.accel, CS.out.vEgo, self.CP)
    else:
      accel = 0.0
      gas, brake = 0.0, 0.0

    # *** rate limit steer ***
    limited_torque = rate_limit(actuators.torque, self.last_torque, -self.params.STEER_DELTA_DOWN * DT_CTRL,
                                self.params.STEER_DELTA_UP * DT_CTRL)
    self.last_torque = limited_torque

    # *** apply brake hysteresis ***
    pre_limit_brake, self.braking, self.brake_steady = actuator_hysteresis(brake, self.braking, self.brake_steady)

    # *** rate limit after the enable check ***
    self.brake_last = rate_limit(pre_limit_brake, self.brake_last, -2., DT_CTRL)

    # vehicle hud display, wait for one update from 10Hz 0x304 msg
    alert_fcw, alert_steer_required = process_hud_alert(hud_control.visualAlert)

    # **** process the car messages ****

    # steer torque is converted back to CAN reference (positive when steering right)
    apply_torque = int(np.clip(-limited_torque, -1.0, 1.0) * self.params.STEER_MAX)
    if self.eps_mod_lookup is not None:
      apply_torque = EpsModCarController.get_apply_torque(self, limited_torque)

    # Serial steering (LKAS/CAN adapter board): release the steer request on a hard driver take-over or an EPS fault,
    # then limit torque by driver torque and rate, like other torque-limited brands
    steer_request = CC.latActive
    if self.CP.carFingerprint in SERIAL_STEERING:
      eps_fault = CS.out.steerFaultTemporary or CS.out.steerFaultPermanent
      self.steer_request_released, self.steer_request_fault_hold = update_serial_steering_request_release(
        self.steer_request_released, self.steer_request_fault_hold, CS.out.steeringTorque, eps_fault, SerialSteeringLimits)
      steer_request = CC.latActive and not self.steer_request_released and self.steer_request_fault_hold == 0
      if not steer_request:
        apply_torque = 0
      apply_torque = apply_serial_steering_torque_limits(apply_torque, self.apply_torque_last, CS.out.steeringTorque, SerialSteeringLimits)
    self.apply_torque_last = apply_torque  # limiter state never includes the pulse

    if self.CP.carFingerprint in SERIAL_STEERING:
      near_max = steer_request and abs(apply_torque) >= SerialSteeringLimits.PULSE_THRESHOLD
      self.near_max_frames = self.near_max_frames + 1 if near_max else 0
      apply_torque = serial_steering_pulse(apply_torque, self.near_max_frames, SerialSteeringLimits)

    # Send CAN commands
    can_sends = []

    # tester present - w/ no response (keeps radar disabled)
    if self.CP.flags & HondaFlags.BOSCH and not (self.CP.flags & HondaFlags.BOSCH_RADARLESS) and self.CP.openpilotLongitudinalControl:
      if self.frame % 10 == 0:
        can_sends.append(make_tester_present_msg(0x18DAB0F1, 1, suppress_response=True))

    # Send steering command.
    can_sends.append(hondacan.create_steering_control(self.packer, self.CAN, apply_torque, steer_request, self.tja_control))

    # wind brake from air resistance decel at high speed
    wind_brake = np.interp(CS.out.vEgo, [0.0, 2.3, 35.0], [0.001, 0.002, 0.15])
    # all of this is only relevant for HONDA NIDEC
    max_accel = np.interp(CS.out.vEgo, self.params.NIDEC_MAX_ACCEL_BP, self.params.NIDEC_MAX_ACCEL_V)
    # TODO this 1.44 is just to maintain previous behavior
    pcm_speed_BP = [-wind_brake,
                    -wind_brake * (3 / 4),
                    0.0,
                    0.5]
    # The Honda ODYSSEY seems to have different PCM_ACCEL
    # msgs, is it other cars too?
    # MDX longitudinal mode (opendbc/sunnypilot/car/honda/nidec_long): STOCK, MAPPED (default) or ADAPTIVE (MVL port)
    nidec_long_mode = get_nidec_long_mode(self.CP, self.CP_SP)
    nidec_adaptive_out = None
    if nidec_long_mode == NidecLongMode.ADAPTIVE and self.nidec_adaptive_failed:
      nidec_long_mode = NidecLongMode.MAPPED
    if nidec_long_mode == NidecLongMode.ADAPTIVE and self.CP.openpilotLongitudinalControl:
      try:
        if self.nidec_adaptive is None:
          self.nidec_adaptive = NidecAdaptiveLongitudinal(self.CP, self.params, self.nidec_long_store)
        nidec_adaptive_out = self.nidec_adaptive.update(CC, CS, self.frame)
      except Exception:
        # never take the car process down: log once, run MAPPED for the rest of the drive
        carlog.exception("honda_nidec_long: adaptive mode failed, falling back to mapped")
        self.nidec_adaptive_failed = True
        nidec_long_mode = NidecLongMode.MAPPED

    if nidec_adaptive_out is not None:
      pcm_speed, pcm_accel = nidec_adaptive_out.pcm_speed, nidec_adaptive_out.pcm_gas
      self.accel = nidec_adaptive_out.accel
    elif self.CP_SP.enableGasInterceptor or not CC.longActive:
      pcm_speed = 0.0
      pcm_accel = int(0.0)
    elif self.CP.flags & HondaFlags.NIDEC_ALT_PCM_ACCEL:
      pcm_speed_V = [0.0,
                     np.clip(CS.out.vEgo - 3.0, 0.0, 100.0),
                     np.clip(CS.out.vEgo + 0.0, 0.0, 100.0),
                     np.clip(CS.out.vEgo + 5.0, 0.0, 100.0)]
      pcm_speed = float(np.interp(gas - brake, pcm_speed_BP, pcm_speed_V))
      pcm_accel = int(1.0 * self.params.NIDEC_GAS_MAX)
    elif nidec_long_mode == NidecLongMode.MAPPED:
      # MDX default: continuous PCM speed target capped at the set speed, drag in the gas limit (nidec_long/mapped.py);
      # the brake side subtracts the measured free slowing instead of the stock wind_brake table
      wind_brake = mdx_wind_brake(CS.out.vEgo)
      pcm_speed, pcm_accel = mapped_pcm_commands(CS.out.vEgo, accel, hud_control, max_accel, self.params.NIDEC_GAS_MAX)
    else:
      pcm_speed_V = [0.0,
                     np.clip(CS.out.vEgo - 2.0, 0.0, 100.0),
                     np.clip(CS.out.vEgo + 2.0, 0.0, 100.0),
                     np.clip(CS.out.vEgo + 5.0, 0.0, 100.0)]
      pcm_speed = float(np.interp(gas - brake, pcm_speed_BP, pcm_speed_V))
      pcm_accel = int(np.clip((accel / 1.44) / max_accel, 0.0, 1.0) * self.params.NIDEC_GAS_MAX)

    if not self.CP.openpilotLongitudinalControl:
      if self.frame % 2 == 0 and not (self.CP.flags & (HondaFlags.BOSCH_RADARLESS | HondaFlags.BOSCH_CANFD)):
        can_sends.append(hondacan.create_bosch_supplemental_1(self.packer, self.CAN))
      # If using stock ACC, spam cancel command to kill gas when OP disengages.
      if pcm_cancel_cmd:
        can_sends.append(hondacan.spam_buttons_command(self.packer, self.CAN, CruiseButtons.CANCEL, self.CP))
      elif CC.cruiseControl.resume:
        can_sends.append(hondacan.spam_buttons_command(self.packer, self.CAN, CruiseButtons.RES_ACCEL, self.CP))

    else:
      # Send gas and brake commands.
      if self.frame % 2 == 0:
        ts = self.frame * DT_CTRL

        if self.CP.flags & HondaFlags.BOSCH:
          self.accel = float(np.clip(accel, self.params.BOSCH_ACCEL_MIN, self.params.BOSCH_ACCEL_MAX))
          self.gas = float(np.interp(accel, self.params.BOSCH_GAS_LOOKUP_BP, self.params.BOSCH_GAS_LOOKUP_V))

          stopping = actuators.longControlState == LongCtrlState.stopping
          self.stopping_counter = self.stopping_counter + 1 if stopping else 0
          can_sends.extend(hondacan.create_acc_commands(self.packer, self.CAN, CC.enabled, CC.longActive, self.accel, self.gas,
                                                        self.stopping_counter, self.CP))
        else:
          if nidec_adaptive_out is not None:
            apply_brake, pump_on = nidec_adaptive_out.apply_brake, nidec_adaptive_out.pump_on
          else:
            apply_brake = np.clip(self.brake_last - wind_brake, 0.0, 1.0)
            apply_brake = int(np.clip(apply_brake * self.params.NIDEC_BRAKE_MAX, 0, self.params.NIDEC_BRAKE_MAX - 1))
            pump_on, self.last_pump_ts = brake_pump_hysteresis(apply_brake, self.apply_brake_last, self.last_pump_ts, ts)

          pcm_override = True
          can_sends.append(hondacan.create_brake_command(self.packer, self.CAN, apply_brake, pump_on,
                                                         pcm_override, pcm_cancel_cmd, alert_fcw,
                                                         CS.stock_brake, self.CP_SP))
          self.apply_brake_last = apply_brake
          self.brake = apply_brake / self.params.NIDEC_BRAKE_MAX

          can_sends.extend(GasInterceptorCarController.update(self, CC, CS, gas, brake, wind_brake, self.packer, self.frame))

    # Send dashboard UI commands.
    if self.frame % 10 == 0:
      if self.CP.openpilotLongitudinalControl:
        # On Nidec, this also controls longitudinal positive acceleration
        can_sends.append(hondacan.create_acc_hud(self.packer, self.CAN.pt, self.CP, CC.enabled, pcm_speed, pcm_accel,
                                                 hud_control, hud_v_cruise, CS.is_metric, CS.acc_hud,
                                                 set_me_x01=nidec_adaptive_out.set_me_x01 if nidec_adaptive_out else 1))

      steering_available = CS.out.cruiseState.available and CS.out.vEgo > max(self.params.STEER_GLOBAL_MIN_SPEED, self.CP.minSteerSpeed)
      can_sends.extend(hondacan.create_lkas_hud(self.packer, self.CAN.lkas, self.CP, hud_control, CC.latActive,
                                                steering_available, alert_steer_required, CS.lkas_hud, self.dashed_lanes))

      if self.CP.openpilotLongitudinalControl:
        # TODO: combining with create_acc_hud block above will change message order and will need replay logs regenerated
        if self.CP.flags & HondaFlags.BOSCH and not (self.CP.flags & HondaFlags.BOSCH_RADARLESS):
          can_sends.append(hondacan.create_radar_hud(self.packer, self.CAN.pt))
        if self.CP.carFingerprint == CAR.HONDA_CIVIC_BOSCH:
          can_sends.append(hondacan.create_legacy_brake_command(self.packer, self.CAN.pt))
        if not (self.CP.flags & HondaFlags.BOSCH):
          self.speed = pcm_speed
          if nidec_adaptive_out is not None:
            self.gas = nidec_adaptive_out.gas_target
          elif not self.CP_SP.enableGasInterceptor:
            self.gas = pcm_accel / self.params.NIDEC_GAS_MAX

    # serial steering MDX data collection (any longitudinal mode); skipped entirely when the writers aren't injected
    if self.CP.carFingerprint in SERIAL_STEERING and self.CP.openpilotLongitudinalControl:
      if self.coast_detector.sink is not None:
        self.coast_detector.update(self.frame, CS, CC.orientationNED, pcm_accel, self.apply_brake_last, CC.longActive)
      if self.accel_logger.sink is not None:
        self.accel_logger.update(self.frame, CS, CC.orientationNED, accel, pcm_speed, pcm_accel, self.apply_brake_last,
                                 CC.longActive, int(nidec_long_mode))

    # Intelligent Cruise Button Management
    can_sends.extend(IntelligentCruiseButtonManagementInterface.update(self, CC_SP, self.packer, self.frame,
                                                                       self.last_button_frame, self.CAN))

    new_actuators = actuators.as_builder()
    new_actuators.speed = self.speed
    new_actuators.accel = self.accel
    new_actuators.gas = self.gas
    new_actuators.brake = self.brake
    new_actuators.torque = self.last_torque
    new_actuators.torqueOutputCan = apply_torque

    self.frame += 1
    return new_actuators, can_sends
