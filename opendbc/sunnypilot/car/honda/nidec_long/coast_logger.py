"""
Coast-down data collection for the serial steering MDX.

Detects coasting (nothing drives or brakes the car) every frame and hands samples to an injected sink; the openpilot
side (sunnypilot/selfdrive/car/mdx_data_writer.py) writes them to rolling CSV files on the device. The data is
analyzed offline with mdx-port/tools/mdx_coastdown.py to refine the road-load curve in road_load.py (COAST_C/COAST_K).

A sample is recorded when, for at least SETTLE_S seconds:
  - the driver presses neither pedal and the car's applied gas pedal (GAS_PEDAL CAR_GAS) is 0
  - openpilot sends no brake and no gas permission (PCM_GAS wire 0)
and the car is moving straight (|steer| < MAX_STEER_DEG) with a known, moderate road pitch.
Grade-corrected road load: decel = -aEgo - g * sin(pitch)  (pitch > 0 = uphill).
"""
import math

from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, DT_CTRL

SETTLE_S = 1.5
MIN_SPEED = 1.3        # m/s (~3 mph), low enough to see where creep takes over
MAX_STEER_DEG = 15.0
MAX_PITCH = 0.08       # rad (~4.5 deg)

CSV_HEADER = "frame,v_mps,a_ego_mps2,pitch_rad,road_load_mps2,steer_deg,engine_rpm,long_active"


class CoastDetector:
  def __init__(self):
    self.sink = None  # object with add(row: tuple); injected by the openpilot side, None = disabled
    self.last_active_frame = -10 ** 9
    self.samples = 0

  def update(self, frame: int, CS, orientation_ned, wire_gas: int, brake_sent: int, long_active: bool) -> bool:
    """Returns True if this frame was recorded as a coasting sample."""
    out = CS.out
    car_gas = getattr(CS, "car_gas", 0.0)
    active = out.gasPressed or out.brakePressed or car_gas > 0 or brake_sent > 0 or (long_active and wire_gas > 0)
    if active:
      self.last_active_frame = frame
      return False
    if self.sink is None or len(orientation_ned) != 3:
      return False
    pitch = orientation_ned[1]
    if (frame - self.last_active_frame) * DT_CTRL < SETTLE_S or out.vEgo < MIN_SPEED or out.standstill \
       or abs(out.steeringAngleDeg) > MAX_STEER_DEG or abs(pitch) > MAX_PITCH:
      return False
    road_load = -out.aEgo - ACCELERATION_DUE_TO_GRAVITY * math.sin(pitch)
    self.sink.add((frame, round(out.vEgo, 3), round(out.aEgo, 4), round(pitch, 5), round(road_load, 4),
                   round(out.steeringAngleDeg, 1), int(getattr(CS, "engine_rpm", 0.0)), int(long_active)))
    self.samples += 1
    return True
