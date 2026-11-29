"""
MAPPED mode (default): simplified MVL-style mapping, no learning (first driven as 2606a973).
Road load on the gas side is the measured curve (road_load.py); the brake side uses road_load.wind_brake via the car
controller.
"""
import numpy as np

from opendbc.car.honda.values import SerialSteeringLongitudinal
from opendbc.sunnypilot.car.honda.nidec_long.road_load import powered_road_load


def mapped_pcm_commands(v_ego: float, accel: float, hud_control, max_accel: float, gas_max: int) -> tuple[float, int]:
  """Returns (pcm_speed m/s, pcm_accel wire units)."""
  L = SerialSteeringLongitudinal
  # continuous PCM speed target instead of the stepped map (which sent 0 or ~vEgo+5 m/s for small accel changes)
  pcm_speed = float(np.clip(v_ego + L.SPEED_LEAD_TIME * accel, 0.0, 100.0))
  # the PCM is itself a speed servo: never ask for more than just above the set speed
  if hud_control.speedVisible and hud_control.setSpeed > 0.:
    pcm_speed = min(pcm_speed, hud_control.setSpeed + L.SET_SPEED_MARGIN)
  # gas limit includes the measured road load (rolling + aero), so holding speed doesn't depend on the PID integrator
  drag = powered_road_load(v_ego)
  pcm_accel = int(np.clip(((accel + drag) / 1.44) / max_accel, 0.0, 1.0) * gas_max)
  return pcm_speed, pcm_accel
