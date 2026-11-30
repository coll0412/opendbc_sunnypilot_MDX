"""
MAPPED mode (default): simplified MVL-style mapping, no learning (first driven as 2606a973).
Road load (road_load.py) is fed forward on both the speed target and the gas limit; the brake side uses
road_load.wind_brake via the car controller.

The PCM is a speed servo: with PCM_SPEED = vEgo it coasts (~-0.2 m/s^2). In the first mapped drive (2026-11-29) holding
speed needed PCM_SPEED ~0.6 m/s above vEgo in town and ~1.0 m/s on the highway, which SPEED_LEAD_TIME * road load
matches, and the PID integrator had been winding to ~+0.3 m/s^2 to supply it. The same hold is added to the set-speed
cap, otherwise the car settles ~1 mph under the set speed.
"""
import numpy as np

from opendbc.car.honda.values import SerialSteeringLongitudinal
from opendbc.sunnypilot.car.honda.nidec_long.road_load import powered_road_load


def mapped_pcm_commands(v_ego: float, accel: float, hud_control, max_accel: float, gas_max: int) -> tuple[float, int]:
  """Returns (pcm_speed m/s, pcm_accel wire units)."""
  L = SerialSteeringLongitudinal
  drag = powered_road_load(v_ego)
  hold = L.SPEED_LEAD_TIME * drag  # PCM_SPEED lead over vEgo the PCM needs just to hold speed
  # continuous PCM speed target instead of the stepped map (which sent 0 or ~vEgo+5 m/s for small accel changes)
  pcm_speed = float(np.clip(v_ego + hold + L.SPEED_LEAD_TIME * accel, 0.0, 100.0))
  # never aim further past the set speed than the hold lead, so the PCM settles on the set speed, not above it
  if hud_control.speedVisible and hud_control.setSpeed > 0.:
    pcm_speed = min(pcm_speed, hud_control.setSpeed + hold)
  # gas limit includes the same road load, so holding speed doesn't depend on the PID integrator
  pcm_accel = int(np.clip(((accel + drag) / 1.44) / max_accel, 0.0, 1.0) * gas_max)
  return pcm_speed, pcm_accel
