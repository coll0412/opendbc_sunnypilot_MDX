"""
Measured MDX road load, shared by the MAPPED and ADAPTIVE modes (replaces MVL's learned windfactor and the stock
Honda wind_brake / MVL drag tables).

Coast-down from the car's own coast_*.csv files (mdx-port/tools/mdx_coastdown.py, 514 s of settled coasting, grade
corrected, 2026-11-29): decel = COAST_C + COAST_K * v^2. The device's pitch reads -0.56 deg on average (a round trip,
29 mi, would otherwise descend 460 m), so 0.095 m/s^2 of fake downhill was removed from the grade correction. Below
~8 mph the transmission's creep cancels the free slowing (measured ~0 at 3-5 mph, rising to full by ~8 mph), hence the
taper.

  mph:                   10    20    35    50    65    75
  coast_decel  (m/s^2): 0.24  0.26  0.32  0.40  0.53  0.62
  old stock wind_brake: 0.06  0.15  0.30  0.45  0.59  0.69   (brake side of the stock/mapped path)
  old MVL drag table:   0.02  0.03  0.07  0.14  0.23  0.31   (gas side of mapped)
"""
import numpy as np

COAST_C = 0.23       # m/s^2, rolling resistance + engine/driveline braking in gear (what lifting off gives you)
COAST_K = 3.5e-4     # 1/m, aerodynamic drag
ROLLING_C = 0.11     # m/s^2, rolling resistance only: the engine-braking part disappears under throttle
COAST_TAPER_BP = [1.8, 3.6]  # m/s (4-8 mph): creep takes over below, blend the free slowing out


def coast_decel(v_ego: float) -> float:
  """Slowing (m/s^2) the car gets for free when neither gas nor brake is applied."""
  return (COAST_C + COAST_K * v_ego ** 2) * float(np.interp(v_ego, COAST_TAPER_BP, [0.0, 1.0]))


def powered_road_load(v_ego: float) -> float:
  """Drag (m/s^2) the engine has to overcome while driving."""
  return ROLLING_C + COAST_K * v_ego ** 2


def wind_brake(v_ego: float) -> float:
  """Brake-command units (fraction of NIDEC_BRAKE_MAX, 4.8 m/s^2 full scale) of free slowing, subtracted from the brake."""
  return coast_decel(v_ego) / 4.8
