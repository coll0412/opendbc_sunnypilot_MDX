"""
Command/response data collection for the serial steering MDX (any longitudinal mode).

While openpilot has longitudinal control, records at 10 Hz (the ACC_HUD send rate) what was asked for and what the car
did: requested accel, the PCM_SPEED / PCM_GAS actually sent, the brake command, and the measured speed/accel/pitch. The
openpilot side (sunnypilot/selfdrive/car/mdx_data_writer.py) writes the rows to rolling CSV files on the device.

Offline goal: an inverse map (vEgo, desired accel) -> (PCM_SPEED lead over vEgo, PCM_GAS) to replace the hand-tuned
tables. The rows are a continuous time series (no settling filter) so the analysis can shift the response by the PCM's
dead time (~1.3 s) and pick steady stretches itself. gas/brake pressed are logged so overrides can be dropped.
"""
LOG_EVERY_FRAMES = 10  # 10 Hz

CSV_HEADER = ",".join(("frame", "v_mps", "a_ego_mps2", "pitch_rad", "accel_req_mps2", "pcm_speed_mps", "pcm_gas", "brake_cmd",
                       "car_gas", "engine_rpm", "gas_pressed", "brake_pressed", "standstill", "long_mode"))


class AccelLogger:
  def __init__(self):
    self.sink = None  # object with add(row: tuple); injected by the openpilot side, None = disabled
    self.samples = 0

  def update(self, frame: int, CS, orientation_ned, accel_req: float, pcm_speed: float, pcm_gas: int, brake_cmd: int,
             long_active: bool, long_mode: int) -> bool:
    """Returns True if this frame was recorded."""
    if self.sink is None or not long_active or frame % LOG_EVERY_FRAMES != 0:
      return False
    out = CS.out
    pitch = orientation_ned[1] if len(orientation_ned) == 3 else float("nan")
    self.sink.add((frame, round(out.vEgo, 3), round(out.aEgo, 4), round(pitch, 5), round(float(accel_req), 3),
                   round(float(pcm_speed), 3), int(pcm_gas), int(brake_cmd), round(float(getattr(CS, "car_gas", 0.0)), 1),
                   int(getattr(CS, "engine_rpm", 0.0)), int(out.gasPressed), int(out.brakePressed), int(out.standstill),
                   int(long_mode)))
    self.samples += 1
    return True
