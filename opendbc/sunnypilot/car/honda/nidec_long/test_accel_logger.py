import math
import unittest
from types import SimpleNamespace

from opendbc.car import structs
from opendbc.sunnypilot.car.honda.nidec_long.accel_logger import AccelLogger, CSV_HEADER, LOG_EVERY_FRAMES
from opendbc.sunnypilot.car.honda.nidec_long.test_coast_logger import ListSink


def make_cs(v=15.0, a=0.8):
  out = structs.CarState(vEgo=v, aEgo=a)
  return SimpleNamespace(out=out, car_gas=40.0, engine_rpm=1800.0)


class TestAccelLogger(unittest.TestCase):
  def run_frames(self, log, n, long_active=True, ori=(0.0, 0.01, 0.0)):
    return [log.update(f, make_cs(), list(ori), 1.0, 17.0, 120, 0, long_active, 2) for f in range(n)]

  def test_logs_at_10hz_when_engaged(self):
    log = AccelLogger()
    log.sink = ListSink()
    self.run_frames(log, 100)
    self.assertEqual(len(log.sink.rows), 100 // LOG_EVERY_FRAMES)
    row = log.sink.rows[0]
    self.assertEqual(len(row), len(CSV_HEADER.split(",")))
    self.assertEqual(row[5:7], (17.0, 120))

  def test_not_engaged_or_no_sink(self):
    log = AccelLogger()
    log.sink = ListSink()
    self.run_frames(log, 100, long_active=False)
    self.assertEqual(log.sink.rows, [])
    self.assertFalse(any(self.run_frames(AccelLogger(), 100)))

  def test_missing_orientation_is_nan(self):
    log = AccelLogger()
    log.sink = ListSink()
    self.run_frames(log, 10, ori=())
    self.assertTrue(math.isnan(log.sink.rows[0][3]))


if __name__ == "__main__":
  unittest.main()
