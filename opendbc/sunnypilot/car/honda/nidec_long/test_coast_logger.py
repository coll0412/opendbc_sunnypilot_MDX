import math
import unittest
from types import SimpleNamespace

from opendbc.car import structs
from opendbc.sunnypilot.car.honda.nidec_long.coast_logger import CoastDetector, CSV_HEADER, SETTLE_S


class ListSink:
  def __init__(self):
    self.rows = []

  def add(self, row):
    self.rows.append(row)


def make_cs(v=20.0, a=-0.5, gas=False, brake=False, steer=0.0, car_gas=0.0):
  out = structs.CarState(vEgo=v, aEgo=a, gasPressed=gas, brakePressed=brake, steeringAngleDeg=steer)
  return SimpleNamespace(out=out, car_gas=car_gas, engine_rpm=900.0)


class TestCoastDetector(unittest.TestCase):
  def run_frames(self, det, n, start=0, **kw):
    cs = make_cs(**{k: v for k, v in kw.items() if k in ("v", "a", "gas", "brake", "steer", "car_gas")})
    return [det.update(start + i, cs, kw.get("ori", [0.0, 0.0, 0.0]), kw.get("wire", 0), kw.get("brk", 0), kw.get("long", True))
            for i in range(n)]

  def test_records_only_after_settle(self):
    det = CoastDetector()
    det.sink = ListSink()
    self.run_frames(det, 10, gas=True)              # driver on the gas: resets the settle timer
    rec = self.run_frames(det, 300, start=10)        # then coasting for 3 s
    settle_frames = int(SETTLE_S * 100)
    self.assertFalse(any(rec[:settle_frames - 1]))
    self.assertTrue(all(rec[settle_frames + 1:]))
    self.assertEqual(len(det.sink.rows[0]), len(CSV_HEADER.split(",")))

  def test_anything_applied_blocks(self):
    for kw in ({"gas": True}, {"brake": True}, {"car_gas": 5.0}, {"brk": 12}, {"wire": 40, "long": True}):
      det = CoastDetector()
      det.sink = ListSink()
      self.run_frames(det, 400, **kw)
      self.assertEqual(det.sink.rows, [], kw)

  def test_wire_gas_ignored_when_not_engaged(self):
    det = CoastDetector()
    det.sink = ListSink()
    self.run_frames(det, 400, wire=40, long=False)
    self.assertGreater(len(det.sink.rows), 0)

  def test_filters(self):
    for kw in ({"steer": 30.0}, {"v": 0.5}, {"ori": [0.0, 0.12, 0.0]}, {"ori": []}):
      det = CoastDetector()
      det.sink = ListSink()
      self.run_frames(det, 400, **kw)
      self.assertEqual(det.sink.rows, [], kw)

  def test_grade_correction(self):
    # coasting uphill: part of the measured decel is gravity, the road load excludes it
    det = CoastDetector()
    det.sink = ListSink()
    pitch = 0.02
    self.run_frames(det, 400, a=-0.6, ori=[0.0, pitch, 0.0])
    road_load = det.sink.rows[-1][4]
    self.assertAlmostEqual(road_load, 0.6 - 9.81 * math.sin(pitch), places=3)

  def test_no_sink_is_noop(self):
    det = CoastDetector()
    self.assertFalse(any(self.run_frames(det, 400)))


if __name__ == "__main__":
  unittest.main()
