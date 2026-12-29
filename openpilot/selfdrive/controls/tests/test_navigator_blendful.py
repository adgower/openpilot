import math
from itertools import pairwise

import pytest
from opendbc.car.ford.values import FordFlags
from opendbc.car.structs import car
from openpilot.cereal import messaging
from openpilot.selfdrive.controls.lib.navigator_blendful import (CONFIRM_NS, GRID, MAX_ADJUSTMENT, MAX_FRAME_AGE_NS, MAX_RATE,
                                                              NavigatorBlendful, SteeringTarget, supported)
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.modeld.modeld import model_submaster, navigator_blendful_ready

DT = 50_000_000


def scene(offset=.3, speed=35.):
  cs = car.CarState.new_message(canValid=True, gearShifter="drive", vEgo=speed)
  m = messaging.new_message("modelV2", valid=True).modelV2
  m.timestampEof = 1_000_000_000
  m.init("laneLines", 4)
  m.laneLines[1].y = [offset - 1.8] * len(GRID)
  m.laneLines[2].y = [offset + 1.8] * len(GRID)
  m.laneLineProbs = [0., .95, .95, 0.]
  m.laneLineStds = [0., .1, .1, 0.]
  m.position.x = [float(t * speed) for t in ModelConstants.T_IDXS]
  m.position.y = [0.] * len(GRID)
  m.action.desiredAcceleration = -.24
  m.action.shouldStop = True
  return m, cs


def advance(policy, m, cs, n):
  for _ in range(n):
    m.timestampEof += DT
    yield policy.update(m, cs, True)


def test_only_exact_navigator():
  cp = car.CarParams.new_message(brand="ford", carFingerprint="LINCOLN_NAVIGATOR_MK4", flags=int(FordFlags.CANFD), fingerprintSource="fw")
  assert supported(cp) and not supported(None)
  for key, val in [("flags", 0), ("passive", True), ("dashcamOnly", True), ("fuzzyFingerprint", True),
                   ("fingerprintSource", "can"), ("carFingerprint", "FORD_EXPEDITION_MK4")]:
    other = cp.as_reader().as_builder()
    setattr(other, key, val)
    assert not supported(other)


@pytest.mark.parametrize("offset", [-.3, .3])
@pytest.mark.parametrize("speed", [5., 17., 35., 38.])
def test_signed_offset_and_preserved_action(offset, speed):
  m, cs = scene(offset, speed)
  changes = list(advance(NavigatorBlendful(), m, cs, 50))
  assert changes[:6] == [0.] * 6
  assert max(abs(a - b) for a, b in pairwise(changes)) <= MAX_RATE * .05
  assert changes[-1] == pytest.approx(math.copysign(.03, offset), abs=1e-6)
  m.meta.navigatorBlendfulAccel = changes[-1]
  command = SteeringTarget().update(m, cs, m.timestampEof + DT, True)
  assert command * speed**2 == pytest.approx(changes[-1])
  assert m.action.desiredCurvature == 0. and m.action.desiredAcceleration == pytest.approx(-.24) and m.action.shouldStop


@pytest.mark.parametrize("key,value", [("leftBlinker", True), ("rightBlinker", True), ("steeringPressed", True), ("brakePressed", True),
                                        ("gearShifter", "park"), ("vEgo", 4.99), ("canValid", False), ("vEgo", math.nan)])
def test_drop_and_requalify_between_frames(key, value):
  m, cs = scene()
  consumer = SteeringTarget()
  m.meta.navigatorBlendfulAccel = .02
  assert consumer.update(m, cs, m.timestampEof, True) > 0
  override = cs.as_reader().as_builder()
  setattr(override, key, value)
  assert consumer.update(m, override, m.timestampEof + 10_000_000, True) == 0.
  assert consumer.update(m, cs, m.timestampEof + 20_000_000, True) == 0.
  m.timestampEof += CONFIRM_NS + DT
  assert consumer.update(m, cs, m.timestampEof, True) > 0
  assert NavigatorBlendful().update(m, override, True) == 0.


@pytest.mark.parametrize("failure", ["drop", "laneChange", "curve", "uncertain", "missing", "split", "nonfinite",
                                     "reversed", "crossing", "jump", "timing", "inactive"])
def test_invalidate_previous_bias(failure):
  m, cs = scene()
  policy = NavigatorBlendful()
  assert list(advance(policy, m, cs, 20))[-1] > 0.
  if failure == "drop":
    m.laneLineProbs[1] = .74
  elif failure == "laneChange":
    m.meta.laneChangeState = "preLaneChange"
  elif failure == "curve":
    m.action.desiredCurvature = .9 / cs.vEgo**2
  elif failure == "uncertain":
    m.laneLineStds[2] = 0.
  elif failure == "missing":
    m.laneLines[1].y = []
  elif failure == "split":
    m.laneLines[2].y = [2.1] + [3.] * 32
  elif failure == "nonfinite":
    m.position.y[11] = math.nan
  elif failure == "reversed":
    m.laneLines[1].y = [2.3] * 33
  elif failure == "crossing":
    m.position.y = [.45] * 33
  elif failure == "jump":
    m.laneLines[1].y = [-2.1] * 33
    m.laneLines[2].y = [1.5] * 33
  elif failure == "timing":
    m.timestampEof += DT
  m.timestampEof += DT
  assert policy.update(m, cs, failure != "inactive") == 0.
  new, _ = scene()
  new.timestampEof = m.timestampEof
  assert list(advance(policy, new, cs, 5)) == [0.] * 5


def test_only_repeated_sustained_corrections_and_no_reinforcement():
  for sparse in (True, False):
    m, cs = scene(offset=0.)
    policy = NavigatorBlendful()
    adjusted = False
    for frame in range(90):
      request = (.30 if frame < 24 else -.30 if frame < 39 else .30 if frame < 57 else -.30 if frame < 74 else 0.)
      if sparse and frame not in (10, 25, 40, 57):
        request = 0.
      m.action.desiredCurvature = request / cs.vEgo**2
      delta = next(advance(policy, m, cs, 1))
      assert request * delta <= 0. and abs(delta) <= min(.18 * abs(request) + 1e-7, MAX_ADJUSTMENT)
      adjusted |= bool(delta)
    assert adjusted == (not sparse)


def test_damping_fades_on_small_lane_estimate_changes():
  policy = NavigatorBlendful()
  m, cs = scene(.04)
  for request in (.1, -.1, .1):
    m.action.desiredCurvature = request / cs.vEgo**2
    last = list(advance(policy, m, cs, 20))[-1]
  assert last == pytest.approx(-.018)
  for offset in (.05, .06, .07, .075, .081):
    m.laneLines[1].y = [offset - 1.8] * len(GRID)
    m.laneLines[2].y = [offset + 1.8] * len(GRID)
    current = next(advance(policy, m, cs, 1))
    assert 0 < current - last <= MAX_RATE * .05
    last = current
  assert last > 0.


def test_off_center_damping_stops_before_path_crosses_center():
  policy = NavigatorBlendful()
  m, cs = scene(.11)
  for request in (-.1, .1, -.1):
    m.action.desiredCurvature = request / cs.vEgo**2
    list(advance(policy, m, cs, 20))
  assert policy.damping == pytest.approx(.018)
  for planned, expected in ((.085, .009), (.11, 0.), (.14, 0.)):
    m.position.y = [planned] * len(GRID)
    next(advance(policy, m, cs, 1))
    assert policy.damping == pytest.approx(expected, abs=1e-6)
  m.position.y = [.19] * len(GRID)
  assert next(advance(policy, m, cs, 1)) == 0.


def test_consumer_rejects_old_future_malformed_and_maneuver():
  m, cs = scene()
  m.action.desiredCurvature = .0001
  for delta, age, valid in [(.01, -1, True), (.01, MAX_FRAME_AGE_NS+1, True), (.01, DT, False), (.07, DT, True), (math.nan, DT, True)]:
    m.meta.navigatorBlendfulAccel = delta
    assert SteeringTarget().update(m, cs, m.timestampEof + age, valid) == m.action.desiredCurvature


def test_camera_rate_inputs_and_saturation():
  sm = model_submaster()
  msgs = {s: messaging.new_message(s, valid=True)
          for s in ("carState", "carControl", "controlsState", "driverMonitoringState", "extrinsicsCalibration")}
  msgs["carState"].carState.canValid = True
  msgs["carState"].carState.gearShifter = "drive"
  msgs["carControl"].carControl.latActive = True
  angle = msgs["controlsState"].controlsState.lateralControlState.init("angleState")
  angle.active = True
  dm = msgs["driverMonitoringState"].driverMonitoringState
  dm.activePolicy = "vision"
  dm.visionPolicyState.faceDetected = True
  msgs["extrinsicsCalibration"].extrinsicsCalibration.calStatus = "calibrated"
  model = messaging.new_message("modelV2", valid=True)
  for frame in range(101):
    now = 1_000_000_000 + frame * DT
    updates = [v for s, v in msgs.items() if s != "extrinsicsCalibration" or frame % 5 == 0]
    for msg in updates:
      msg.logMonoTime = now
    sm.update_msgs(now / 1e9, updates)
  model.modelV2.timestampEof = now - DT
  assert navigator_blendful_ready(sm, model, now)
  angle.saturated = True
  assert not navigator_blendful_ready(sm, model, now)
  angle.saturated = False
  dm.visionPolicyState.isDistracted = True
  assert not navigator_blendful_ready(sm, model, now)
  dm.visionPolicyState.isDistracted = False
  sm.logMonoTime["controlsState"] = now - MAX_FRAME_AGE_NS - 1
  assert not navigator_blendful_ready(sm, model, now)
