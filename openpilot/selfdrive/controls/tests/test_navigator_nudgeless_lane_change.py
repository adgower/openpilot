from types import SimpleNamespace

import pytest

from openpilot.cereal import log, messaging
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeState
from openpilot.selfdrive.modeld.constants import ModelConstants


class LaneChangeDrive:
  def __init__(self, enabled=True):
    self.helper = DesireHelper(navigator_nudgeless=enabled)
    self.time = 10_000_000_000
    self.cs = SimpleNamespace(leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=False,
                              navigatorLeftBlindspotClearMonoTime=0, navigatorRightBlindspotClearMonoTime=0,
                              navigatorLeftBlindspotBlockMonoTime=0, navigatorRightBlindspotBlockMonoTime=0,
                              brakePressed=False, steeringPressed=False, steeringTorque=0., vEgo=25.)
    self.model = messaging.new_message("modelV2").modelV2
    self.model.init("laneLines", 4)
    self.model.init("roadEdges", 2)
    for line, y in zip([*self.model.laneLines, *self.model.roadEdges], (-5.4, -1.8, 1.8, 5.4, -7., 7.), strict=True):
      line.x = ModelConstants.X_IDXS
      line.y = [y] * ModelConstants.IDX_N
    self.model.laneLineProbs = [.9] * 4
    self.model.roadEdgeStds = [.2, .2]

  def step(self, *, advance=50_000_000, valid=True, active=True, refresh=True, prob=.8, attentive=True, dm_age=None, driver_frame_id=None, dm=None):
    self.time += advance
    self.model.frameId += 1
    self.model.timestampEof = self.time - 60_000_000
    if refresh:
      self.cs.navigatorLeftBlindspotClearMonoTime = self.time
      self.cs.navigatorRightBlindspotClearMonoTime = self.time
    timing = {} if dm_age is None else {"driver_monitoring_ns": self.time - dm_age,
                                        "driver_frame_id": self.model.frameId if driver_frame_id is None else driver_frame_id}
    self.helper.update(self.cs, active, prob, now_ns=self.time, inputs_valid=valid, model_data=self.model, driver_attentive=attentive,
                       driver_monitor_state=dm, **timing)
    return self.helper.desire

  def signal(self, side="left"):
    self.step()
    setattr(self.cs, side + "Blinker", True)
    self.step()


def test_quick_log_retains_geometry_checks_between_samples_and_resets_for_next_signal():
  drive = LaneChangeDrive()
  nav = drive.helper.navigator

  def snapshot():
    msg = messaging.new_message("drivingModelData")
    nav.write_geometry_report(msg.drivingModelData, drive.time)
    with log.Event.from_bytes(msg.to_bytes()) as recorded:
      meta = recorded.drivingModelData.meta
      return meta.navigatorLaneGeometry.to_dict() if meta._has("navigatorLaneGeometry") else None

  assert snapshot() is None
  drive.signal()
  drive.step()
  drive.step()
  drive.model.laneLineProbs = [.3, .9, .9, .9]
  drive.step()
  drive.model.laneLineProbs = [.9] * 4
  drive.model.roadEdges[0].y = [-3.] * ModelConstants.IDX_N
  drive.step()
  drive.cs.leftBlinker = False
  drive.step()
  evidence = snapshot()
  assert evidence['left'] and evidence['confirmed'] == 3 and evidence['longestClearMs'] == 100
  assert evidence['outerLineUncertain'] == evidence['roadEdgeTooClose'] == 1
  assert evidence['innerLineUncertain'] == 0
  drive.step(advance=1_000_000_000)
  assert snapshot() is None
  drive.signal('right')
  later = snapshot()
  assert not later['left'] and later['signalStartMonoTime'] > evidence['signalStartMonoTime']
  assert later['confirmed'] == 1 and later['outerLineUncertain'] == later['roadEdgeTooClose'] == later['longestClearMs'] == 0


def test_mirror_glance_restarts_timer_and_preserves_blindspot_latch():
  drive = LaneChangeDrive()
  drive.signal()
  for _ in range(8):
    assert drive.step() == log.Desire.none
  drive.cs.steeringPressed, drive.cs.steeringTorque = True, 1.
  assert drive.step(attentive=False) == log.Desire.none
  drive.cs.steeringPressed = False
  for _ in range(10):
    assert drive.step() == log.Desire.none
  assert drive.step() == log.Desire.laneChangeLeft
  occupied = LaneChangeDrive()
  occupied.signal()
  occupied.cs.leftBlindspot = True
  occupied.step(attentive=False)
  occupied.cs.leftBlindspot = False
  assert all(occupied.step() == log.Desire.none for _ in range(30))
  assert occupied.helper.navigator_signal_blocked


def test_pending_prompt_follows_current_hold_reason():
  drive = LaneChangeDrive()
  drive.signal()
  assert drive.helper.navigator.wait_prompt == "waiting"
  assert drive.step(attentive=False) == log.Desire.none
  assert drive.helper.navigator.wait_prompt == "attentionUnconfirmed"
  drive.model.init("roadEdges", 0)
  assert drive.step() == log.Desire.none
  assert drive.helper.navigator.wait_prompt == "laneUnconfirmed"
  drive.model = LaneChangeDrive().model
  assert drive.step() == log.Desire.none
  assert drive.helper.navigator.wait_prompt == "waiting"


@pytest.mark.parametrize(("side","expected"), [("left", log.Desire.laneChangeLeft), ("right", log.Desire.laneChangeRight)])
def test_half_second_requires_full_interval_and_starts_once(side, expected):
  drive = LaneChangeDrive()
  drive.signal(side)
  for _ in range(9):
    assert drive.step() == log.Desire.none
  assert drive.step() == expected
  for _ in range(30):
    drive.step(prob=0.)
  assert drive.helper.desire == log.Desire.none
  assert not drive.helper.navigator_signal_blocked
  assert all(drive.step() == log.Desire.none for _ in range(25))
  setattr(drive.cs, side + "Blinker", False)
  drive.signal(side)
  for _ in range(10):
    result = drive.step()
  assert result == expected


@pytest.mark.parametrize("interrupt", ["occupied","warning_between_ticks","stale","future","never_seen","brake","opposite_torque","side_change",
                                      "hazard","lateral_off","invalid","gap","rewind","speed"])
def test_interruption_requires_fresh_driver_signal(interrupt):
  drive = LaneChangeDrive()
  drive.signal()
  for _ in range(6):
    drive.step()
  cs = drive.cs
  if interrupt == "occupied":
    cs.leftBlindspot = True
  elif interrupt == "warning_between_ticks":
    cs.navigatorLeftBlindspotBlockMonoTime = drive.time + 3_000_000
  elif interrupt in ("stale","future","never_seen"):
    cs.navigatorLeftBlindspotClearMonoTime = {"stale":drive.time-500_000_000, "future":drive.time+90_000_000,"never_seen":0}[interrupt]
  elif interrupt == "brake":
    cs.brakePressed = True
  elif interrupt == "opposite_torque":
    cs.steeringPressed, cs.steeringTorque = True, -1.
  elif interrupt == "side_change":
    cs.leftBlinker, cs.rightBlinker = False, True
  elif interrupt == "hazard":
    cs.rightBlinker = True
  elif interrupt == "speed":
    cs.vEgo = 2.
  assert drive.step(advance={"gap":250_000_000, "rewind":-10_000_000}.get(interrupt, 50_000_000),
                    valid=interrupt!="invalid", active=interrupt!="lateral_off",
                    refresh=interrupt not in ("stale","future","never_seen")) == log.Desire.none
  cs.leftBlindspot = cs.brakePressed = cs.steeringPressed = cs.rightBlinker = False
  cs.leftBlinker, cs.vEgo = True, 25.
  assert all(drive.step() == log.Desire.none for _ in range(22))
  assert drive.helper.navigator_signal_blocked
  cs.leftBlinker = False
  drive.signal()
  for _ in range(10):
    result = drive.step()
  assert result == log.Desire.laneChangeLeft


def test_held_signal_across_startup_or_engagement_is_not_an_intent():
  drive = LaneChangeDrive()
  drive.cs.leftBlinker = True
  assert all(drive.step() == log.Desire.none for _ in range(20))
  assert not drive.helper.navigator_signal_blocked
  drive.cs.leftBlinker = False
  drive.step(active=False)
  drive.cs.leftBlinker = True
  assert all(drive.step() == log.Desire.none for _ in range(20))
  assert not drive.helper.navigator_signal_blocked


@pytest.mark.parametrize("interrupt", [None, "opening_lane", "geometry_lost", "geometry_gap", "monitor_gap", "repeat_monitor", "short_monitor",
                                        "signal_off", "blindspot", "brake", "distracted", "stale_camera", "different_camera", "manual_nudge",
                                        "skipped_road_frame", "skipped_driver_frame", "unknown_driver_frame", "short_geometry",
                                        "missing_road_history", "missing_driver_history"])
def test_verified_half_second_at_actual_model_input(interrupt):
  from openpilot.selfdrive.modeld.modeld import navigator_desire_for_model

  drive = LaneChangeDrive()
  drive.step()
  drive.cs.rightBlinker = True
  drive.model.laneLineProbs = [.9, .9, .9, .1 if interrupt == "opening_lane" else .9]
  drive.step(attentive=False, dm_age=40_000_000)
  for i in range(8):
    drive.model.laneLineProbs = [.9, .9, .9, .1 if interrupt == "geometry_lost" and i == 4 else .9]
    drive.step(advance=105_000_000 if interrupt == "geometry_gap" and i == 5 else 50_000_000,
               attentive=False, dm_age=40_000_000)
  for i in range(10):
    # The driver monitor publishes before the current model frame completes.
    if interrupt == "missing_road_history" and i == 5:
      drive.model.frameId += 1
    drive.step(dm_age=95_000_000 if interrupt == "monitor_gap" and i == 5 else 40_000_000,
               driver_frame_id=drive.model.frameId + 2 if interrupt == "missing_driver_history" and i == 5 else None)
  assert drive.helper.lane_change_state == LaneChangeState.preLaneChange

  now = drive.time + 12_000_000
  dm_stamp = drive.time + 10_000_000
  if interrupt == "repeat_monitor":
    dm_stamp -= 50_000_000
  elif interrupt == "short_monitor":
    dm_stamp -= 1
  drive.cs.canValid, drive.cs.gearShifter = True, "drive"
  drive.cs.brakePressed = interrupt == "brake"
  drive.cs.rightBlindspot = interrupt == "blindspot"
  drive.cs.rightBlinker = interrupt != "signal_off"
  if interrupt == "manual_nudge":
    drive.cs.steeringPressed, drive.cs.steeringTorque = True, -1.
  dm = log.DriverMonitoringState.new_message(activePolicy="vision")
  frame_id = drive.model.frameId + 1
  dm.driverCameraFrameId = 0 if interrupt == "unknown_driver_frame" else frame_id + int(interrupt == "skipped_driver_frame")
  dm.visionPolicyState.faceDetected = True
  dm.visionPolicyState.isDistracted = interrupt == "distracted"
  class Inputs(dict):
    pass
  sm = Inputs(carState=drive.cs, carControl=SimpleNamespace(latActive=True), driverMonitoringState=dm)
  sm.logMonoTime = {"carState": now, "carControl": now, "driverMonitoringState": dm_stamp}
  sm.valid = sm.alive = dict.fromkeys(sm, True)
  previous = messaging.new_message("modelV2", valid=True)
  previous.modelV2.timestampEof = drive.model.timestampEof
  if interrupt == "stale_camera":
    previous.modelV2.timestampEof = now - 300_000_000
  elif interrupt == "different_camera":
    previous.modelV2.timestampEof -= 1
  elif interrupt == "short_geometry":
    drive.helper.navigator.first_lane_image_ns = drive.model.timestampEof - 499_999_999
  result = navigator_desire_for_model(drive.helper, sm, previous, now - 20_000_000, now, frame_id + int(interrupt == "skipped_road_frame"))
  assert result == (log.Desire.laneChangeRight if interrupt is None else log.Desire.none)
  assert drive.helper.navigator_auto_maneuver == (interrupt is None)


@pytest.mark.parametrize("enabled", [False, True])
def test_manual_nudge_keeps_existing_model_input_path(enabled):
  from openpilot.selfdrive.modeld.modeld import navigator_desire_for_model
  drive = LaneChangeDrive(enabled=enabled)
  drive.signal()
  drive.cs.steeringPressed, drive.cs.steeringTorque = True, 1.
  drive.step()
  assert not drive.helper.navigator_auto_pending
  drive.helper.cancel_navigator_maneuver()
  assert navigator_desire_for_model(drive.helper, None, None, 0, 0) == log.Desire.laneChangeLeft


@pytest.mark.parametrize("case", ["clear", "short_pose_before_signal", "long_pose_before_signal", "no_prior_clear", "gap_before_signal", "hard_before_signal",
                                  "short_return", "short_pose", "long_pose", "no_pose", "earlier_eye", "earlier_phone", "earlier_sleep",
                                  "earlier_unknown", "earlier_pose_disagreement", "long_then_short", "missing_dm_frame", "missing_road_frame", "lost_geometry",
                                  "input_eye", "input_phone", "input_sleep", "input_pose", "input_alert", "input_no_face", "input_missing_flags",
                                  "input_stale_dm", "input_duplicate_dm", "input_skip_dm", "input_skip_road", "blindspot", "manual"])
def test_confirm_return_from_pose_only_distraction_at_model_input(case):
  from openpilot.selfdrive.controls.tests.test_navigator_lane_change_inputs import Inputs
  from openpilot.selfdrive.modeld.modeld import navigator_desire_for_model, navigator_driver_attentive

  drive = LaneChangeDrive()
  sm = Inputs()
  dm = sm["driverMonitoringState"]
  vision = dm.visionPolicyState
  flags = vision.distractedTypes

  def observe(advance=50_000_000):
    dm.driverCameraFrameId = drive.model.frameId + 1
    snapshot = dm.as_reader().as_builder()
    assert drive.step(advance=advance, dm_age=40_000_000, dm=snapshot, attentive=navigator_driver_attentive(dm)) == log.Desire.none

  if case == "no_prior_clear":
    drive.step()
  else:
    observe()
  if case.endswith("before_signal"):
    vision.isDistracted = flags.pose = True
    if case == "gap_before_signal":
      drive.model.frameId += 1
    for i in range(13 if case == "long_pose_before_signal" else 3):
      flags.eye = case == "hard_before_signal" and i == 1
      observe()
    flags.eye = False
  drive.cs.rightBlinker = True
  if case == "short_pose":
    # Keep more than half a second of geometry so only the undersized pose interval disqualifies the shortcut.
    for _ in range(4):
      observe()
  if case.startswith("earlier_"):
    problem = case.removeprefix("earlier_")
    if problem == "unknown":
      vision.isDistracted = True
    elif problem == "pose_disagreement":
      flags.pose = True
    else:
      setattr(flags, problem, True)
    observe()
    vision.isDistracted = flags.pose = flags.eye = flags.phone = flags.sleep = False
  if case == "long_then_short":
    vision.isDistracted = flags.pose = True
    for _ in range(15):
      observe()
    vision.isDistracted = flags.pose = False
    # Last pose was at 700 ms, but the first clear observation is outside the 750 ms maximum.
    observe(advance=50_000_001)
  vision.isDistracted = flags.pose = case != "no_pose"
  for i in range({"short_pose": 2, "long_pose": 17}.get(case, 6)):
    if i == 1 and case == "missing_road_frame":
      drive.model.frameId += 1
    if i == 1 and case == "missing_dm_frame":
      assert drive.step(dm_age=40_000_000, driver_frame_id=0, dm=dm, attentive=False) == log.Desire.none
    if i == 1 and case == "lost_geometry":
      drive.model.laneLineProbs = [.9, .9, .9, .1]
    if case == "no_pose":
      # Without an observed pose-only interruption, the full attention interval applies.
      vision.faceDetected = False
    observe()
    drive.model.laneLineProbs = [.9] * 4
  vision.faceDetected = True
  vision.isDistracted = flags.pose = False
  for _ in range(7):
    observe()

  now = drive.time + 12_000_000
  dm.driverCameraFrameId = drive.model.frameId + 1
  if case in ("input_eye", "input_phone", "input_sleep", "input_pose"):
    setattr(flags, case.removeprefix("input_"), True)
  elif case == "input_alert":
    dm.alertLevel = "one"
  elif case == "input_no_face":
    vision.faceDetected = False
  elif case == "input_missing_flags":
    dm = log.DriverMonitoringState.new_message(activePolicy="vision", driverCameraFrameId=drive.model.frameId + 1)
    dm.visionPolicyState.faceDetected = True
    sm["driverMonitoringState"] = dm
  elif case == "input_duplicate_dm":
    dm.driverCameraFrameId -= 1
  elif case == "input_skip_dm":
    dm.driverCameraFrameId += 1
  drive.cs.gearShifter, drive.cs.canValid = "drive", True
  drive.cs.rightBlindspot = case == "blindspot"
  drive.cs.steeringPressed = case == "manual"
  sm["carState"], sm["carControl"] = drive.cs, SimpleNamespace(latActive=True)
  sm.logMonoTime = dict.fromkeys(sm.logMonoTime, now)
  sm.logMonoTime["driverMonitoringState"] = drive.time + 10_000_000 - int(case == "short_return")
  if case == "input_stale_dm":
    sm.logMonoTime["driverMonitoringState"] -= 80_000_000
  prior = messaging.new_message("modelV2", valid=True)
  prior.modelV2.timestampEof = drive.model.timestampEof
  desire = navigator_desire_for_model(drive.helper, sm, prior, now - 20_000_000, now, drive.model.frameId + 1 + int(case == "input_skip_road"))
  assert desire == (log.Desire.laneChangeRight if case in ("clear", "short_pose_before_signal") else log.Desire.none)


@pytest.mark.parametrize(("problem", "reason"), [
  ("missing_lines", "invalidGeometry"), ("low_outer", "outerLineUncertain"), ("low_inner", "innerLineUncertain"),
  ("wrong_side", "tooNarrow"), ("too_narrow", "tooNarrow"), ("too_wide", "tooWide"),
  ("road_edge", "roadEdgeTooClose"), ("uncertain_edge", "roadEdgeTooClose"),
  ("short_y", "invalidGeometry"), ("nonfinite", "invalidGeometry"), ("negative_std", "invalidGeometry"), ("wrong_x", "invalidGeometry"),
])
def test_geometry_vetoes_automatic_start_and_allows_deliberate_nudge(problem, reason):
  drive = LaneChangeDrive()
  m = drive.model
  if problem == "missing_lines":
    m.init("laneLines", 0)
  elif problem in ("low_outer", "low_inner"):
    probs = list(m.laneLineProbs)
    probs[int(problem=="low_inner")] = .69
    m.laneLineProbs = probs
  elif problem in ("wrong_side","too_narrow","too_wide","nonfinite"):
    ys = list(m.laneLines[0].y)
    ys[9] = {"wrong_side":0., "too_narrow":-4.4, "too_wide":-7.0, "nonfinite":float("nan")}[problem]
    m.laneLines[0].y = ys
  elif problem == "road_edge":
    m.roadEdges[0].y = [-4.9] * ModelConstants.IDX_N
  elif problem in ("uncertain_edge","negative_std"):
    m.roadEdgeStds = [1.3 if problem=="uncertain_edge" else -.1, .2]
  elif problem == "short_y":
    m.laneLines[1].y = [-1.8] * 5
  else:
    m.roadEdges[0].x = [0.] * ModelConstants.IDX_N
  drive.signal()
  assert all(drive.step() == log.Desire.none for _ in range(15))
  assert drive.helper.navigator.geometry_counts[reason] == 16
  assert not drive.helper.navigator_signal_blocked
  drive.cs.steeringPressed, drive.cs.steeringTorque = True, 1.
  assert drive.step() == log.Desire.laneChangeLeft


def test_missing_geometry_restarts_clear_interval_and_ignores_opposite_side_warning():
  drive = LaneChangeDrive()
  drive.cs.rightBlindspot = True
  drive.signal()
  for _ in range(7):
    drive.step()
  drive.model.laneLineProbs = [.5, .9, .9, .9]
  drive.step()
  drive.model.laneLineProbs = [.9] * 4
  for _ in range(10):
    assert drive.step() == log.Desire.none
  assert drive.step() == log.Desire.laneChangeLeft


def test_timeout_does_not_issue_a_delayed_request():
  drive = LaneChangeDrive()
  drive.model.roadEdgeStds = [3., .2]
  drive.signal()
  for _ in range(205):
    assert drive.step() == log.Desire.none
  drive.model.roadEdgeStds = [.2, .2]
  assert all(drive.step() == log.Desire.none for _ in range(15))
  assert drive.helper.navigator_signal_blocked


def test_toggle_off_default_stock_driver_nudge():
  drive = LaneChangeDrive(enabled=False)
  drive.signal()
  assert all(drive.step() == log.Desire.none for _ in range(30))
  drive.cs.steeringPressed, drive.cs.steeringTorque = True, 1.
  drive.helper.update(drive.cs, True, .8)
  assert drive.helper.lane_change_state == LaneChangeState.laneChangeStarting


def test_complete_with_held_signal_never_readvertises_pre_lane_change():
  drive = LaneChangeDrive()
  drive.signal()
  for _ in range(10):
    drive.step()
  assert drive.helper.lane_change_state == LaneChangeState.laneChangeStarting
  for _ in range(15):
    drive.step(prob=0.)
    assert drive.helper.lane_change_state != LaneChangeState.preLaneChange


@pytest.mark.parametrize("side_bsm", ["left","right"])
def test_warning_prevents_even_explicit_nudge_until_signal_reset(side_bsm):
  drive = LaneChangeDrive()
  drive.signal(side_bsm)
  setattr(drive.cs, side_bsm + "Blindspot", True)
  drive.cs.steeringPressed, drive.cs.steeringTorque = True, 1. if side_bsm == "left" else -1.
  assert drive.step() == log.Desire.none
  setattr(drive.cs, side_bsm + "Blindspot", False)
  assert all(drive.step() == log.Desire.none for _ in range(12))
  assert drive.helper.navigator_signal_blocked


def test_blocked_state_exposed_only_while_single_blinker():
  drive = LaneChangeDrive()
  drive.signal()
  drive.cs.brakePressed = True
  drive.step()
  assert drive.helper.navigator_signal_blocked
  drive.cs.rightBlinker = True
  drive.step()
  assert not drive.helper.navigator_signal_blocked
  drive.cs.leftBlinker, drive.cs.rightBlinker = False, False
  drive.step()
  assert not drive.helper.navigator_signal_blocked


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("when", ["first_signal_interval", "still_blocked_at_last_off", "recovered_before_last_off"])
def test_warning_at_first_signal_edge(side, when):
  drive = LaneChangeDrive()
  block_field = f"navigator{side.title()}BlindspotBlockMonoTime"
  if when != "first_signal_interval":
    setattr(drive.cs, block_field, drive.time)
  if when == "still_blocked_at_last_off":
    setattr(drive.cs, side + "Blindspot", True)
  drive.step()  # last sampled signal-off state
  setattr(drive.cs, side + "Blinker", True)
  setattr(drive.cs, side + "Blindspot", False)
  if when == "first_signal_interval":
    # A brief warning then a healthy packet both arrived before the first
    # model update seeing the signal. Ford's latest boolean is already clear.
    setattr(drive.cs, block_field, drive.time + 20_000_000)
  drive.step()
  for _ in range(10):
    desire = drive.step()
  expected = log.Desire.laneChangeLeft if side == "left" else log.Desire.laneChangeRight
  if when == "recovered_before_last_off":
    assert desire == expected
  else:
    assert desire == log.Desire.none
    assert drive.helper.navigator_signal_blocked
    assert all(drive.step() == log.Desire.none for _ in range(12))
    setattr(drive.cs, side + "Blinker", False)
    drive.signal(side)
    for _ in range(10):
      desire = drive.step()
    assert desire == expected


@pytest.mark.parametrize("bad_speed", [float("nan"), float("inf")])
def test_nonfinite_speed_cannot_request_steering(bad_speed):
  drive = LaneChangeDrive()
  drive.signal()
  drive.cs.vEgo = bad_speed
  assert all(drive.step() == log.Desire.none for _ in range(15))


@pytest.mark.parametrize("interruption", ["none", "warning", "pedal", "cancel", "opposite", "distracted", "no_face",
                                         "camera_gap", "stale_eof", "repeated_frame"])
def test_first_automatic_pulse_at_model_input(interruption):
  from openpilot.selfdrive.modeld.modeld import navigator_desire_for_model
  from openpilot.selfdrive.controls.tests.test_navigator_lane_change_inputs import Inputs
  drive = LaneChangeDrive()
  drive.signal()
  for _ in range(10):
    drive.step()
  assert drive.helper.desire == log.Desire.laneChangeLeft
  sm = Inputs()
  current = drive.time + (155_000_000 if interruption == "camera_gap" else 50_000_000)
  # These are the messages polled at the start of the next camera frame.
  sm["carState"] = drive.cs
  sm["carState"].gearShifter, sm["carState"].canValid = "drive", True
  sm["carControl"] = SimpleNamespace(latActive=True)
  sm.logMonoTime = dict.fromkeys(sm.logMonoTime, current)
  prior = messaging.new_message("modelV2", valid=True)
  prior.modelV2.timestampEof = drive.time - (245_000_000 if interruption == "stale_eof" else 35_000_000)
  frame_eof = prior.modelV2.timestampEof if interruption == "repeated_frame" else current - 15_000_000
  if interruption == "warning":
    drive.cs.navigatorLeftBlindspotBlockMonoTime = drive.time + 5_000_000
    drive.cs.navigatorLeftBlindspotClearMonoTime = current - 10_000_000
  elif interruption == "pedal":
    drive.cs.brakePressed = True
  elif interruption == "opposite":
    drive.cs.steeringPressed, drive.cs.steeringTorque = True, -1.
  elif interruption == "cancel":
    sm["carControl"].latActive = False
  elif interruption == "distracted":
    sm["driverMonitoringState"].visionPolicyState.isDistracted = True
  elif interruption == "no_face":
    sm["driverMonitoringState"].visionPolicyState.faceDetected = False
  desire = navigator_desire_for_model(drive.helper, sm, prior, frame_eof, current)
  if interruption == "none":
    assert desire == log.Desire.laneChangeLeft
    # Failed inference cannot repeat the pulse after switching models.
    drive.helper.cancel_navigator_maneuver()
  else:
    assert desire == log.Desire.none
  assert drive.helper.desire == log.Desire.none
  assert all(drive.step() == log.Desire.none for _ in range(20))


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("case", ["short", "held", "expires_in_maneuver", "opposite_signal", "no_new_signal", "held_torque", "brief_release",
                                  "signal_off", "opposing_torque", "blindspot_between_frames", "brake", "inactive", "stale_car", "stale_monitor",
                                  "distracted", "delayed_image", "missed_image", "failed_inference", "fallback_after_delivery", "timeout"])
def test_repeat_signal_needs_new_steering_confirmation_at_model_input(side, case):
  from openpilot.selfdrive.modeld.modeld import navigator_desire_for_model
  from openpilot.selfdrive.controls.tests.test_navigator_lane_change_inputs import Inputs

  drive = LaneChangeDrive()
  cs, dh = drive.cs, drive.helper
  signal = side + "Blinker"
  other_signal = "rightBlinker" if side == "left" else "leftBlinker"
  effort = 1. if side == "left" else -1.
  expected = log.Desire.laneChangeLeft if side == "left" else log.Desire.laneChangeRight
  drive.signal(side)
  for _ in range(10):
    drive.step()
  assert dh.desire == expected
  if case != "no_new_signal":
    setattr(cs, signal, False)
  drive.step()
  setattr(cs, other_signal if case == "opposite_signal" else signal, True)
  cs.steeringPressed, cs.steeringTorque = True, -effort if case == "opposite_signal" else effort
  for _ in range(12):
    drive.step()
  if case == "expires_in_maneuver":
    setattr(cs, signal, False)
  drive.step(prob=0.)
  if case in ("no_new_signal", "opposite_signal", "expires_in_maneuver"):
    assert dh.lane_change_state == LaneChangeState.off
    return
  assert dh.lane_change_state == LaneChangeState.preLaneChange
  assert dh.navigator.wait_prompt == "stock"

  for _ in range(4):
    assert drive.step() == log.Desire.none  # Prior maneuver's sustained steering cannot confirm the second signal.
  cs.steeringPressed = case == "held_torque"
  samples = 1 if case == "brief_release" else 30 if case == "held" else 201 if case == "timeout" else 3
  for _ in range(samples):
    assert drive.step() == log.Desire.none
  now = drive.time + 12_000_000
  cs.steeringPressed = True
  cs.steeringTorque = -effort if case == "opposing_torque" else effort
  cs.canValid, cs.gearShifter = True, "drive"
  cs.brakePressed = case == "brake"
  if case == "signal_off":
    setattr(cs, signal, False)
  if case == "blindspot_between_frames":
    setattr(cs, "navigator" + side.title() + "BlindspotBlockMonoTime", now - 2)
    setattr(cs, "navigator" + side.title() + "BlindspotClearMonoTime", now - 1)
  sm = Inputs()
  sm["carState"], sm["carControl"] = cs, SimpleNamespace(latActive=case != "inactive")
  sm["driverMonitoringState"].visionPolicyState.isDistracted = case == "distracted"
  sm.logMonoTime = dict.fromkeys(sm.logMonoTime, now)
  if case in ("stale_car", "stale_monitor"):
    sm.logMonoTime["carState" if case == "stale_car" else "driverMonitoringState"] -= 300_000_000
  previous = messaging.new_message("modelV2", valid=True)
  previous.modelV2.timestampEof = drive.model.timestampEof
  camera_ns = now - 20_000_000
  frame = drive.model.frameId + 1 + int(case == "missed_image")
  result = navigator_desire_for_model(dh, sm, previous, camera_ns, now + (100_000_000 if case == "delayed_image" else 0), frame)
  assert result == (expected if case in ("short", "held", "failed_inference", "fallback_after_delivery") else log.Desire.none)
  assert not dh.navigator_auto_maneuver
  assert (dh.lane_change_state == LaneChangeState.laneChangeStarting) == (result == expected)
  if case in ("failed_inference", "fallback_after_delivery"):
    if case == "fallback_after_delivery":
      dh.navigator_auto_pending = False
      assert drive.step() == expected
    dh.cancel_navigator_maneuver()  # same failure branch used when Chestnut switches to the small model
    assert dh.desire == log.Desire.none
    assert dh.lane_change_state == LaneChangeState.off
    assert all(drive.step() == log.Desire.none for _ in range(15))
    assert dh.navigator_signal_blocked
  # A nudge rejected at delivery must not become a request when the next frame arrives.
  if result == log.Desire.none:
    for _ in range(5):
      assert drive.step() == log.Desire.none


@pytest.mark.parametrize("side,torque", [("left", 1.), ("right", -1.)])
def test_held_through_engagement_cannot_become_a_timed_start(side, torque):
  drive = LaneChangeDrive()
  drive.cs.steeringPressed, drive.cs.steeringTorque = True, torque
  drive.step(active=False)
  drive.step(active=True)
  setattr(drive.cs, side + "Blinker", True)
  for _ in range(14):
    assert drive.step() == log.Desire.none
  setattr(drive.cs, side + "Blinker", False)
  drive.cs.steeringPressed = False
  drive.step()
  setattr(drive.cs, side + "Blinker", True)
  assert drive.step() == log.Desire.none
  drive.cs.steeringPressed = True
  assert drive.step() == getattr(log.Desire, "laneChange" + side.title())
  assert not drive.helper.navigator_auto_maneuver


@pytest.mark.parametrize("interruption", ["single", "repeat", "two_distances", "low_confidence", "road_edge", "too_narrow",
                                          "second_gap", "stale_return", "frame_skipped", "distraction", "blindspot", "brake"])
def test_single_width_dip_does_not_count_as_clear_time(interruption):
  from openpilot.selfdrive.controls.lib.navigator_lane_change import GEOMETRY_INDICES

  drive = LaneChangeDrive()
  drive.signal()
  for _ in range(6):
    assert drive.step() == log.Desire.none
  outer = drive.model.laneLines[0]
  ys = list(outer.y)
  ys[GEOMETRY_INDICES[0]] = -1.8 - (2.70 if interruption == "too_narrow" else 2.74)
  if interruption == "two_distances":
    ys[GEOMETRY_INDICES[1]] = ys[GEOMETRY_INDICES[0]]
  outer.y = ys
  if interruption == "low_confidence":
    drive.model.laneLineProbs = [.84, .9, .9, .9]
  if interruption == "road_edge":
    drive.model.roadEdges[0].y = [-4.] * ModelConstants.IDX_N
  drive.cs.leftBlindspot = interruption == "blindspot"
  drive.cs.brakePressed = interruption == "brake"
  assert drive.step(attentive=interruption != "distraction") == log.Desire.none
  if interruption == "repeat":
    assert drive.step() == log.Desire.none
  outer.y = [-5.4] * ModelConstants.IDX_N
  drive.model.laneLineProbs = [.9] * 4
  drive.model.roadEdges[0].y = [-7.] * ModelConstants.IDX_N
  drive.cs.leftBlindspot = drive.cs.brakePressed = False
  if interruption == "frame_skipped":
    drive.model.frameId += 1
  for i in range(11):
    if interruption == "second_gap" and i == 2:
      outer.y = ys
    else:
      outer.y = [-5.4] * ModelConstants.IDX_N
    desire = drive.step(advance=90_000_000 if interruption == "stale_return" and i == 0 else 50_000_000)
    if desire != log.Desire.none:
      assert desire == log.Desire.laneChangeLeft
      assert i == (4 if interruption == "single" else 10)
      break
  else:
    assert interruption in ("second_gap", "blindspot", "brake")


@pytest.mark.parametrize("side,effort", [("left", 1.), ("right", -1.)])
def test_steering_held_before_unattended_signal_needs_new_confirmation(side, effort):
  from openpilot.selfdrive.modeld.modeld import navigator_desire_for_model
  from openpilot.selfdrive.controls.tests.test_navigator_lane_change_inputs import Inputs

  drive = LaneChangeDrive()
  cs, dh = drive.cs, drive.helper
  cs.steeringPressed, cs.steeringTorque = True, effort
  drive.step()
  setattr(cs, side + "Blinker", True)
  for _ in range(34):
    assert drive.step(attentive=False) == log.Desire.none
  for _ in range(12):
    assert drive.step() == log.Desire.none  # Looking forward again is not a fresh nudge.
  cs.steeringPressed = False
  for _ in range(12):
    assert drive.step() == log.Desire.none  # Releasing the wheel cannot queue an automatic start.

  sm = Inputs()
  cs.steeringPressed, cs.canValid, cs.gearShifter = True, True, "drive"
  sm["carState"], sm["carControl"] = cs, SimpleNamespace(latActive=True)
  now = drive.time + 12_000_000
  sm.logMonoTime = dict.fromkeys(sm.logMonoTime, now)
  prior = messaging.new_message("modelV2", valid=True)
  prior.modelV2.timestampEof = drive.model.timestampEof
  result = navigator_desire_for_model(dh, sm, prior, now - 22_000_000, now, drive.model.frameId + 1)
  assert result == getattr(log.Desire, "laneChange" + side.title())
  assert not dh.navigator_auto_maneuver


@pytest.mark.parametrize("held,attentive", [(False, False), (True, True)])
def test_fresh_or_attentive_nudge_still_starts(held, attentive):
  drive = LaneChangeDrive()
  drive.cs.steeringPressed, drive.cs.steeringTorque = held, 1.
  drive.step()
  drive.cs.leftBlinker = True
  drive.step(attentive=attentive)
  drive.cs.steeringPressed = True
  assert drive.step() == log.Desire.laneChangeLeft
  assert not drive.helper.navigator_auto_maneuver
