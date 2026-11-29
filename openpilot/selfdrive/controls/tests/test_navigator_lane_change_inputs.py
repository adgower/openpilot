from types import SimpleNamespace

import pytest
from opendbc.car.ford.values import FordFlags
from opendbc.car.structs import car
from openpilot.cereal import log, messaging
from openpilot.selfdrive.modeld.modeld import navigator_driver_attentive, navigator_lane_change_inputs_valid, navigator_nudgeless_enabled
from openpilot.selfdrive.selfdrived.events import pre_lane_change_alert


NOW = 4_500_000_000


class Inputs(dict):
  def __init__(self):
    super().__init__(carState=car.CarState.new_message(canValid=True, gearShifter="drive"),
                     driverMonitoringState=log.DriverMonitoringState.new_message(activePolicy="vision"))
    self["driverMonitoringState"].visionPolicyState.faceDetected = True
    services = ("carState", "carControl", "driverMonitoringState")
    self.logMonoTime = dict.fromkeys(services, NOW)
    self.alive = dict.fromkeys(services, True)
    self.valid = dict.fromkeys(services, True)


def test_feature_requires_preference_and_supported_car():
  cp = car.CarParams.new_message(brand="ford", carFingerprint="LINCOLN_NAVIGATOR_MK4", flags=int(FordFlags.CANFD | FordFlags.HAS_BSM))
  enabled = SimpleNamespace(get_bool=lambda key: key == "FordPrefNudgelessLaneChange")
  assert navigator_nudgeless_enabled(cp, enabled)
  assert not navigator_nudgeless_enabled(cp, SimpleNamespace(get_bool=lambda key: False))
  for field, value in (("passive", True), ("dashcamOnly", True), ("flags", int(FordFlags.CANFD)), ("carFingerprint", "FORD_EXPEDITION_MK4")):
    alt = cp.as_reader().as_builder()
    setattr(alt, field, value)
    assert not navigator_nudgeless_enabled(alt, enabled)


def camera():
  msg = messaging.new_message("modelV2", valid=True)
  msg.modelV2.timestampEof = NOW - 50_000_000
  return msg


@pytest.mark.parametrize("service,limit", [("carState", 150_000_000), ("carControl", 150_000_000), ("driverMonitoringState", 250_000_000)])
def test_require_current_inputs(service, limit):
  sm, msg = Inputs(), camera()
  for age, expected in ((0, True), (limit, True), (limit + 1, False), (-1, False), (NOW, False)):
    sm.logMonoTime[service] = NOW - age
    assert navigator_lane_change_inputs_valid(sm, msg, NOW) == expected
  sm.logMonoTime[service] = NOW
  for validity in (sm.alive, sm.valid):
    validity[service] = False
    assert not navigator_lane_change_inputs_valid(sm, msg, NOW)
    validity[service] = True


def test_camera_vehicle_and_driver_gates():
  sm, msg = Inputs(), camera()
  msg.valid = False
  assert not navigator_lane_change_inputs_valid(sm, msg, NOW)
  msg.valid = True
  for stamp in (0, NOW + 1, NOW - 250_000_001):
    msg.modelV2.timestampEof = stamp
    assert not navigator_lane_change_inputs_valid(sm, msg, NOW)
  msg.modelV2.timestampEof = NOW
  cs, dm = sm["carState"], sm["driverMonitoringState"]
  for obj, field, value in [(cs, "gearShifter", "park"), (cs, "canValid", False), (dm, "alertLevel", "one"),
                            (dm, "lockout", True), (dm, "alwaysOnLockout", True), (dm, "noResponseForceDecel", True)]:
    assert navigator_lane_change_inputs_valid(sm, msg, NOW)
    saved = getattr(obj, field)
    setattr(obj, field, value)
    assert not navigator_lane_change_inputs_valid(sm, msg, NOW)
    setattr(obj, field, saved)
  for obj, field, value in ((dm, "activePolicy", "wheeltouch"), (dm.visionPolicyState, "isDistracted", True),
                            (dm.visionPolicyState, "faceDetected", False)):
    assert navigator_driver_attentive(dm)
    saved = getattr(obj, field)
    setattr(obj, field, value)
    assert not navigator_driver_attentive(dm)
    setattr(obj, field, saved)


@pytest.mark.parametrize("mici", [True, False])
@pytest.mark.parametrize("side", ["Left", "Right"])
def test_serialized_lane_prompt(mici, side):
  callback = pre_lane_change_alert(side, mici)
  for mode, text in [("stock", f"Steer {side}"), ("waiting", "Lane Change Pending"), ("signalAgain", "Cancel and Signal Again"),
                     ("laneUnconfirmed", f"{side} Lane Unconfirmed"), ("attentionUnconfirmed", "Checking Driver Attention")]:
    msg = camera()
    if mode != "stock":
      msg.modelV2.meta.navigatorLaneChangePrompt = mode
    with log.Event.from_bytes(msg.to_bytes()) as event:
      alert = callback(None, None, {"modelV2": event.modelV2}, False, 0, None)
      assert alert.alert_text_1.startswith(text)
      if mode == "laneUnconfirmed":
        assert alert.alert_text_2 == (f"If Clear, Nudge {side}" if mici else "")
      elif mode == "attentionUnconfirmed":
        assert alert.alert_text_2 == ("Look Ahead When Ready" if mici else "")
