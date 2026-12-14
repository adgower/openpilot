from types import SimpleNamespace

import pytest
from opendbc.car.ford.values import FordFlags
from opendbc.car.structs import car
from openpilot.cereal import log, messaging
from openpilot.selfdrive.modeld.modeld import navigator_driver_attentive, navigator_lane_change_inputs_valid, navigator_nudgeless_enabled
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import ET, EVENTS, EventName, Events, pre_lane_change_alert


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
  sm = Inputs()
  sm.frame = 0
  expected = {
    "stock": (f"Steer {side}", "Confirm Lane Change") if mici else (f"Steer {side} to Start Lane Change Once Safe", ""),
    "waiting": (f"{side} Signal Received", "Checking Conditions") if mici else ("Lane Change Pending", ""),
    "laneUnconfirmed": (f"{side} Signal Received", f"If Clear, Nudge {side}") if mici else (f"{side} Lane Unconfirmed", ""),
    "attentionUnconfirmed": (f"{side} Signal Received", "Checking Conditions") if mici else ("Checking Driver Attention", ""),
    "signalAgain": ("Cancel and Signal Again", "Check Adjacent Lane" if mici else ""),
  }
  for mode, text in expected.items():
    msg = camera()
    msg.modelV2.meta.navigatorLaneChangePrompt = mode
    with log.Event.from_bytes(msg.to_bytes()) as event:
      sm["modelV2"] = event.modelV2
      alert = callback(None, None, sm, False, 0, None)
      assert (alert.alert_text_1, alert.alert_text_2) == text
      sm.frame += 1


@pytest.mark.parametrize("side", ["Left", "Right"])
def test_mici_blocked_prompt_during_manual_steering(side):
  sm = Inputs()
  sm["modelV2"] = camera().modelV2
  sm["modelV2"].meta.navigatorLaneChangePrompt = "signalAgain"
  cs = sm["carState"]
  callback = pre_lane_change_alert(side, mici=True)

  for steering in (False, True, False):
    cs.steeringPressed = steering
    alert = callback(None, cs, sm, False, 0, None)
    assert alert.alert_text_1 == ("Auto Change Blocked" if steering else "Cancel and Signal Again")
    assert alert.alert_text_2 == "Check Adjacent Lane"

  cs.steeringPressed = True
  assert pre_lane_change_alert(side)(None, cs, sm, False, 0, None).alert_text_1 == "Cancel and Signal Again"
  sm["modelV2"].meta.navigatorLaneChangePrompt = "stock"
  assert callback(None, cs, sm, False, 0, None).alert_text_1 == f"Steer {side}"


@pytest.mark.parametrize("side", ["Left", "Right"])
def test_mici_lane_prompt_follows_persistent_model_frames(side):
  from unittest.mock import patch

  sm = Inputs()
  sm["modelV2"] = camera().modelV2
  sm.frame = 0
  events = Events()
  side_event = getattr(EventName, f"preLaneChange{side}")
  callback = pre_lane_change_alert(side, mici=True)

  def show(reason, advance_ns=50_000_000, ticks=1):
    sm.frame += ticks
    model = sm["modelV2"]
    model.timestampEof += advance_ns
    model.meta.navigatorLaneChangePrompt = reason
    events.clear()
    events.add(side_event)
    alert, = events.create_alerts([ET.WARNING], [None, None, sm, False, 0, None])
    assert alert.alert_type == f"preLaneChange{side}/warning"
    return alert.alert_text_1, alert.alert_text_2

  title = f"{side} Signal Received"
  waiting = title, "Checking Conditions"
  nudge = title, f"If Clear, Nudge {side}"
  with patch.dict(EVENTS[side_event], {ET.WARNING: callback}):
    assert show("laneUnconfirmed") == nudge
    assert show("attentionUnconfirmed") == waiting
    for _ in range(11):
      assert show("laneUnconfirmed") == waiting
      assert show("attentionUnconfirmed") == waiting
    for _ in range(20):  # Re-reading the same model at control rate cannot establish persistence.
      assert show("attentionUnconfirmed", advance_ns=0) == waiting
    for _ in range(9):
      assert show("attentionUnconfirmed") == waiting
    assert show("attentionUnconfirmed") == (title, "Look Ahead When Ready")
    assert show("waiting") == waiting
    # A momentary tap gets an actionable answer on its first uncertain frame.
    assert show("laneUnconfirmed") == nudge
    assert show("waiting") == waiting
    for _ in range(20):
      assert show("laneUnconfirmed", advance_ns=0) == waiting
    for _ in range(5):
      assert show("laneUnconfirmed") == waiting
    assert show("laneUnconfirmed", advance_ns=49_999_999) == waiting
    assert show("laneUnconfirmed", advance_ns=1) == nudge
    assert show("waiting") == waiting
    assert show("laneUnconfirmed", ticks=2) == nudge
    assert show("waiting") == waiting
    assert show("laneUnconfirmed", advance_ns=100_000_000) == nudge
    assert show("waiting") == waiting
    assert show("signalAgain") == ("Cancel and Signal Again", "Check Adjacent Lane")
    assert show("laneUnconfirmed") == nudge
    assert show("attentionUnconfirmed") == waiting
    for _ in range(10):
      shown = show("attentionUnconfirmed")
    assert shown == (title, "Look Ahead When Ready")
    assert show("attentionUnconfirmed", ticks=2) == waiting
    assert show("attentionUnconfirmed", advance_ns=300_000_000) == waiting
    assert show("laneUnconfirmed") == nudge


def test_mici_lane_prompt_yields_to_blindspot_and_urgent_alerts(monkeypatch):
  sm, events, manager = Inputs(), Events(), AlertManager()
  sm["modelV2"] = camera().modelV2
  sm["modelV2"].meta.navigatorLaneChangePrompt = "laneUnconfirmed"
  sm.frame = 0
  pre = EventName.preLaneChangeRight
  monkeypatch.setitem(EVENTS[pre], ET.WARNING, pre_lane_change_alert("Right", mici=True))

  def cycle(*names):
    sm.frame += 1
    events.clear()
    for name in names:
      events.add(name)
    manager.add_many(sm.frame, events.create_alerts([ET.PERMANENT, ET.WARNING], [None, None, sm, False, 0, None]))
    manager.process_alerts(sm.frame, set())
    return manager.current_alert.alert_type

  assert cycle(pre) == "preLaneChangeRight/warning"
  assert cycle(EventName.laneChangeBlocked) == "laneChangeBlocked/warning"
  assert cycle(pre, EventName.fcw) == "fcw/permanent"
