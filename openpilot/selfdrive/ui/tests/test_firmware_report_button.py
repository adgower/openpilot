from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock

import pytest


@pytest.fixture
def screen(monkeypatch):
  monkeypatch.setenv("SCALE", "1")  # No desktop window is needed to exercise the callbacks.
  from openpilot.selfdrive.ui.mici.layouts.settings.device import firmware_report as view

  class Streams(dict):
    alive = {"deviceState": True, "carState": True}
    valid = {"deviceState": True, "carState": True}
  streams = Streams(deviceState=SimpleNamespace(networkType=view.log.DeviceState.NetworkType.wifi),
                    carState=SimpleNamespace(gearShifter="park", standstill=True))
  state = SimpleNamespace(params=Mock(), started=False, ignition=False, engaged=False, sm=streams)
  app, worker = Mock(), Mock()
  monkeypatch.setattr(view, "ui_state", state)
  monkeypatch.setattr(view, "gui_app", app)
  monkeypatch.setattr(view, "ThreadPoolExecutor", lambda **kwargs: worker)
  monkeypatch.setattr(view.BigButton, "__init__", lambda self, *args: None)
  monkeypatch.setattr(view.BigButton, "set_value", lambda self, value: setattr(self, "value", value))
  button = view.FirmwareReportButton()
  monkeypatch.setattr(view, "BigButton", Mock())
  monkeypatch.setattr(view, "SettingDescriptionDialog", Mock())
  report = SimpleNamespace(preview="PSCM abc", can_send=True)
  monkeypatch.setattr(view, "collect_firmware_status", Mock(return_value=report))
  monkeypatch.setattr(view, "send_firmware_status", Mock(return_value=(True, "Accepted.")))
  return view, state, button, worker, report


def test_review_before_submit_uses_preview_snapshot_and_prevents_parallel_posts(screen):
  view, _, button, worker, report = screen
  button._review()
  view.gui_app.push_widget.assert_called_once_with(view.SettingDescriptionDialog.return_value)
  assert "PSCM abc" in view.SettingDescriptionDialog.call_args.args[1]
  action = view.BigButton.return_value
  is_enabled = action.set_enabled.call_args.args[0]
  assert is_enabled()
  worker.submit.assert_not_called()
  view.send_firmware_status.assert_not_called()

  future = Future()
  worker.submit.return_value = future
  action.set_click_callback.call_args.args[0]()
  view.SettingDescriptionDialog.return_value.dismiss.call_args.args[0]()
  dispatch, snapshot = worker.submit.call_args.args
  assert snapshot is report and not is_enabled()
  button._send(report)
  assert worker.submit.call_count == 1
  future.set_result(dispatch(snapshot))
  view.send_firmware_status.assert_called_once_with(report)
  button._update_state()
  assert button.value == "report sent"


def test_park_and_wifi_rechecked_if_conditions_change_after_preview(screen):
  view, state, button, worker, report = screen
  button._review()
  available = view.BigButton.return_value.set_enabled.call_args.args[0]
  state.started = state.ignition = True
  assert available()  # Park also works with the ignition on.
  state.sm["carState"].gearShifter = "drive"
  assert not available()
  button._send(report)
  worker.submit.assert_not_called()
  state.sm["carState"].gearShifter = "park"
  state.engaged = True
  assert not available()
  state.engaged = False
  state.sm.alive["carState"] = False
  assert not available()
  state.sm.alive["carState"] = True
  state.sm["deviceState"].networkType = view.log.DeviceState.NetworkType.cell4G
  assert not available() and not button._send_if_ready(report)[0]
  view.send_firmware_status.assert_not_called()


def test_missing_parts_can_be_viewed_and_failed_delivery_remains_manual(screen):
  view, _, button, worker, report = screen
  report.can_send = False
  button._review()
  view.BigButton.assert_not_called()
  button._send(report)
  worker.submit.assert_not_called()
  report.can_send = True
  future = Future()
  worker.submit.return_value = future
  button._send(report)
  future.set_result((False, "Cannot confirm delivery."))
  button._update_state()
  assert button.value == "check delivery details"
  button._review()
  assert "Cannot confirm delivery." in view.SettingDescriptionDialog.call_args.args[1]
  assert worker.submit.call_count == 1
