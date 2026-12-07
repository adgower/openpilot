from concurrent.futures import Future, ThreadPoolExecutor

from openpilot.cereal import log
from openpilot.selfdrive.ui.mici.widgets.button import BigButton
from openpilot.selfdrive.ui.mici.widgets.dialog import SettingDescriptionDialog
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ford_fw_status import FirmwareReport, collect_firmware_status, send_firmware_status
from openpilot.system.ui.lib.application import gui_app


def _parked() -> bool:
  if not ui_state.started and not ui_state.ignition:
    return True
  sm = ui_state.sm
  return (not ui_state.engaged and sm.alive["carState"] and sm.valid["carState"]
          and sm["carState"].gearShifter == "park" and sm["carState"].standstill)


def _on_wifi() -> bool:
  sm = ui_state.sm
  return sm.alive["deviceState"] and sm.valid["deviceState"] and sm["deviceState"].networkType == log.DeviceState.NetworkType.wifi


class FirmwareReportButton(BigButton):
  def __init__(self):
    super().__init__("firmware report", "review Ford part numbers", gui_app.texture("icons_mici/settings/device/info.png", 64, 64))
    self._worker = ThreadPoolExecutor(max_workers=1)
    self._pending: Future[tuple[bool, str]] | None = None
    self._receipt = ""
    self.set_enabled(_parked)
    self.set_click_callback(self._review)

  def _review(self):
    if not _parked():
      return
    try:
      report = collect_firmware_status(ui_state.params)
    except ValueError as exc:
      gui_app.push_widget(SettingDescriptionDialog("firmware report", str(exc)))
      return
    preview = report.preview
    if report.can_send:
      preview += "\nTap Send to share this inventory with BluePilot’s private firmware project."
    else:
      preview += "\nCheck the report again after a fresh Ford firmware query."
    if self._receipt:
      preview = f"Last submission: {self._receipt}\n{preview}"
    page = SettingDescriptionDialog("firmware report", preview)
    if report.can_send:
      send = BigButton("send to BluePilot", "Wi-Fi required")
      send.set_enabled(lambda: _parked() and _on_wifi() and self._pending is None)
      send.set_click_callback(lambda: page.dismiss(lambda: self._send(report)))
      page._scroller.add_widget(send)
    gui_app.push_widget(page)

  def _send(self, report: FirmwareReport):
    if self._pending is not None or not report.can_send:
      return
    if not (_parked() and _on_wifi()):
      self.set_value("park and connect to Wi-Fi")
      return
    self._receipt = ""
    self.set_value("sending…")
    self._pending = self._worker.submit(self._send_if_ready, report)

  @staticmethod
  def _send_if_ready(report):
    if not (_parked() and _on_wifi()):
      return False, "Park and connect to Wi-Fi to send your report."
    return send_firmware_status(report)

  def _update_state(self):
    super()._update_state()
    if self._pending is not None and self._pending.done():
      try:
        ok, self._receipt = self._pending.result()
      except Exception:
        ok, self._receipt = False, "Delivery could not be confirmed. Review your report before trying again."
      self._pending = None
      self.set_value("report sent" if ok else "check delivery details")
