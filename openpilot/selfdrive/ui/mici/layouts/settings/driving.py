from opendbc.car.ford.values import FordFlags
from openpilot.cereal import log

from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.selfdrive.ui.mici.widgets.button import BigToggle, BigParamControl, BigMultiParamToggle
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.layouts.settings.common import restart_needed_callback
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.mici.layouts.settings.initial_cruise_speed import InitialCruiseSpeedButton

PERSONALITY_TO_INT = log.LongitudinalPersonality.schema.enumerants
NUDGELESS = "FordPrefNudgelessLaneChange"
ALPHA_SMOOTHING = "FordPrefAlphaSmoothing"
BLENDFUL = "FordPrefBlendful"


class DrivingLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()

    self._personality_toggle = BigMultiParamToggle("driving personality", "LongitudinalPersonality", ["aggressive", "standard", "relaxed"],
                                                   description="Standard is recommended.\n" +
                                                               "Aggressive follows closer, with firmer gas and braking.\n" +
                                                               "Relaxed follows at the same distance as Standard, with gentler acceleration.\n" +
                                                               "Use the steering wheel distance button on supported cars.")
    self._navigator_toggles = {}
    for key, title, subtitle, description in (
      ("FordPrefSteerAngleCurvature", "use pinion\nyaw sensor", "offroad only", ""),
      ("FordPrefVisionCurveSpeed", "vision curve\nspeed", "OEM ACC • mph only",
       "Adjust the Ford cruise set speed for bends. Ford controls gas and braking.\n" +
       "Park and turn the ignition off. Find Alpha longitudinal in Settings > Developer.\n" +
       "This preference stays saved while Alpha is selected."),
      (ALPHA_SMOOTHING, "Alpha\nsmoothing", "experimental",
       "Try gentler acceleration when following on the highway.\n" +
       "Requires Alpha longitudinal in Settings > Developer.\n" +
       "Change with ignition off. Applies next drive and pauses with Ford ACC."),
      ("FordPrefLowSpeedGain", "navigator\nlow-speed trial", "requires pinion", ""),
      (NUDGELESS, "nudgeless\nlane changes", "0.5 s signal delay",
       "Check the adjacent lane before signaling.\n" +
       "With steering assist active, a lane change can start after 0.5 seconds.\n" +
       "If you see a blind-spot warning, cancel the signal. Check the lane and signal again.\n" +
       "Changes apply next drive."),
      (BLENDFUL, "Blendful", "lane centering trial",
       "Gently adjust steering toward the lane center when both lines are clear.\n" +
       "Pauses when you steer, signal or change lanes. Keep watching the road and be ready to steer.\n" +
       "Change with ignition off. Applies next drive."),
    ):
      item = BigToggle(title, subtitle, description=description, initial_state=ui_state.params.get_bool(key),
                       toggle_callback=lambda state, param=key: self._on_navigator_toggle(state, param))
      item.set_enabled(lambda param=key: self._navigator_toggle_supported(param))
      self._navigator_toggles[key] = item
    self._navigator_toggles[NUDGELESS].set_visible(lambda: self._navigator_vehicle_supports(NUDGELESS))
    self._navigator_toggles[ALPHA_SMOOTHING].set_visible(lambda: self._navigator_vehicle_supports(ALPHA_SMOOTHING))
    self._navigator_toggles[BLENDFUL].set_visible(lambda: self._navigator_vehicle_supports(BLENDFUL))
    self._initial_cruise_speed = InitialCruiseSpeedButton()
    self._initial_cruise_speed.set_visible(lambda: ui_state.CP is not None and ui_state.has_longitudinal_control and not ui_state.CP.pcmCruise)
    ldw_toggle = BigParamControl("lane departure warnings", "IsLdwEnabled",
                                 description="Warn when you drift across a detected lane line.\n" +
                                             "Only above 31 mph (50 km/h), with no turn signal.")
    always_on_dm_toggle = BigParamControl("always-on driver monitor", "AlwaysOnDM", description="Monitor the driver even when openpilot is not engaged.")
    enable_openpilot = BigParamControl("enable openpilot", "OpenpilotEnabledToggle", toggle_callback=restart_needed_callback,
                                       description="Enable to use openpilot driver assistance.\n" +
                                                   "Disable to use your car's stock driver assistance.")

    self._scroller.add_widgets([
      self._personality_toggle,
      self._initial_cruise_speed,
      *self._navigator_toggles.values(),
      always_on_dm_toggle,
      ldw_toggle,
      enable_openpilot,
    ])

    # Toggle lists
    self._refresh_toggles = (
      *self._navigator_toggles.items(),
      ("IsLdwEnabled", ldw_toggle),
      ("AlwaysOnDM", always_on_dm_toggle),
      ("OpenpilotEnabledToggle", enable_openpilot),
    )

    enable_openpilot.set_enabled(lambda: not ui_state.engaged)
    always_on_dm_toggle.set_enabled(not ui_state.params.get_bool("AlwaysOnDMLock"))

    if ui_state.params.get_bool("ShowDebugInfo"):
      gui_app.set_show_touches(True)
      gui_app.set_show_fps(True)

    ui_state.add_engaged_transition_callback(self._update_toggles)

  def _update_state(self):
    super()._update_state()

    if ui_state.sm.updated["selfdriveState"]:
      personality = PERSONALITY_TO_INT[ui_state.sm["selfdriveState"].personality]
      if personality != ui_state.personality and ui_state.started:
        self._personality_toggle.set_value(self._personality_toggle._options[personality])
      ui_state.personality = personality

  def show_event(self):
    super().show_event()
    self._update_toggles()

  def _update_toggles(self):
    ui_state.update_params()
    self._initial_cruise_speed.refresh()

    if ui_state.CP is not None:
      self._personality_toggle.set_visible(ui_state.has_longitudinal_control)

    # The saved selection can differ from the last drive's CarParams until the next start.
    curve_speed = self._navigator_toggles["FordPrefVisionCurveSpeed"]
    alpha_selected = (ui_state.CP is not None and ui_state.CP.carFingerprint == "LINCOLN_NAVIGATOR_MK4"
                      and ui_state.CP.alphaLongitudinalAvailable and ui_state.has_longitudinal_control)
    curve_speed.set_value("paused for Alpha" if alpha_selected else "OEM ACC • mph only")
    self._navigator_toggles[ALPHA_SMOOTHING].set_value("experimental" if alpha_selected else "paused for Ford")

    # Refresh toggles from params to mirror external changes
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))

  @staticmethod
  def _navigator_vehicle_supports(key: str) -> bool:
    cp = ui_state.CP
    return (cp is not None and cp.brand == "ford" and cp.carFingerprint == "LINCOLN_NAVIGATOR_MK4"
            and bool(cp.flags & FordFlags.CANFD)
            and (key != ALPHA_SMOOTHING or (cp.alphaLongitudinalAvailable and not ui_state.is_release and not cp.passive and not cp.dashcamOnly))
            and (key != NUDGELESS or (bool(cp.flags & FordFlags.HAS_BSM) and not cp.passive and not cp.dashcamOnly))
            and (key != BLENDFUL or (not cp.passive and not cp.dashcamOnly and cp.fingerprintSource == "fw" and not cp.fuzzyFingerprint))
            and (key != "FordPrefVisionCurveSpeed" or not ui_state.has_longitudinal_control))

  def _navigator_toggle_supported(self, key):
    if key == BLENDFUL and ui_state.engaged:
      return False
    if key in (NUDGELESS, "FordPrefVisionCurveSpeed", ALPHA_SMOOTHING, BLENDFUL) and ui_state.ignition:
      return False
    if key == ALPHA_SMOOTHING and not ui_state.has_longitudinal_control:
      return False
    return not ui_state.started and self._navigator_vehicle_supports(key)

  def _on_navigator_toggle(self, state: bool, key: str):
    if not self._navigator_toggle_supported(key):
      self._navigator_toggles[key].set_checked(ui_state.params.get_bool(key))
      return
    ui_state.params.put_bool(key, state, block=True)
    if key not in (NUDGELESS, BLENDFUL):
      ui_state.params.put_bool("OnroadCycleRequested", True, block=True)
