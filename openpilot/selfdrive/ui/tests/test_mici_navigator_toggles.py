import ast
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

from opendbc.car.ford.values import FordFlags
from openpilot.common.params import Params, ParamKeyType

SOURCE = Path(__file__).parents[1] / 'mici/layouts/settings/driving.py'
KEYS = ('FordPrefSteerAngleCurvature', 'FordPrefLowSpeedGain')
NUDGELESS = 'FordPrefNudgelessLaneChange'
ALPHA_SMOOTHING = 'FordPrefAlphaSmoothing'
BLENDFUL = 'FordPrefBlendful'


class Widget:
  def __init__(self, *args, **kwargs):
    self.checked = kwargs.get('initial_state', False)
    self.callback = kwargs.get('toggle_callback')
    self._options = args[2] if len(args) > 2 else []
    self.refresh_count = 0

  def refresh(self):
    self.refresh_count += 1

  def set_checked(self, checked):
    self.checked = checked

  def set_value(self, value):
    self.value = value

  def set_enabled(self, enabled):
    self.enabled = enabled

  def set_visible(self, visible):
    self.visible = visible


class Nav:
  def __init__(self):
    self.widgets = []
    self._scroller = SimpleNamespace(add_widgets=self.widgets.extend)


def layout():
  tree = ast.parse(SOURCE.read_text())
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'DrivingLayoutMici')
  params = Mock()
  params.get_bool.side_effect = lambda key: key in KEYS
  state = SimpleNamespace(params=params, started=False, ignition=False, engaged=False, is_release=False,
                          CP=SimpleNamespace(brand='ford', carFingerprint='LINCOLN_NAVIGATOR_MK4', flags=FordFlags.CANFD,
                                             passive=False, dashcamOnly=False, alphaLongitudinalAvailable=True,
                                             fingerprintSource='fw', fuzzyFingerprint=False),
                          add_engaged_transition_callback=Mock(), update_params=Mock(), has_longitudinal_control=True)
  env = {'NavScroller': Nav, 'ui_state': state, 'gui_app': Mock(), 'restart_needed_callback': Mock(), 'FordFlags': FordFlags,
         'NUDGELESS': NUDGELESS, 'ALPHA_SMOOTHING': ALPHA_SMOOTHING, 'BLENDFUL': BLENDFUL,
         'BigMultiParamToggle': Widget, 'BigToggle': Widget, 'BigParamControl': Widget,
         'InitialCruiseSpeedButton': Widget}
  exec(compile(ast.Module(body=[cls], type_ignores=[]), str(SOURCE), 'exec'), env)
  return env['DrivingLayoutMici'](), state


def test_controls_present_and_refresh_enabled_values():
  obj, _ = layout()
  registered = dict(obj._refresh_toggles)
  for key in KEYS:
    assert key in registered
    assert registered[key] in obj.widgets
  obj._update_toggles()
  assert all(registered[key].checked for key in KEYS)
  assert obj._initial_cruise_speed in obj.widgets
  assert obj._initial_cruise_speed.refresh_count == 1


def test_callbacks_do_not_write_onroad_or_without_vehicle():
  obj, state = layout()
  for unsupported in ('onroad', 'no_vehicle', 'wrong_vehicle'):
    state.started = unsupported == 'onroad'
    state.CP = None if unsupported == 'no_vehicle' else SimpleNamespace(
      brand='ford', carFingerprint='OTHER' if unsupported == 'wrong_vehicle' else 'LINCOLN_NAVIGATOR_MK4', flags=1)
    for key in KEYS:
      dict(obj._refresh_toggles)[key].callback(False)
    state.params.put_bool.assert_not_called()


def test_offroad_callbacks_save_and_request_next_start():
  obj, state = layout()
  for key in KEYS:
    dict(obj._refresh_toggles)[key].callback(False)
  assert state.params.put_bool.call_args_list == [
    ((KEYS[0], False), {'block': True}), (('OnroadCycleRequested', True), {'block': True}),
    ((KEYS[1], False), {'block': True}), (('OnroadCycleRequested', True), {'block': True}),
  ]


def test_nudgeless_default_and_persistence_without_restart(tmp_path):
  params = Params(str(tmp_path))
  assert params.get_type(NUDGELESS) == ParamKeyType.BOOL
  assert params.get_default_value(NUDGELESS) is False
  obj, state = layout()
  state.params = params
  state.CP.flags |= FordFlags.HAS_BSM
  tile = obj._navigator_toggles[NUDGELESS]
  assert tile in obj.widgets and tile.visible() and tile.enabled()
  for value in (True, False):
    tile.callback(value)
    assert Params(str(tmp_path)).get_bool(NUDGELESS) is value
    assert params.get('OnroadCycleRequested') is None
    obj._update_toggles()
    assert tile.checked is value


def test_blendful_saved_for_next_drive_independent_of_cruise(tmp_path):
  obj, state = layout()
  state.params = Params(str(tmp_path))
  tile = obj._navigator_toggles[BLENDFUL]
  assert tile in obj.widgets and not tile.checked and state.params.get_default_value(BLENDFUL) is False
  state.params.put_bool("FordPrefVisionCurveSpeed", True, block=True)
  for alpha in (False, True):
    state.has_longitudinal_control = alpha
    for value in (True, False):
      assert tile.visible() and tile.enabled()
      tile.callback(value)
      obj._update_toggles()
      assert tile.checked is value and Params(str(tmp_path)).get_bool(BLENDFUL) is value
      assert state.params.get_bool("FordPrefVisionCurveSpeed") and state.params.get("OnroadCycleRequested") is None


def test_blendful_requires_offroad_and_exact_navigator():
  obj, state = layout()
  tile = obj._navigator_toggles[BLENDFUL]
  for state.started, state.ignition in ((False, True), (True, False), (True, True)):
    assert tile.visible() and not tile.enabled()
    tile.callback(True)
  state.started = state.ignition = False
  state.engaged = True
  assert not tile.enabled()
  tile.callback(True)
  state.engaged = False
  cp = state.CP
  for field, value in [('flags', 0), ('passive', True), ('dashcamOnly', True), ('fingerprintSource', 'can'),
                       ('fuzzyFingerprint', True), ('carFingerprint', 'FORD_EXPEDITION_MK4')]:
    state.CP = SimpleNamespace(**(vars(cp) | {field: value}))
    assert not tile.visible() and not tile.enabled()
    tile.callback(True)
  state.CP = None
  assert not tile.visible() and not tile.enabled()
  tile.callback(True)
  state.params.put_bool.assert_not_called()


def test_nudgeless_refuses_onroad_and_unsupported_vehicles():
  obj, state = layout()
  tile = obj._navigator_toggles[NUDGELESS]
  cp = state.CP
  for flags in (FordFlags.CANFD, FordFlags.HAS_BSM, 0):
    cp.flags = flags
    assert not tile.visible() and not tile.enabled()
    tile.callback(True)
  cp.flags = FordFlags.CANFD | FordFlags.HAS_BSM
  for flag in ('passive', 'dashcamOnly'):
    setattr(cp, flag, True)
    assert not tile.visible() and not tile.enabled()
    tile.callback(True)
    setattr(cp, flag, False)
  for started, ignition in ((False, True), (True, True)):
    state.started, state.ignition = started, ignition
    assert tile.visible() and not tile.enabled()
    tile.callback(True)
  state.started = state.ignition = False
  cp.carFingerprint = 'FORD_EXPEDITION_MK4'
  assert not tile.visible() and not tile.enabled()
  tile.callback(True)
  state.CP = None
  assert not tile.visible() and not tile.enabled()
  tile.callback(True)
  state.params.put_bool.assert_not_called()


def test_vision_curve_speed_uses_next_mode_and_preserves_saved_choice(tmp_path):
  obj, state = layout()
  state.params = Params(str(tmp_path))
  key = 'FordPrefVisionCurveSpeed'
  tile = obj._navigator_toggles[key]
  state.params.put_bool(key, True, block=True)

  # CarParams still describes the last drive when switching modes offroad.
  state.CP.openpilotLongitudinalControl = False
  state.has_longitudinal_control = True
  obj._update_toggles()
  assert tile.value == 'paused for Alpha' and tile.checked and not tile.enabled()
  tile.callback(False)
  assert state.params.get_bool(key) and state.params.get('OnroadCycleRequested') is None

  state.CP.openpilotLongitudinalControl = True
  state.has_longitudinal_control = False
  obj._update_toggles()
  assert tile.value == 'OEM ACC • mph only' and tile.checked and tile.enabled()
  for started, ignition in ((False, True), (True, True), (True, False)):
    state.started, state.ignition = started, ignition
    assert not tile.enabled()
    tile.callback(False)
    assert state.params.get_bool(key) and state.params.get('OnroadCycleRequested') is None

  state.started = state.ignition = False
  tile.callback(False)
  assert not state.params.get_bool(key) and state.params.get_bool('OnroadCycleRequested')


def test_alpha_smoothing_uses_next_mode_without_changing_cruise_selection(tmp_path):
  obj, state = layout()
  assert ALPHA_SMOOTHING in obj._navigator_toggles
  tile = obj._navigator_toggles[ALPHA_SMOOTHING]
  params = state.params = Params(str(tmp_path))
  assert params.get_default_value(ALPHA_SMOOTHING) is False
  params.put_bool('FordPrefVisionCurveSpeed', True, block=True)
  params.put_bool('AlphaLongitudinalEnabled', True, block=True)
  state.CP.openpilotLongitudinalControl = False
  obj._update_toggles()
  assert tile in obj.widgets and tile.visible() and tile.enabled() and not tile.checked
  assert tile.value == 'experimental'
  tile.callback(True)
  assert Params(str(tmp_path)).get_bool(ALPHA_SMOOTHING) and params.get_bool('OnroadCycleRequested')
  assert params.get_bool('AlphaLongitudinalEnabled') and params.get_bool('FordPrefVisionCurveSpeed')

  # Switching back to Ford before the next startup must pause the saved experiment.
  params.remove('OnroadCycleRequested')
  params.put_bool('AlphaLongitudinalEnabled', False, block=True)
  state.CP.openpilotLongitudinalControl = True
  state.has_longitudinal_control = False
  obj._update_toggles()
  assert tile.visible() and not tile.enabled() and tile.checked and 'paused' in tile.value
  tile.callback(False)
  assert params.get_bool(ALPHA_SMOOTHING) and params.get('OnroadCycleRequested') is None
  assert not params.get_bool('AlphaLongitudinalEnabled') and params.get_bool('FordPrefVisionCurveSpeed')


def test_alpha_smoothing_rejects_onroad_and_unsupported_changes():
  obj, state = layout()
  assert ALPHA_SMOOTHING in obj._navigator_toggles
  tile = obj._navigator_toggles[ALPHA_SMOOTHING]
  for started, ignition in ((False, True), (True, False), (True, True)):
    state.started, state.ignition = started, ignition
    assert tile.visible() and not tile.enabled()
    tile.callback(True)
  state.started = state.ignition = False
  cp = state.CP
  for field, value in (('brand', 'other'), ('carFingerprint', 'FORD_EXPEDITION_MK4'), ('flags', 0),
                       ('alphaLongitudinalAvailable', False), ('passive', True), ('dashcamOnly', True)):
    state.CP = SimpleNamespace(**(vars(cp) | {field: value}))
    assert not tile.visible() and not tile.enabled()
    tile.callback(True)
  for state.CP, state.is_release in ((None, False), (cp, True)):
    assert not tile.visible() and not tile.enabled()
    tile.callback(True)
  state.params.put_bool.assert_not_called()
