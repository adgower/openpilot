import pytest

from opendbc.car.ford.tests.test_coast_reference_consumer import context
from opendbc.car.ford.tests.test_history_release import controller
from opendbc.car.ford.values import CAR, FordFlags
from openpilot.cereal import log
from openpilot.common.params import Params


class Inputs(dict):
  def __init__(self):
    radar = log.RadarState.new_message()
    radar.leadOne = {'present': True, 'dRel': 55., 'vLead': 28., 'vRel': 0., 'modelProb': .95}
    super().__init__(radarState=radar)
    self.valid = {'carControl': True, 'radarState': True}
    self.logMonoTime = {}

  def stamp(self, ns):
    self.logMonoTime.update(carControl=ns, radarState=ns)
    self['radarState'].mdMonoTime = ns - 20_000_000


def test_only_opted_in_native_alpha_can_use_smoothing(tmp_path):
  from openpilot.selfdrive.car.navigator_alpha_smoothing import create_alpha_smoothing
  p = Params(str(tmp_path))
  cp = controller().CP
  cp.alphaLongitudinalAvailable = True
  sm = Inputs()
  def make():
    return create_alpha_smoothing(cp, p, sm)

  p.put_bool("AlphaLongitudinalEnabled", True, block=True)
  assert make() is None
  p.put_bool("FordPrefAlphaSmoothing", True, block=True)
  assert make() is not None
  for key, value in (('IsReleaseBranch', True), ('AlphaLongitudinalEnabled', False)):
    p.put_bool(key, value, block=True)
    assert make() is None
    p.put_bool(key, not value, block=True)
  for key, value in (('carFingerprint', CAR.FORD_EXPEDITION_MK4), ('brand', 'mock'), ('alphaLongitudinalAvailable', False),
                     ('openpilotLongitudinalControl', False), ('flags', int(cp.flags & ~FordFlags.CANFD)),
                     ('passive', True), ('dashcamOnly', True)):
    saved = getattr(cp, key)
    setattr(cp, key, value)
    assert make() is None
    setattr(cp, key, saved)


def prime():
  from openpilot.selfdrive.car.navigator_alpha_smoothing import NavigatorAlphaSmoothing
  sm = Inputs()
  gate = NavigatorAlphaSmoothing(sm)
  cc, cs, start = context()
  cs.out.vEgo = 28.
  cs.out.gearShifter = 'drive'
  for i in range(7):
    ns = start + 50_000_000 * i
    sm.stamp(ns)
    eligible = gate.eligible(ns, cc, cs.out)
    if i == 0:
      assert not eligible
  assert eligible
  return gate, sm, cc, cs.out, ns


@pytest.mark.parametrize('reason', ['no_lead', 'opening', 'closing', 'near', 'far', 'secondary', 'ambiguous', 'radar_fault', 'invalid_radar',
                                    'stale_control', 'stale_radar', 'future_model', 'backward', 'low_speed', 'driver_gas', 'driver_brake',
                                    'cancel', 'bad_can', 'disengaged', 'fcw', 'stopping', 'stock_fcw', 'stock_aeb',
                                    'cruise_off', 'standstill', 'override', 'inconsistent_time', 'cut_in', 'lost_cycle',
                                    'unknown_gear', 'closing_second', 'lead_braking', 'invalid_lead_accel'])
def test_pacing_is_lost_immediately_and_requires_fresh_evidence(reason):
  gate, sm, cc, cs, t = prime()
  ns = t + 50_000_000
  sm.stamp(ns)
  r = sm['radarState']
  match reason:
    case 'no_lead':
      r.leadOne.present = False
    case 'opening':
      r.leadOne.vRel = 1.
    case 'closing':
      r.leadOne.vRel = -1.
    case 'near':
      r.leadOne.dRel = 20.
    case 'far':
      r.leadOne.dRel = 180.
    case 'secondary':
      r.leadTwo = {'present': True, 'vRel': -6., 'dRel': 42., 'vLead': 22., 'modelProb': .99}
    case 'ambiguous':
      r.leadOne.modelProb = float('nan')
    case 'radar_fault':
      r.radarErrors.radarFault = True
    case 'invalid_radar':
      sm.valid['radarState'] = False
    case 'stale_control':
      sm.logMonoTime['carControl'] -= 110_000_000
    case 'stale_radar':
      sm.logMonoTime['radarState'] -= 160_000_000
    case 'future_model':
      r.mdMonoTime = ns + 1
    case 'backward':
      r.mdMonoTime -= 70_000_000
    case 'low_speed':
      cs.vEgo = 19.
    case 'driver_gas':
      cs.gasPressed = True
    case 'driver_brake':
      cs.brakePressed = True
    case 'cancel':
      cc.cruiseControl.cancel = True
    case 'bad_can':
      cs.canValid = False
    case 'disengaged':
      cc.longActive = False
    case 'fcw':
      cc.hudControl.visualAlert = 'fcw'
    case 'stopping':
      cc.actuators.longControlState = 'stopping'
    case 'stock_fcw':
      cs.stockFcw = True
    case 'stock_aeb':
      cs.stockAeb = True
    case 'cruise_off':
      cs.cruiseState.enabled = False
    case 'standstill':
      cs.standstill = True
    case 'override':
      cc.cruiseControl.override = True
    case 'inconsistent_time':
      sm.logMonoTime['radarState'] = ns - 90_000_000
    case 'cut_in':
      r.leadOne.dRel -= 3.
    case 'unknown_gear':
      cs.gearShifter = 'unknown'
    case 'closing_second':
      r.leadTwo = {'present': True, 'vRel': -1., 'dRel': 100., 'vLead': 27., 'modelProb': .99}
    case 'lead_braking':
      r.leadOne.aLeadK = -1.
    case 'invalid_lead_accel':
      r.leadOne.aLeadK = float('nan')
    case 'lost_cycle':
      ns += 100_000_000
      sm.stamp(ns)
  assert not gate.eligible(ns, cc, cs)
  new_cc, new_cs, _ = context()
  new_cs.out.vEgo = 28.
  new_cs.out.gearShifter = 'drive'
  sm.update(Inputs())
  sm.valid['radarState'] = True
  sm.stamp(ns + 50_000_000)
  assert not gate.eligible(ns + 50_000_000, new_cc, new_cs.out)


def test_duplicates_do_not_confirm_following():
  from openpilot.selfdrive.car.navigator_alpha_smoothing import NavigatorAlphaSmoothing
  sm = Inputs()
  gate = NavigatorAlphaSmoothing(sm)
  cc, cs, t = context()
  cs.out.vEgo = 28.
  cs.out.gearShifter = 'drive'
  for i in range(11):
    now = t + i * 20_000_000
    sm.stamp(now)
    sm['radarState'].mdMonoTime = t
    assert not gate.eligible(now, cc, cs.out)


def test_highway_hysteresis_and_reacquisition():
  gate, sm, cc, cs, t = prime()
  def sample(mph, i):
    cs.vEgo = mph * .44704
    sm['radarState'].leadOne.vLead = cs.vEgo
    now = t + i * 50_000_000
    sm.stamp(now)
    return gate.eligible(now, cc, cs)
  assert sample(48, 1)
  assert not sample(44, 2)
  assert not any(sample(48, i) for i in range(3, 10))
  assert not any(sample(51, i) for i in range(10, 14))
  assert sample(51, 14)


def test_old_pacing_receipt_cannot_be_reflected_by_a_disabled_consumer():
  c = controller()
  for i in range(25):
    cc, cs, ns = context(i, version=3)
    cc.actuators.accel = 0. if i < 20 else .03
    f = cc.actuators.navigatorLongitudinal
    f.pacingVersion, f.unpacedGas, f.unpacedLimited = 1, .03, True
    c.coordination_control_valid = c.coordination_state_valid = True
    c.coordination_state_ns = c.coordination_speed_ns = ns
    outputs, _ = c.update(cc.as_reader(), cs, ns)
    receipt = outputs.navigatorLongitudinal
    assert not receipt.pacingVersion and not receipt.unpacedGas and not receipt.unpacedLimited


def test_paired_consumer_changes_only_positive_propulsion_and_reports_it():
  from openpilot.selfdrive.car.navigator_alpha_smoothing import NavigatorAlphaSmoothing
  baseline, trial = controller(), controller()
  sm = Inputs()
  trial.alpha_smoothing = NavigatorAlphaSmoothing(sm)
  changed = 0
  for i in range(120):
    cc, cs, ns = context(i, version=3)
    sm.stamp(ns)
    cs.out.vEgo = 28.
    cs.out.gearShifter = 'drive'
    cc.actuators.accel = .03 if 20 <= i < 64 else (-.4 if i >= 64 else 0.)
    cc.navigatorLongitudinal.targetAcceleration = cc.actuators.accel
    outputs = []
    for c in (baseline, trial):
      c.coordination_control_valid = c.coordination_state_valid = True
      c.coordination_state_ns = c.coordination_speed_ns = ns
      outputs.append(c.update(cc.as_reader(), cs, ns))
    (old, before), (new, after) = outputs
    assert old.accel == new.accel
    assert new.gas == new.navigatorLongitudinal.gas
    assert not new.navigatorLongitudinal.fault
    for (a, d, bus), (a1, d1, bus1) in zip(before, after, strict=True):
      assert (a, bus) == (a1, bus1)
      if d != d1:
        assert a == 390 and 20 <= i < 64 and 0 <= new.gas < old.gas
        assert d[:6] == d1[:6] and d[6] & 0xfc == d1[6] & 0xfc
        changed += 1
  assert changed > 0
