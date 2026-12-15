"""Exercise the 100 Hz PID and 50 Hz Ford consumer together across a braking transition."""
import pytest

from opendbc.car import structs
from opendbc.car.ford.longitudinal_coordination import Torque, feedback_from_wire
from opendbc.car.ford.longitudinal_reference_feedback import make_reference_context
from opendbc.car.ford.tests.test_coast_reference_consumer import context
from opendbc.car.ford.tests.test_history_release import controller
from openpilot.selfdrive.car.longitudinal_context import LongitudinalContext, stamp_pose
from openpilot.selfdrive.car.navigator_alpha_smoothing import NavigatorAlphaSmoothing
from openpilot.selfdrive.car.tests.test_navigator_alpha_smoothing import Inputs
from openpilot.selfdrive.controls.lib.longcontrol import LongControl


def replay(rise, decel, *, smoothing, coordinated, reference):
  ford = controller(coordinated=coordinated, enabled=coordinated)
  ford.configure_coast_reference(enabled=reference)
  sm = Inputs()
  if smoothing:
    ford.alpha_smoothing = NavigatorAlphaSmoothing(sm)
  pid = LongControl(ford.CP, reference_enabled=reference)
  producer = LongitudinalContext(enabled=coordinated, reference_enabled=reference)
  out = structs.CarControl.Actuators.new_message()
  braked = waited = resumed = False
  targets = [0.] * 30 + [rise] * 70 + [decel] * 60 + [.5] * 60
  for i, target in enumerate(targets):
    cc, cs, ns = context(i)
    cc.navigatorLongitudinal.enabled = coordinated
    cs.out.vEgo = cs.out.vEgoRaw = 28.
    cs.out.gearShifter = 'drive'
    if i % 5 == 0:
      sm.stamp(ns)
    sm.logMonoTime['carControl'] = ns

    # Hold residual brake torque after the request ends to exercise measured clearance.
    cs.longitudinal_brake_torque = Torque(ns / 1e9, 24. if 145 <= i < 180 else 0.)
    producer.prepare(cc, out, ns, output_valid=True, target=target, target_ns=ns, target_valid=True)
    stamp_pose(cc, sample_ns=ns, valid=True)
    cc.actuators.longControlState = pid.long_control_state
    cc.actuators.accel = float(pid.update(True, cs.out, target, False, (-3.5, 2.), feedback=producer.feedback,
                                         reference_context=make_reference_context(cc, cs, ns) if reference else None,
                                         now=ns / 1e9, epoch=producer.epoch, sequence=producer.sequence, coordinated=coordinated, target_ns=ns))
    ford.coordination_control_valid = ford.coordination_state_valid = True
    ford.coordination_state_ns = ford.coordination_speed_ns = ns
    out, frames = ford.update(cc.as_reader(), cs, ns)
    if coordinated:
      feedback = feedback_from_wire(out.navigatorLongitudinal)
      assert not feedback.fault and feedback.gas == out.gas
      if not ford.last_observer.allow:
        assert out.gas == -5.
      waited |= 160 <= i < 180 and ford.last_observer.reason == 'wait_observed_clear'
    braked |= ford.brake_request
    resumed |= i >= 180 and out.gas > 0.
    state = (pid.pid.i, pid.last_integral_frozen, out.accel, ford.brake_request, ford.precharge_request, ford.last_observer)
    yield state, out.gas, frames
  assert braked and resumed
  if coordinated:
    assert waited


@pytest.mark.parametrize('rise,decel', [(.05, -.08), (.15, -.08), (.15, -.45)])
@pytest.mark.parametrize('coordinated,reference', [(False, False), (True, False), (True, True)])
def test_smoothing_preserves_integral_and_brake_release(rise, decel, coordinated, reference):
  nominal = replay(rise, decel, smoothing=False, coordinated=coordinated, reference=reference)
  paced = replay(rise, decel, smoothing=True, coordinated=coordinated, reference=reference)
  changed = False
  for i, ((before, gas, frames), (after, paced_gas, paced_frames)) in enumerate(zip(nominal, paced, strict=True)):
    assert before == after, i
    if paced_gas != gas:
      assert 30 <= i < 100 and 0. <= paced_gas < gas
    for (addr, data, bus), (new_addr, new_data, new_bus) in zip(frames, paced_frames, strict=True):
      assert (addr, bus) == (new_addr, new_bus)
      if data != new_data:
        assert addr == 390 and 30 <= i < 100 and 0. <= paced_gas < gas
        assert data[:6] == new_data[:6] and data[6] & 0xfc == new_data[6] & 0xfc
        changed = True
  assert changed
