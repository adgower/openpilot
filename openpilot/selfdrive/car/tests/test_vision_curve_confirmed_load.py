import math
from types import SimpleNamespace

import pytest
from openpilot.selfdrive.car.tests.test_vision_curve_opening_lead import receding_exit, tick
from openpilot.selfdrive.car.vision_curve_context import opening_load

NOW = 1_000_000_000


def assess(raw, ford, gyro, std=0.12, requested=1.0, **changes):
  speed = 20.0
  motion = {'valid': True, 'sample_ns': NOW - 40_000_000, 'received_ns': NOW - 10_000_000, 'yaw_rate': gyro / speed, 'yaw_std': std / speed}
  motion.update(changes)
  return opening_load(NOW, speed, requested / speed**2, raw, ford, motion)


@pytest.mark.parametrize('sign', (-1.0, 1.0))
def test_exit_requires_independent_signed_measurements(sign):
  load, confirmed = assess(sign * 1.58, sign * 1.24, -sign * 1.19)
  assert confirmed and load == pytest.approx(1.31)
  load, confirmed = assess(sign * 1.18, sign * 1.54, -sign * 1.53)
  assert confirmed and load > 1.5
  load, confirmed = assess(sign * 1.58, sign * 1.24, sign * 1.19)
  assert not confirmed and load >= 1.58


@pytest.mark.parametrize(
  'changes', [{'valid': False}, {'sample_ns': 0}, {'received_ns': NOW + 1}, {'sample_ns': NOW - 100_000_001}, {'yaw_std': math.nan}, {'yaw_std': -0.01}]
)
def test_bad_motion_cannot_overrule_raw_yaw(changes):
  load, confirmed = assess(1.58, 1.24, -1.19, **changes)
  assert not confirmed and load >= 1.58


def test_demand_and_measurement_uncertainty_gate_next_mph():
  assert assess(1.58, 1.24, -1.19, requested=-1.62)[0] >= 1.62
  assert assess(1.58, 1.4, -1.38, std=0.2)[0] == pytest.approx(1.58)


def test_blendful_cannot_reduce_load_on_gyro_dropout():
  model = SimpleNamespace(action=SimpleNamespace(desiredCurvature=-.75 / 20**2), meta=SimpleNamespace(navigatorBlendfulAccel=.02))
  args = (NOW, 20., -.73 / 20**2, .5, .45, {'valid': False})
  assert opening_load(*args, model=model) == (pytest.approx(.75), False)
  model.meta.navigatorBlendfulAccel = 0.
  assert opening_load(*args, model=model) == opening_load(*args) == (.5, False)


@pytest.mark.parametrize(('model_load', 'command_load', 'adjustment', 'expected_load', 'step'), [
  (.75, .73, -.02, .75, True),
  (-.75, -.77, -.02, .77, True),
  # Stress the VCS boundary independently of Blendful's lower admission limit.
  (-1.42, -1.40, .02, 1.42, False),
  (1.40, 1.42, .02, 1.42, False),
  (-1.42, -1.40, 0., 1.40, True),
  (math.nan, .73, -.02, math.inf, False),
])
def test_opening_step_never_earns_headroom_from_blendful(model_load, command_load, adjustment, expected_load, step):
  f, cruise, _ = receding_exit()
  capture = f.context.cruise
  capture.geometry_trimmed, capture.geometry_hold = cruise.geometry_trimmed, cruise.geometry_hold
  f.context.motion = SimpleNamespace(generation=1)
  model = f.sm['modelV2']
  model.action.desiredCurvature = model_load / f.state.vEgo**2
  model.meta.navigatorBlendfulAccel = adjustment
  f.control.actuators = SimpleNamespace(curvature=command_load / f.state.vEgo**2)
  actions = []
  for i in range(110, 135):
    now = round((10. + i * .05) * 1e9)
    f.context.motion.latest = {'valid': True, 'generation': 1, 'sample_ns': now - 35_000_000, 'received_ns': now - 10_000_000,
                               'yaw_rate': -.01, 'yaw_std': .001}
    actions.append(tick(f, i, ack=False))
    assert capture.calls[-1][1]['lateral_accel'] == pytest.approx(expected_load)
  assert actions.count('SET+') == int(step)
