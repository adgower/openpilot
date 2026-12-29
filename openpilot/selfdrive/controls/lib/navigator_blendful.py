"""Optional two-line centering for the Navigator. The model's own action stays intact."""
from bisect import bisect_right
import math

from opendbc.car.ford.values import CAR, FordFlags
from openpilot.cereal import log
from openpilot.selfdrive.modeld.constants import ModelConstants

KEY = "FordPrefBlendful"
MIN_SPEED = 5.0  # m/s
MAX_ADJUSTMENT = 0.06  # m/s², independent of speed
MAX_RATE = 0.16  # m/s³, normal build and release
MAX_FRAME_AGE_NS = 150_000_000
CONFIRM_NS = 300_000_000
SAMPLES = (9, 11, 12)  # model plan at 0.79, 1.18 and 1.41 seconds
GRID = ModelConstants.X_IDXS


def supported(cp) -> bool:
  return (cp is not None and cp.brand == "ford" and cp.carFingerprint == CAR.LINCOLN_NAVIGATOR_MK4 and bool(cp.flags & FordFlags.CANFD)
          and not cp.passive and not cp.dashcamOnly and cp.fingerprintSource == "fw" and not cp.fuzzyFingerprint)


def available(cs, model) -> bool:
  return (cs.canValid and cs.gearShifter == "drive" and not (cs.leftBlinker or cs.rightBlinker or cs.steeringPressed or cs.brakePressed)
          and model.meta.laneChangeState == log.LaneChangeState.off and MIN_SPEED <= cs.vEgo and math.isfinite(cs.vEgo)
          and abs(model.action.desiredCurvature) * cs.vEgo ** 2 < .85)


def _lane_error(model, speed) -> tuple[float, float, float] | None:
  """Current center, persistent offset in meters and estimated road load in m/s²."""
  lines, probs, stds = model.laneLines, model.laneLineProbs, model.laneLineStds
  if len(lines) != 4 or len(probs) != 4 or len(stds) != 4:
    return None
  if not all(.75 <= probs[i] <= 1. and 0. < stds[i] < .25 for i in (1, 2)):
    return None
  left, right = lines[1].y, lines[2].y
  x, y = model.position.x, model.position.y
  if any(len(series) != len(GRID) for series in (left, right, x, y)):
    return None
  width = right[0] - left[0]
  center = (right[0] + left[0]) * .5
  if not (2.8 <= width <= 4.4 and abs(center) < .55):
    return None

  errors, offsets = [], []
  last_x = 0.
  for i in SAMPLES:
    distance = x[i]
    if not last_x < distance < GRID[-1]:
      return None
    last_x = distance
    j = bisect_right(GRID, distance)
    ratio = (distance - GRID[j - 1]) / (GRID[j] - GRID[j - 1])
    l = left[j - 1] + ratio * (left[j] - left[j - 1])
    r = right[j - 1] + ratio * (right[j] - right[j - 1])
    mid = (l + r) * .5
    offsets.append(mid - center)
    error = mid - y[i]
    if not (2.8 <= r - l <= 4.4 and abs((r - l) - width) < .35 and abs(error) <= min(.55, abs(center) + .18)):
      return None
    errors.append(error)
  # Do not chase a path that is crossing the center or veering away from it.
  if max(errors) - min(errors) > .25 or (min(center, *errors) < -.05 and max(center, *errors) > .05):
    return None
  # Estimate the road bend independently of the car's offset and heading.
  near, far = x[SAMPLES[0]], x[SAMPLES[-1]]
  if near < 3. or far - near < 2.:
    return None
  curvature = 2. * (offsets[-1] / far - offsets[0] / near) / (far - near)
  # Only correct an offset present now and on the entire planned path.
  drift = max(0., min(center, *errors)) + min(0., max(center, *errors))
  return center, drift, curvature * speed ** 2


class NavigatorBlendful:
  """Build a small, independently filtered acceleration request on sequential model frames."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.last_ns = 0
    self.since_ns = 0
    self.center = 0.
    self.adjustment = 0.
    self.damping = 0.
    self.streak = 0
    self.last_direction = 0
    self.edge_ns = 0
    self.reversals = 0

  def alternating(self, now: int, request: float, bend: float) -> bool:
    # Count successive half-cycles of small steering requests on a straight corridor.
    if abs(request) > .32 or abs(bend) > .20:
      self.streak = self.reversals = self.last_direction = 0
      return False
    if now - self.edge_ns > 1_500_000_000:
      self.reversals = self.last_direction = 0
    direction = 1 if request >= .05 else -1 if request <= -.05 else 0
    self.streak = self.streak + direction if self.streak * direction > 0 else direction
    if abs(self.streak) >= 3 and direction != self.last_direction:
      self.reversals = self.reversals + 1 if self.last_direction and now - self.edge_ns >= 500_000_000 else 0
      self.last_direction, self.edge_ns = direction, now
    return self.reversals >= 2

  def update(self, model, cs, eligible: bool) -> float:
    now = model.timestampEof
    if not eligible or now <= 0 or not available(cs, model):
      self.reset()
      return 0.
    evidence = _lane_error(model, cs.vEgo)
    if evidence is None:
      self.reset()
      return 0.

    center, error, bend = evidence
    elapsed = now - self.last_ns
    if not self.since_ns or not 25_000_000 <= elapsed <= 75_000_000 or abs(center - self.center) > .15:
      self.reset()
      self.since_ns = now
    self.center = center
    self.last_ns = now
    if now - self.since_ns < CONFIRM_NS:
      return 0.

    request = model.action.desiredCurvature * cs.vEgo ** 2
    # Respect the model in bends. Only ease repeated corrections away from center.
    taper = max(0., min(1., (.85 - max(abs(request), abs(bend))) / .45))
    target = math.copysign(min(.03, .12 * max(0., abs(error) - .05)), error) * taper
    dt = elapsed * 1e-9
    if self.adjustment * center <= 0. or not taper:
      self.adjustment = 0.
    step = (target - self.adjustment) * dt / (.15 + dt)
    self.adjustment += max(-MAX_RATE * dt, min(MAX_RATE * dt, step))
    # A reversal must never turn an old damping request into extra steering.
    if self.alternating(now, request, bend):
      # Off center, require the planned path to support the same offset.
      # Fade before the plan crosses center, while the lane evidence is still valid.
      centered = max(0., min(1., (.08 - abs(center)) / .04))
      moving_away = min(1., abs(error) / .05) if request * error < 0. else 0.
      limit = min(.03, .18 * abs(request)) * max(centered, moving_away)
      self.damping = min(limit, self.damping + MAX_RATE * dt)
    else:
      self.damping = 0.
    return self.adjustment - math.copysign(self.damping, request)


class SteeringTarget:
  """A driver override between camera frames must invalidate the old suggestion."""
  def __init__(self):
    self.resume_ns = 0

  def update(self, model, cs, now_ns: int, valid: bool) -> float:
    base = model.action.desiredCurvature
    delta = model.meta.navigatorBlendfulAccel
    if not (valid and available(cs, model) and abs(delta) <= MAX_ADJUSTMENT + 1e-7
            and 0 < model.timestampEof <= now_ns <= model.timestampEof + MAX_FRAME_AGE_NS):
      self.resume_ns = now_ns + CONFIRM_NS
      return base
    if model.timestampEof < self.resume_ns or not delta:
      return base
    return base + delta / cs.vEgo ** 2
