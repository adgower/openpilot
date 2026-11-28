import math

from opendbc.car.ford.blindspot import MAX_BLINDSPOT_AGE_NS
from openpilot.selfdrive.modeld.constants import ModelConstants


WAIT_NS = 500_000_000
MAX_FRAME_GAP_NS = 150_000_000
PREPARE_TIMEOUT_NS = 10_000_000_000
LANE_WIDTH_MIN = 2.75
LANE_WIDTH_MAX = 4.75
GEOMETRY_INDICES = tuple(min(range(len(ModelConstants.X_IDXS)), key=lambda i: abs(ModelConstants.X_IDXS[i] - x)) for x in (5., 15., 25.))


def adjacent_lane_visible(model, left: bool) -> bool:
  if model is None or len(model.laneLines) != 4 or len(model.laneLineProbs) != 4 or len(model.roadEdges) != 2 or len(model.roadEdgeStds) != 2:
    return False
  inner, outer, edge = (1, 0, 0) if left else (2, 3, 1)
  if not all(.70 <= model.laneLineProbs[i] <= 1. for i in (inner, outer)):
    return False
  edge_std = model.roadEdgeStds[edge]
  if not math.isfinite(edge_std) or edge_std < 0.:
    return False
  lines = (model.laneLines[inner], model.laneLines[outer], model.roadEdges[edge])
  if any(len(line.y) != ModelConstants.IDX_N or len(line.x) != ModelConstants.IDX_N for line in lines):
    return False
  direction = -1 if left else 1  # model coordinates are positive to the right
  for i in GEOMETRY_INDICES:
    if any(line.x[i] != ModelConstants.X_IDXS[i] for line in lines):
      return False
    boundary, outside, road_edge = (line.y[i] for line in lines)
    width = direction * (outside - boundary)
    edge_clearance = direction * (road_edge - boundary) - 2. * edge_std
    if not (LANE_WIDTH_MIN <= width <= LANE_WIDTH_MAX and math.isfinite(edge_clearance) and edge_clearance >= LANE_WIDTH_MIN):
      return False
  return True


def clear_blindspot_watermark(cs, left: bool, now_ns: int) -> int | None:
  if left:
    clear_ns, block_ns, occupied = cs.navigatorLeftBlindspotClearMonoTime, cs.navigatorLeftBlindspotBlockMonoTime, cs.leftBlindspot
  else:
    clear_ns, block_ns, occupied = cs.navigatorRightBlindspotClearMonoTime, cs.navigatorRightBlindspotBlockMonoTime, cs.rightBlindspot
  if not occupied and 0 <= block_ns < clear_ns and 0 <= now_ns - clear_ns <= MAX_BLINDSPOT_AGE_NS:
    return block_ns
  return None


class NavigatorLaneChange:
  def __init__(self):
    self.armed = False
    self.signal_blocked = False
    self.signal_start_ns = 0
    self.clear_since_ns = 0
    self.left = False
    self.last_frame_ns = 0
    self.left_block_before_signal: int | None = None
    self.right_block_before_signal: int | None = None

  def consume(self):
    self.armed = False
    self.signal_start_ns = 0
    self.clear_since_ns = 0

  def signal_permits_request(self, cs, active: bool, above_speed: bool, now_ns: int) -> bool:
    before_signal = self.left_block_before_signal if self.left else self.right_block_before_signal
    opposing = cs.steeringPressed and (cs.steeringTorque < 0 if self.left else cs.steeringTorque > 0)
    return (cs.leftBlinker != cs.rightBlinker and self.left == cs.leftBlinker and active and above_speed and math.isfinite(cs.vEgo)
            and not cs.brakePressed and not opposing and before_signal is not None and before_signal == clear_blindspot_watermark(cs, self.left, now_ns))

  def first_pulse_permitted(self, cs, active: bool, above_speed: bool, now_ns: int) -> bool:
    return 0 <= now_ns - self.last_frame_ns <= MAX_FRAME_GAP_NS and self.signal_permits_request(cs, active, above_speed, now_ns)

  def check(self, cs, active, above_speed, in_maneuver, now_ns, valid, model, driver_attentive) -> tuple[bool, bool]:
    """Return whether the stock lane-change state may proceed and whether to request a timed start."""
    frame_gap = now_ns - self.last_frame_ns
    self.last_frame_ns = now_ns
    if in_maneuver:
      return True, False
    if not cs.leftBlinker and not cs.rightBlinker:
      self.consume()
      self.armed = active and valid and now_ns > 0
      self.signal_blocked = False
      if self.armed:
        # A warning and a clear can both arrive between our last OFF sample
        # and our first ON sample. Anchor evidence before the signal edge.
        self.left_block_before_signal = clear_blindspot_watermark(cs, True, now_ns)
        self.right_block_before_signal = clear_blindspot_watermark(cs, False, now_ns)
      return False, False
    if not self.armed:
      return False, False

    one_blinker = cs.leftBlinker != cs.rightBlinker
    if not self.signal_start_ns and one_blinker:
      self.left = cs.leftBlinker
      self.signal_start_ns = now_ns
    if not (valid and 0 < frame_gap <= MAX_FRAME_GAP_NS and 0 <= now_ns - self.signal_start_ns < PREPARE_TIMEOUT_NS
            and self.signal_permits_request(cs, active, above_speed, now_ns)):
      self.signal_blocked = self.signal_start_ns != 0
      self.consume()
      return False, False

    if not driver_attentive:
      self.clear_since_ns = 0
      return True, False
    if not adjacent_lane_visible(model, self.left):
      self.clear_since_ns = 0
      return True, False
    if not self.clear_since_ns:
      self.clear_since_ns = now_ns
    return True, now_ns - self.clear_since_ns >= WAIT_NS
