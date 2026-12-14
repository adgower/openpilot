import math
from collections import deque

from opendbc.car.ford.blindspot import MAX_BLINDSPOT_AGE_NS
from openpilot.selfdrive.modeld.constants import ModelConstants


WAIT_NS = 500_000_000
STEERING_RELEASE_NS = 100_000_000
MAX_FRAME_GAP_NS = 150_000_000
# Model and driver-monitor observations arrive at 20 Hz. A missed observation
# invalidates the evidence used to start on a new input before inference.
MAX_OBSERVATION_GAP_NS = 75_000_000
MIN_POSE_INTERVAL_NS = 100_000_000
MAX_POSE_INTERVAL_NS = 750_000_000
RETURN_ATTENTION_NS = 350_000_000
PREPARE_TIMEOUT_NS = 10_000_000_000
LANE_WIDTH_MIN = 2.75
LANE_WIDTH_MAX = 4.75
WIDTH_DIP_M = .025
WIDTH_DIP_CLEAR_NS = 200_000_000
GEOMETRY_INDICES = tuple(min(range(len(ModelConstants.X_IDXS)), key=lambda i: abs(ModelConstants.X_IDXS[i] - x)) for x in (5., 15., 25.))


def adjacent_lane_geometry(model, left: bool, *, classify_width_dip: bool = False) -> str:
  if model is None or len(model.laneLines) != 4 or len(model.laneLineProbs) != 4 or len(model.roadEdges) != 2 or len(model.roadEdgeStds) != 2:
    return 'invalidGeometry'
  inner, outer, edge = (1, 0, 0) if left else (2, 3, 1)
  if not .70 <= model.laneLineProbs[inner] <= 1.:
    return 'innerLineUncertain'
  if not .70 <= model.laneLineProbs[outer] <= 1.:
    return 'outerLineUncertain'
  edge_std = model.roadEdgeStds[edge]
  if not math.isfinite(edge_std) or edge_std < 0.:
    return 'invalidGeometry'
  lines = (model.laneLines[inner], model.laneLines[outer], model.roadEdges[edge])
  if any(len(line.y) != ModelConstants.IDX_N or len(line.x) != ModelConstants.IDX_N for line in lines):
    return 'invalidGeometry'
  direction = -1 if left else 1  # model coordinates are positive to the right
  width_dip = False
  for i in GEOMETRY_INDICES:
    if any(line.x[i] != ModelConstants.X_IDXS[i] for line in lines):
      return 'invalidGeometry'
    boundary, outside, road_edge = (line.y[i] for line in lines)
    width = direction * (outside - boundary)
    edge_clearance = direction * (road_edge - boundary) - 2. * edge_std
    if not (math.isfinite(width) and math.isfinite(edge_clearance)):
      return 'invalidGeometry'
    if width < LANE_WIDTH_MIN:
      if not classify_width_dip or width_dip or width < LANE_WIDTH_MIN - WIDTH_DIP_M or min(model.laneLineProbs[inner], model.laneLineProbs[outer]) < .85:
        return 'tooNarrow'
      width_dip = True
    if width > LANE_WIDTH_MAX:
      return 'tooWide'
    if edge_clearance < LANE_WIDTH_MIN:
      return 'roadEdgeTooClose'
  return 'singleWidthDip' if width_dip else 'confirmed'


def adjacent_lane_visible(model, left: bool) -> bool:
  return adjacent_lane_geometry(model, left) == 'confirmed'


def clear_blindspot_watermark(cs, left: bool, now_ns: int) -> int | None:
  if left:
    clear_ns, block_ns, occupied = cs.navigatorLeftBlindspotClearMonoTime, cs.navigatorLeftBlindspotBlockMonoTime, cs.leftBlindspot
  else:
    clear_ns, block_ns, occupied = cs.navigatorRightBlindspotClearMonoTime, cs.navigatorRightBlindspotBlockMonoTime, cs.rightBlindspot
  if not occupied and 0 <= block_ns < clear_ns and 0 <= now_ns - clear_ns <= MAX_BLINDSPOT_AGE_NS:
    return block_ns
  return None


def pose_observation(dm) -> bool | None:
  """True for pose-only distraction, False for clear vision attention, None for unavailable or conflicting evidence."""
  if dm is None or dm.activePolicy != "vision" or dm.alertLevel != "none" or dm.lockout or dm.alwaysOnLockout or dm.noResponseForceDecel:
    return None
  vision = dm.visionPolicyState
  if not vision.faceDetected or not vision._has("distractedTypes"):
    return None
  flags = vision.distractedTypes
  if flags.eye or flags.phone or flags.sleep or flags.pose != vision.isDistracted:
    return None
  return flags.pose


class NavigatorLaneChange:
  def __init__(self):
    self.armed = False
    self.confirm_only = False
    self.steering_released_since_ns = 0
    self.signal_blocked = False
    self.wait_prompt = "waiting"
    self.signal_start_ns = 0
    self.geometry_counts = {}
    self.geometry_report_until_ns = 0
    self.clear_since_ns = 0
    self.width_credit_ns = self.strict_geometry_since_ns = 0
    self.geometry_frame_id = self.geometry_image_ns = 0
    self.lane_visible_from_signal = False
    self.first_lane_image_ns = 0
    self.last_lane_image_ns = 0
    self.last_lane_frame_id = 0
    self.attention_since_ns = 0
    self.last_monitor_ns = 0
    self.last_driver_frame_id = 0
    self.pose_since_ns = self.pose_deadline_ns = self.pose_return_ns = 0
    self.pose_recovery_blocked = False
    # Keep a bounded source history. Read raw attention flags only if the signal starts during a pose interruption.
    self.before_signal_monitor = deque(maxlen=20)
    self.left = False
    self.last_frame_ns = 0
    self.left_block_before_signal: int | None = None
    self.right_block_before_signal: int | None = None

  def consume(self):
    self.armed = False
    self.confirm_only = False
    self.steering_released_since_ns = 0
    self.signal_start_ns = 0
    self.clear_since_ns = 0
    self.width_credit_ns = self.strict_geometry_since_ns = 0
    self.geometry_frame_id = self.geometry_image_ns = 0
    self.lane_visible_from_signal = False
    self.first_lane_image_ns = 0
    self.last_lane_image_ns = 0
    self.last_lane_frame_id = self.last_driver_frame_id = 0
    self.attention_since_ns = self.last_monitor_ns = 0
    self.pose_since_ns = self.pose_deadline_ns = self.pose_return_ns = 0
    self.pose_recovery_blocked = False

  def write_geometry_report(self, driving_model_data, now_ns: int):
    if self.geometry_counts and now_ns <= self.geometry_report_until_ns:
      driving_model_data.meta.navigatorLaneGeometry = self.geometry_counts

  def check_width_dip(self, model, outcome, now_ns, frame_gap):
    """Keep strictly confirmed camera time on either side of a single marginal width measurement."""
    previous_image_ns = self.geometry_image_ns
    image_ns = model.timestampEof if model is not None else 0
    frame_id = model.frameId if model is not None else 0
    fresh = frame_id > 0 and image_ns > 0 and 0 <= now_ns - image_ns <= MAX_OBSERVATION_GAP_NS
    consecutive = (fresh and frame_id == self.geometry_frame_id + 1 and 0 < image_ns - previous_image_ns <= MAX_OBSERVATION_GAP_NS
                   and 0 < frame_gap <= MAX_OBSERVATION_GAP_NS)
    self.geometry_frame_id, self.geometry_image_ns = frame_id, image_ns
    if not consecutive:
      self.width_credit_ns = self.strict_geometry_since_ns = 0
    if outcome == 'confirmed' and fresh:
      if not self.strict_geometry_since_ns:
        self.strict_geometry_since_ns = image_ns
      clear_ns = image_ns - self.strict_geometry_since_ns
      return self.width_credit_ns > 0 and clear_ns >= WIDTH_DIP_CLEAR_NS and self.width_credit_ns + clear_ns >= WAIT_NS

    clear_ns = previous_image_ns - self.strict_geometry_since_ns if self.strict_geometry_since_ns else 0
    self.strict_geometry_since_ns = 0
    if (outcome == 'tooNarrow' and clear_ns >= WIDTH_DIP_CLEAR_NS and not self.width_credit_ns
        and adjacent_lane_geometry(model, self.left, classify_width_dip=True) == 'singleWidthDip'):
      self.width_credit_ns = clear_ns
    else:
      self.width_credit_ns = 0
    return False

  def signal_permits_request(self, cs, active: bool, above_speed: bool, now_ns: int) -> bool:
    before_signal = self.left_block_before_signal if self.left else self.right_block_before_signal
    opposing = cs.steeringPressed and (cs.steeringTorque < 0 if self.left else cs.steeringTorque > 0)
    return (cs.leftBlinker != cs.rightBlinker and self.left == cs.leftBlinker and active and above_speed and math.isfinite(cs.vEgo)
            and not cs.brakePressed and not opposing and before_signal is not None and before_signal == clear_blindspot_watermark(cs, self.left, now_ns))

  def first_pulse_permitted(self, cs, active: bool, above_speed: bool, now_ns: int) -> bool:
    return 0 <= now_ns - self.last_frame_ns <= MAX_FRAME_GAP_NS and self.signal_permits_request(cs, active, above_speed, now_ns)

  def observe_steering_release(self, cs, model, driver_attentive: bool, now_ns: int):
    image_ns = model.timestampEof if model is not None else 0
    frame_id = model.frameId if model is not None else 0
    if cs.steeringPressed or not driver_attentive or frame_id <= 0 or image_ns <= 0 or not 0 <= now_ns - image_ns <= MAX_OBSERVATION_GAP_NS:
      self.steering_released_since_ns = 0
    elif (not self.steering_released_since_ns or frame_id != self.last_lane_frame_id + 1
          or not 0 < image_ns - self.last_lane_image_ns <= MAX_OBSERVATION_GAP_NS):
      self.steering_released_since_ns = image_ns
    self.last_lane_frame_id, self.last_lane_image_ns = frame_id, image_ns

  def nudge_at_input(self, cs, frame_id: int, image_ns: int, now_ns: int) -> bool:
    return (self.steering_released_since_ns > 0 and self.last_lane_image_ns - self.steering_released_since_ns >= STEERING_RELEASE_NS
            and frame_id == self.last_lane_frame_id + 1 and 0 < image_ns - self.last_lane_image_ns <= MAX_OBSERVATION_GAP_NS
            and 0 <= now_ns - image_ns <= MAX_OBSERVATION_GAP_NS and now_ns - self.signal_start_ns < PREPARE_TIMEOUT_NS
            and cs.steeringPressed and (cs.steeringTorque > 0 if self.left else cs.steeringTorque < 0))

  def continuous_evidence_at_input(self, monitor_ns: int, driver_frame_id: int, image_ns: int, frame_id: int, now_ns: int, driver_monitor_state=None) -> bool:
    return (self.lane_visible_from_signal and self.last_frame_ns - self.signal_start_ns >= WAIT_NS
            and self.last_lane_image_ns - self.first_lane_image_ns >= WAIT_NS
            and frame_id == self.last_lane_frame_id + 1 and driver_frame_id == self.last_driver_frame_id + 1
            and 0 < image_ns - self.last_lane_image_ns <= MAX_OBSERVATION_GAP_NS
            and 0 <= now_ns - image_ns <= MAX_OBSERVATION_GAP_NS
            and now_ns - self.signal_start_ns < PREPARE_TIMEOUT_NS and self.attention_since_ns > 0
            and 0 < monitor_ns - self.last_monitor_ns <= MAX_OBSERVATION_GAP_NS and 0 <= now_ns - monitor_ns <= MAX_OBSERVATION_GAP_NS
            and (monitor_ns - self.attention_since_ns >= WAIT_NS or
                 (not self.pose_recovery_blocked and self.pose_return_ns > 0 and monitor_ns - self.pose_return_ns >= RETURN_ATTENTION_NS
                  and pose_observation(driver_monitor_state) is False)))

  def preceding_clear_monitor_ns(self, monitor_ns: int, driver_frame_id: int) -> int:
    newest_ns = monitor_ns
    for stamp, frame_id, dm in reversed(self.before_signal_monitor):
      if stamp == newest_ns and frame_id == driver_frame_id:
        continue
      if (frame_id + 1 != driver_frame_id or not 0 < newest_ns - stamp <= MAX_OBSERVATION_GAP_NS or monitor_ns - stamp > MAX_POSE_INTERVAL_NS):
        break
      pose = pose_observation(dm)
      if pose is False:
        return stamp
      if pose is None:
        break
      newest_ns, driver_frame_id = stamp, frame_id
    return 0

  def observe_pose(self, driver_monitor_state, monitor_ns: int, driver_frame_id: int, first_signal: bool):
    pose = pose_observation(driver_monitor_state)
    if pose is None:
      self.pose_recovery_blocked = True
    elif pose:
      if not self.pose_since_ns:
        prior_clear = self.preceding_clear_monitor_ns(monitor_ns, driver_frame_id) if first_signal else self.last_monitor_ns
        self.pose_since_ns = monitor_ns
        self.pose_deadline_ns = prior_clear + MAX_POSE_INTERVAL_NS if prior_clear else 0
        self.pose_return_ns = 0
      if monitor_ns >= self.pose_deadline_ns:
        self.pose_recovery_blocked = True
    elif self.pose_since_ns:
      if monitor_ns > self.pose_deadline_ns:
        self.pose_recovery_blocked = True
      elif self.last_monitor_ns - self.pose_since_ns >= MIN_POSE_INTERVAL_NS:
        self.pose_return_ns = monitor_ns
      self.pose_since_ns = 0

  def check(self, cs, active, above_speed, in_maneuver, now_ns, valid, model, driver_attentive,
            driver_monitoring_ns=0, driver_frame_id=0, driver_monitor_state=None, steering_was_pressed=False) -> tuple[bool, bool]:
    """Return whether the stock lane-change state may proceed and whether to request a timed start."""
    frame_gap = now_ns - self.last_frame_ns
    self.last_frame_ns = now_ns
    if not cs.leftBlinker and not cs.rightBlinker:
      self.consume()
      self.armed = active and valid and now_ns > 0
      self.signal_blocked = False
      if (self.armed and driver_monitor_state is not None and driver_frame_id > 0 and driver_monitoring_ns > 0
          and 0 <= now_ns - driver_monitoring_ns <= MAX_OBSERVATION_GAP_NS):
        self.before_signal_monitor.append((driver_monitoring_ns, driver_frame_id, driver_monitor_state))
      else:
        self.before_signal_monitor.clear()
      if self.armed:
        # A warning and a clear can both arrive between our last OFF sample
        # and our first ON sample. Anchor evidence before the signal edge.
        self.left_block_before_signal = clear_blindspot_watermark(cs, True, now_ns)
        self.right_block_before_signal = clear_blindspot_watermark(cs, False, now_ns)
      return in_maneuver, False
    if not self.armed:
      return in_maneuver, False

    one_blinker = cs.leftBlinker != cs.rightBlinker
    first_signal = not self.signal_start_ns and one_blinker
    if first_signal:
      # A repeat signal or a manual turn already underway while attention
      # is unconfirmed needs a release and a fresh, attentive nudge.
      self.confirm_only = in_maneuver or (steering_was_pressed and cs.steeringPressed and not driver_attentive)
      if not in_maneuver:
        self.left = cs.leftBlinker
      self.signal_start_ns = now_ns
    if not (valid and 0 < frame_gap <= MAX_FRAME_GAP_NS and 0 <= now_ns - self.signal_start_ns < PREPARE_TIMEOUT_NS
            and self.signal_permits_request(cs, active, above_speed, now_ns)):
      self.signal_blocked = self.signal_start_ns != 0
      self.before_signal_monitor.clear()
      self.consume()
      return in_maneuver, False

    if self.confirm_only:
      self.wait_prompt = "stock" if driver_attentive else "attentionUnconfirmed"
      if not in_maneuver:
        self.observe_steering_release(cs, model, driver_attentive, now_ns)
      return True, False

    track_lane = first_signal or self.lane_visible_from_signal
    outcome = None
    if driver_attentive or track_lane:
      outcome = adjacent_lane_geometry(model, self.left)
      if self.geometry_counts.get('signalStartMonoTime') != self.signal_start_ns:
        self.geometry_counts = {'signalStartMonoTime': self.signal_start_ns, 'left': self.left}
      self.geometry_counts[outcome] = self.geometry_counts.get(outcome, 0) + 1
      # Leave the final counts visible across the 2 Hz quick log's next sample.
      self.geometry_report_until_ns = now_ns + 1_000_000_000
    visible = outcome == 'confirmed'
    width_recovered = self.check_width_dip(model, outcome if driver_attentive else None, now_ns, frame_gap)
    image_ns = model.timestampEof if visible and track_lane else 0
    frame_id = model.frameId if image_ns else 0
    if first_signal:
      self.first_lane_image_ns = image_ns
    self.lane_visible_from_signal = (track_lane and visible and frame_id > 0 and 0 < image_ns <= now_ns and 0 < frame_gap <= MAX_OBSERVATION_GAP_NS
                                     and (first_signal or (frame_id == self.last_lane_frame_id + 1 and
                                          0 < image_ns - self.last_lane_image_ns <= MAX_OBSERVATION_GAP_NS)))
    self.last_lane_image_ns = image_ns
    self.last_lane_frame_id = frame_id
    # SubMaster can return the same monitor report twice or skip a report.
    # Only consecutive driver-camera frames can extend the early-start interval.
    if self.lane_visible_from_signal and driver_frame_id > 0 and 0 < driver_monitoring_ns <= now_ns:
      repeated = driver_frame_id == self.last_driver_frame_id and driver_monitoring_ns == self.last_monitor_ns
      consecutive = driver_frame_id == self.last_driver_frame_id + 1 and 0 < driver_monitoring_ns - self.last_monitor_ns <= MAX_OBSERVATION_GAP_NS
      if now_ns - driver_monitoring_ns > MAX_OBSERVATION_GAP_NS or not (first_signal or repeated or consecutive):
        self.pose_recovery_blocked = True
      if not self.pose_recovery_blocked and not repeated:
        self.observe_pose(driver_monitor_state, driver_monitoring_ns, driver_frame_id, first_signal)
      if not driver_attentive:
        self.attention_since_ns = 0
      elif not self.attention_since_ns or not (repeated or consecutive):
        self.attention_since_ns = driver_monitoring_ns
      self.last_monitor_ns = driver_monitoring_ns
      self.last_driver_frame_id = driver_frame_id
    else:
      self.pose_recovery_blocked = True
      self.attention_since_ns = self.last_monitor_ns = 0
      self.last_driver_frame_id = 0
    if first_signal:
      self.before_signal_monitor.clear()

    if not driver_attentive:
      self.wait_prompt = "attentionUnconfirmed"
      self.clear_since_ns = 0
      return True, False
    if not visible:
      self.wait_prompt = "waiting" if self.width_credit_ns else "laneUnconfirmed"
      self.clear_since_ns = 0
      return True, False
    self.wait_prompt = "waiting"
    if not self.clear_since_ns:
      self.clear_since_ns = now_ns
    clear_ns = now_ns - self.clear_since_ns
    self.geometry_counts['longestClearMs'] = max(self.geometry_counts.get('longestClearMs', 0), clear_ns // 1_000_000)
    return True, clear_ns >= WAIT_NS or width_recovered
