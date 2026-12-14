from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.
LANE_CHANGE_START_TIME = 0.5

class DesireHelper:
  def __init__(self, navigator_nudgeless=False):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.prev_one_blinker = False
    self.prev_steering_pressed = False
    self.steering_pressed = False
    self.desire = log.Desire.none
    self.navigator = None
    self.navigator_signal_blocked = False
    self.navigator_auto_maneuver = False
    self.navigator_auto_pending = False
    self.navigator_repeat_maneuver = False
    if navigator_nudgeless:
      from openpilot.selfdrive.controls.lib.navigator_lane_change import NavigatorLaneChange
      self.navigator = NavigatorLaneChange()

  def cancel_navigator_maneuver(self):
    if self.navigator_auto_maneuver or self.navigator_repeat_maneuver:
      self.navigator_auto_maneuver = self.navigator_auto_pending = self.navigator_repeat_maneuver = False
      self.navigator.signal_blocked = True
      self.navigator.consume()
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_timer = 0.0
      self.desire = log.Desire.none

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  def start_lane_change(self, automatic):
    self.lane_change_state = LaneChangeState.laneChangeStarting
    self.lane_change_timer = 0.0
    self.desire = log.Desire.laneChangeLeft if self.lane_change_direction == LaneChangeDirection.left else log.Desire.laneChangeRight
    if self.navigator is not None:
      self.navigator_repeat_maneuver = self.navigator.confirm_only
      self.navigator.consume()
      self.navigator_auto_maneuver = self.navigator_auto_pending = automatic

  def update(self, carstate, lateral_active, lane_change_prob, *, now_ns=0, inputs_valid=False, model_data=None, driver_attentive=False,
             driver_monitoring_ns=0, driver_frame_id=0, driver_monitor_state=None):
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN
    can_wait, timed_request = True, False
    if self.navigator is not None:
      in_maneuver = self.lane_change_state == LaneChangeState.laneChangeStarting
      can_wait, timed_request = self.navigator.check(carstate, lateral_active, v_ego >= LANE_CHANGE_SPEED_MIN, in_maneuver, now_ns,
                                                    inputs_valid, model_data, driver_attentive, driver_monitoring_ns, driver_frame_id,
                                                    driver_monitor_state, steering_was_pressed=self.prev_steering_pressed)
      self.navigator_signal_blocked = not in_maneuver and one_blinker and self.navigator.signal_blocked

    # only count steering presses that start after engaging
    self.steering_pressed = lateral_active and carstate.steeringPressed and (self.steering_pressed or not self.prev_steering_pressed)
    self.prev_steering_pressed = carstate.steeringPressed

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX or not can_wait:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_timer = 0.0
    else:
      if self.lane_change_state == LaneChangeState.off and one_blinker and not self.prev_one_blinker and not below_lane_change_speed:
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_timer = 0.0
        # Initialize lane change direction to prevent UI alert flicker
        self.lane_change_direction = self.get_lane_change_direction(carstate)

      elif self.lane_change_state == LaneChangeState.preLaneChange:
        # Update lane change direction
        self.lane_change_direction = self.get_lane_change_direction(carstate)

        torque_applied = self.steering_pressed and \
                         ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                          (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))
        manual_request = torque_applied and (self.navigator is None or (driver_attentive and not self.navigator.confirm_only))
        automatic_request = timed_request and not carstate.steeringPressed

        blindspot_detected = ((carstate.leftBlindspot and self.lane_change_direction == LaneChangeDirection.left) or
                              (carstate.rightBlindspot and self.lane_change_direction == LaneChangeDirection.right))

        if not one_blinker or below_lane_change_speed:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
        elif (manual_request or automatic_request) and not blindspot_detected:
          self.start_lane_change(automatic_request)

      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        self.lane_change_timer += DT_MDL

        if lane_change_prob < 0.02 and self.lane_change_timer >= LANE_CHANGE_START_TIME:
          self.lane_change_timer = 0.0
          if one_blinker and (self.navigator is None or self.navigator.confirm_only):
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_direction = self.get_lane_change_direction(carstate)
          else:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none

    self.prev_one_blinker = one_blinker and lateral_active
    if self.lane_change_state != LaneChangeState.laneChangeStarting:
      self.navigator_auto_maneuver = self.navigator_auto_pending = self.navigator_repeat_maneuver = False

    self.desire = log.Desire.none
    if self.lane_change_state == LaneChangeState.laneChangeStarting:
      if self.lane_change_direction == LaneChangeDirection.left:
        self.desire = log.Desire.laneChangeLeft
      elif self.lane_change_direction == LaneChangeDirection.right:
        self.desire = log.Desire.laneChangeRight
