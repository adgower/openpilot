"""Opt-in Navigator Alpha pacing. Only the Ford propulsion ramp consumes this signal."""
import math

from opendbc.car import structs
from opendbc.car.ford.values import CAR, FordFlags
from openpilot.common.constants import CV
from openpilot.selfdrive.car.lead_speed import radar_is_aligned, stable_following


def create_alpha_smoothing(cp, params, sm):
  if (cp.brand == "ford" and cp.carFingerprint == CAR.LINCOLN_NAVIGATOR_MK4 and cp.flags & FordFlags.CANFD
      and cp.alphaLongitudinalAvailable and cp.openpilotLongitudinalControl and not cp.passive and not cp.dashcamOnly
      and not params.get_bool("IsReleaseBranch") and params.get_bool("AlphaLongitudinalEnabled")
      and params.get_bool("FordPrefAlphaSmoothing")):
    return NavigatorAlphaSmoothing(sm)
  return None


class NavigatorAlphaSmoothing:
  def __init__(self, sm):
    self.sm = sm
    self.highway = False
    self.last_ns = 0
    self.last_model_ns = 0
    self.since_ns = 0
    self.distance = 0.

  def eligible(self, now_ns, cc, cs):
    speed = cs.vEgo
    sm = self.sm
    previous_ns, self.last_ns = self.last_ns, now_ns
    if (not cc.enabled or not cc.longActive or cc.cruiseControl.cancel or cc.cruiseControl.override or not cs.canValid
        or cs.gearShifter != structs.CarState.GearShifter.drive or not cs.cruiseState.enabled
        or cs.standstill or cs.cruiseState.standstill or cs.stockAeb or cs.stockFcw
        or cc.actuators.longControlState != structs.CarControl.Actuators.LongControlState.pid
        or cc.hudControl.visualAlert == structs.CarControl.HUDControl.VisualAlert.fcw
        or cs.gasPressed or cs.brakePressed or not math.isfinite(speed)
        or not sm.valid['carControl'] or not 0 < sm.logMonoTime['carControl'] <= now_ns
        or now_ns - sm.logMonoTime['carControl'] > 100_000_000
        or (previous_ns and not 0 < now_ns - previous_ns <= 100_000_000)):
      self.highway = False
      self.since_ns = self.last_model_ns = 0
      return False

    # BluePilot's 50/45 mph hysteresis selects a following policy within Alpha.
    self.highway = speed > 50 * CV.MPH_TO_MS or (self.highway and speed >= 45 * CV.MPH_TO_MS)
    radar = sm['radarState']
    lead = radar.leadOne
    sample = radar.mdMonoTime
    if not (self.highway and sm.valid['radarState'] and 0 < sample <= sm.logMonoTime['radarState'] <= now_ns
            and now_ns - sm.logMonoTime['radarState'] <= 150_000_000 and radar_is_aligned(now_ns, radar)
            and sample >= self.last_model_ns and lead.present and 40 * CV.MPH_TO_MS < lead.vLead < 60.
            and abs(lead.vRel) <= .5 and math.isfinite(lead.aLeadK) and lead.aLeadK >= -.5
            and (not radar.leadTwo.present or radar.leadTwo.vRel >= -.5)
            and lead.dRel <= 3.5 * speed and stable_following(radar, speed)):
      self.since_ns = self.last_model_ns = 0
      return False

    # A repeated camera frame cannot build confidence. Reacquire after a gap or cut-in.
    if not self.since_ns or sample - self.last_model_ns > 100_000_000 or abs(lead.dRel - self.distance) > 2.:
      self.since_ns = sample
    self.last_model_ns, self.distance = sample, lead.dRel
    return sample - self.since_ns >= 200_000_000
