#!/usr/bin/env python3
import os
import time
import threading
from functools import partial

import openpilot.cereal.messaging as messaging

from openpilot.cereal import log
from opendbc.car.structs import car

from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog, ForwardingHandler

from opendbc.car import DT_CTRL, structs
from opendbc.car.can_definitions import CanData, CanRecvCallable, CanSendCallable
from opendbc.car.carlog import carlog
from opendbc.car.fw_versions import ObdCallback
from opendbc.car.car_helpers import get_car, interfaces
from opendbc.car.interfaces import CarInterfaceBase, RadarInterfaceBase
from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.selfdrive.car.navigator_identity import migrate_previous_navigator_params

REPLAY = "REPLAY" in os.environ

EventName = log.OnroadEvent.EventName

# forward
carlog.addHandler(ForwardingHandler(cloudlog))


def obd_callback(params: Params) -> ObdCallback:
  def set_obd_multiplexing(obd_multiplexing: bool):
    if params.get_bool("ObdMultiplexingEnabled") != obd_multiplexing:
      cloudlog.warning(f"Setting OBD multiplexing to {obd_multiplexing}")
      params.remove("ObdMultiplexingChanged")
      params.put_bool("ObdMultiplexingEnabled", obd_multiplexing, block=True)
      params.get_bool("ObdMultiplexingChanged", block=True)
      cloudlog.warning("OBD multiplexing set successfully")
  return set_obd_multiplexing


def can_comm_callbacks(logcan: messaging.SubSocket, sendcan: messaging.PubSocket) -> tuple[CanRecvCallable, CanSendCallable]:
  def can_recv(wait_for_one: bool = False) -> list[list[CanData]]:
    """
    wait_for_one: wait the normal logcan socket timeout for a CAN packet, may return empty list if nothing comes

    Returns: CAN packets comprised of CanData objects for easy access
    """
    ret = []
    for can in messaging.drain_sock(logcan, wait_for_one=wait_for_one):
      ret.append([CanData(msg.address, msg.dat, msg.src) for msg in can.can])
    return ret

  def can_send(msgs: list[CanData]) -> None:
    sendcan.send(can_list_to_can_capnp(msgs, msgtype='sendcan'))

  return can_recv, can_send


class Car:
  CI: CarInterfaceBase
  RI: RadarInterfaceBase
  CP: car.CarParams

  def __init__(self, CI=None, RI=None) -> None:
    live_hardware = CI is None and not REPLAY
    self.prediction_pilot = None
    self.pilot_state_ns = 0
    self.pilot_state_valid = False
    self.can_sock = messaging.sub_sock('can', timeout=20)
    self.pm = messaging.PubMaster(['sendcan', 'carState', 'carParams', 'carOutput', 'radarTracks'])

    self.can_rcv_cum_timeout_counter = 0

    self.CC_prev = car.CarControl.new_message()
    self.CS_prev = car.CarState.new_message()
    self.initialized_prev = False

    self.last_actuators_output = structs.CarControl.Actuators()

    self.params = Params()

    self.can_callbacks = can_comm_callbacks(self.can_sock, self.pm.sock['sendcan'])

    is_release = self.params.get_bool("IsReleaseBranch")

    if CI is None:
      # wait for one pandaState and one CAN packet
      print("Waiting for CAN messages...")
      while True:
        can = messaging.recv_one_retry(self.can_sock)
        if len(can.can) > 0:
          break

      alpha_long_allowed = self.params.get_bool("AlphaLongitudinalEnabled")

      cached_params = None
      cached_params_raw = self.params.get("CarParamsCache")
      if cached_params_raw is not None:
        with car.CarParams.from_bytes(cached_params_raw) as _cached_params:
          cached_params = _cached_params

      self.CI = get_car(*self.can_callbacks, obd_callback(self.params), alpha_long_allowed, is_release, cached_params,
                        ford_pinion_curvature=self.params.get_bool("FordPrefSteerAngleCurvature"),
                        ford_low_speed_gain=self.params.get_bool("FordPrefLowSpeedGain"))
      self.RI = interfaces[self.CI.CP.carFingerprint].RadarInterface(self.CI.CP)
      self.CP = self.CI.CP

      # continue onto next fingerprinting step in pandad
      self.params.put_bool("FirmwareQueryDone", True, block=True)
    else:
      assert RI is not None
      self.CI, self.CP = CI, CI.CP
      self.RI = RI

    # Explicit offroad trial selection; missing/default parameter preserves baseline.
    self.tracking_trial = None
    self.tracking_motion = None
    self.tracking_state_ns = 0
    if self.CI.CC is not None:
      from openpilot.selfdrive.car.tracking_context import create_tracking_trial, high_speed_opt_in
      from openpilot.selfdrive.car.calibration_context import roll_mapping_opt_in
      self.tracking_trial = create_tracking_trial(self.CP, enabled=self.params.get_bool("FordPrefPersistentTracking"),
                                                  roll_mapping_enabled=roll_mapping_opt_in(self.params),
                                                  high_speed_enabled=high_speed_opt_in(self.params))
      if self.tracking_trial is not None:
        self.CI.CC.lateral_angle = self.tracking_trial
        if hasattr(self.tracking_trial, "set_motion"):
          from openpilot.selfdrive.car.motion_context import MotionContext
          self.tracking_motion = MotionContext()

    services = ['pandaStates', 'carControl', 'onroadEvents', 'modelV2', 'deviceMotion', 'extrinsicsCalibration', 'radarState']
    relief = getattr(self.tracking_trial, 'steady_curve_relief', None)
    if relief is not None:
      services.append('controlsState')
    self.sm = messaging.SubMaster(services)
    if relief is not None:
      from opendbc.car.ford.lateral_angle_centered_hold import CenteredCommandHold
      from openpilot.selfdrive.car.tracking_context import steady_curve_inputs
      parser = self.CI.can_parsers['pt']
      relief.read_inputs = partial(steady_curve_inputs, self.sm, parser)
      self.tracking_trial.steady_curve_relief = CenteredCommandHold(relief, parser)

    from opendbc.car.ford.longitudinal_coordination import coordination_available
    self.longitudinal_coordination_enabled = bool(
      coordination_available(self.CP) and self.params.get_bool("FordPrefLongitudinalCoordination"))
    self.coordination_pose_refresher = None
    self.coordination_pose_sm = None
    if self.CI.CC is not None and self.longitudinal_coordination_enabled:
      self.CI.CC.longitudinal_coordination_enabled = True
      from openpilot.selfdrive.car.longitudinal_context import retention_startup_enabled, history_release_startup_enabled, coast_reference_startup_enabled
      self.CI.CC.configure_retention(enabled=retention_startup_enabled(supported=True))
      configure_history_release = getattr(self.CI.CC, "configure_history_release", None)
      if callable(configure_history_release):
        configure_history_release(enabled=history_release_startup_enabled(supported=True))
      reference_enabled = coast_reference_startup_enabled(supported=True)
      configure_reference = getattr(self.CI.CC, "configure_coast_reference", None)
      if callable(configure_reference):
        configure_reference(enabled=reference_enabled)
      elif reference_enabled:
        raise ValueError("Navigator coast reference requires a paired consumer with reference support")
      self.CI.CS.enable_longitudinal_coordination(self.CI.can_parsers['pt'])
      from openpilot.selfdrive.car.longitudinal_pose import ConsumerPoseRefresh
      self.coordination_pose_refresher = ConsumerPoseRefresh(clock_ns=None if REPLAY else time.monotonic_ns)
      self.coordination_pose_sm = messaging.SubMaster(['deviceMotion', 'extrinsicsCalibration'])

    if live_hardware and self.CI.CC is not None and self.longitudinal_coordination_enabled:
      from openpilot.selfdrive.car.prediction_pilot import create_prediction_pilot
      try:
        self.prediction_pilot = create_prediction_pilot(self.params, self.CP)
        self.CI.CC.prediction_pilot = self.prediction_pilot
      except Exception:
        cloudlog.exception("Prediction pilot unavailable; preserving baseline controller")

    self.CP.alternativeExperience = 0
    openpilot_enabled_toggle = self.params.get_bool("OpenpilotEnabledToggle")
    controller_available = self.CI.CC is not None and openpilot_enabled_toggle and not self.CP.dashcamOnly
    self.CP.passive = not controller_available or self.CP.dashcamOnly
    if self.CP.passive:
      safety_config = structs.CarParams.SafetyConfig()
      safety_config.safetyModel = structs.CarParams.SafetyModel.noOutput
      self.CP.safetyConfigs = [safety_config]

    if controller_available and self.CP.brand == "ford" and self.CP.openpilotLongitudinalControl:
      from openpilot.selfdrive.car.navigator_alpha_smoothing import create_alpha_smoothing
      self.CI.CC.alpha_smoothing = create_alpha_smoothing(self.CP, self.params, self.sm)

    self.vision_curve = None
    if live_hardware and controller_available and self.params.get_bool("FordPrefVisionCurveSpeed"):
      from openpilot.selfdrive.car.vision_curve_context import VisionCurveContext, supported
      if supported(self.CP):
        from opendbc.car.ford.values import FordSafetyFlags
        self.CP.safetyConfigs[-1].safetyParam |= FordSafetyFlags.VISION_CURVE_SPEED.value
        self.vision_curve = VisionCurveContext(comfort=True, motion=self.tracking_motion)
        self.CI.CC.vision_curve_enabled = True

    if self.CP.secOcRequired:
      # Copy user key if available
      try:
        with open("/cache/params/SecOCKey") as f:
          user_key = f.readline().strip()
          if len(user_key) == 32:
            self.params.put("SecOCKey", user_key, block=True)
      except Exception:
        pass

      secoc_key = self.params.get("SecOCKey")
      if secoc_key is not None:
        saved_secoc_key = bytes.fromhex(secoc_key.strip())
        if len(saved_secoc_key) == 16:
          self.CP.secOcKeyAvailable = True
          self.CI.CS.secoc_key = saved_secoc_key
          if controller_available:
            self.CI.CC.secoc_key = saved_secoc_key
        else:
          cloudlog.warning("Saved SecOC key is invalid")

    # Write previous route's CarParams
    prev_cp = self.params.get("CarParamsPersistent")
    if prev_cp is not None:
      self.params.put("CarParamsPrevRoute", migrate_previous_navigator_params(prev_cp, self.CP), block=True)

    # Write CarParams for controls and radard
    cp_bytes = self.CP.to_bytes()
    self.params.put("CarParams", cp_bytes, block=True)
    self.params.put("CarParamsCache", cp_bytes)
    self.params.put("CarParamsPersistent", cp_bytes)

    self.v_cruise_helper = VCruiseHelper(self.CP)

    self.is_metric = self.params.get_bool("IsMetric")
    self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)

    # card is driven by can recv, expected at 100Hz
    self.rk = Ratekeeper(100, print_delay_threshold=None)

  def state_update(self) -> tuple[car.CarState, structs.RadarDataT | None]:
    """carState update loop, driven by can"""

    can_strs = messaging.drain_sock_raw(self.can_sock, wait_for_one=True)
    can_list = can_capnp_to_list(can_strs)

    # Update carState from CAN
    CS = self.CI.update(can_list)

    # Update radar tracks from CAN
    RD: structs.RadarDataT | None = self.RI.update(can_list)

    self.sm.update(0)

    can_rcv_valid = len(can_strs) > 0
    self.pilot_state_valid = bool(can_rcv_valid and CS.canValid)
    if can_rcv_valid:
      self.pilot_state_ns = can_list[-1][0]
    if self.tracking_trial is not None and can_rcv_valid:
      self.tracking_state_ns = can_list[-1][0]


    # Check for CAN timeout
    if not can_rcv_valid:
      self.can_rcv_cum_timeout_counter += 1

    if can_rcv_valid and REPLAY:
      self.can_log_mono_time = can_list[0][0]

    self.v_cruise_helper.update_v_cruise(CS, self.sm['carControl'].enabled, self.is_metric)
    if self.sm['carControl'].enabled and not self.CC_prev.enabled:
      # Use CarState w/ buttons from the step selfdrived enables on
      self.v_cruise_helper.initialize_v_cruise(self.CS_prev, self.initial_cruise_speed)

    # TODO: mirror the carState.cruiseState struct?
    CS.vCruise = float(self.v_cruise_helper.v_cruise_kph)
    CS.vCruiseCluster = float(self.v_cruise_helper.v_cruise_cluster_kph)

    return CS, RD

  def state_publish(self, CS: car.CarState, RD: structs.RadarDataT | None):
    """carState and carParams publish loop"""

    # carParams - logged every 50 seconds (> 1 per segment)
    if self.sm.frame % int(50. / DT_CTRL) == 0:
      cp_send = messaging.new_message('carParams')
      cp_send.valid = True
      cp_send.carParams = self.CP
      self.pm.send('carParams', cp_send)

    # publish new carOutput
    co_send = messaging.new_message('carOutput')
    co_send.valid = self.sm.all_checks(['carControl'])
    co_send.carOutput.actuatorsOutput = self.last_actuators_output
    self.pm.send('carOutput', co_send)

    # kick off controlsd step while we actuate the latest carControl packet
    cs_send = messaging.new_message('carState')
    cs_send.valid = CS.canValid
    cs_send.carState = CS
    cs_send.carState.canErrorCounter = self.can_rcv_cum_timeout_counter
    cs_send.carState.cumLagMs = -self.rk.remaining * 1000.
    self.pm.send('carState', cs_send)

    if RD is not None:
      tracks_msg = messaging.new_message('radarTracks')
      # only CAN errors are invalid like carState, selfdrived handles the radar's own errors
      tracks_msg.valid = not RD.errors.canError
      tracks_msg.radarTracks = RD
      self.pm.send('radarTracks', tracks_msg)

  def controls_update(self, CS: car.CarState, CC: car.CarControl):
    """control update loop, driven by carControl"""

    if not self.initialized_prev:
      # Initialize CarInterface, once controls are ready
      # TODO: this can make us miss at least a few cycles when doing an ECU knockout
      self.CI.init(self.CP, *self.can_callbacks)
      # signal pandad to switch to car safety mode
      self.params.put_bool("ControlsReady", True)

    if self.sm.all_alive(['carControl']):
      # send car controls over can
      now_nanos = self.can_log_mono_time if REPLAY else int(time.monotonic() * 1e9)
      if self.longitudinal_coordination_enabled and self.coordination_pose_refresher is not None:
        CC = self.coordination_pose_refresher.refresh(CC, self.coordination_pose_sm, now_nanos, speed=CS.vEgo)
        now_nanos = self.coordination_pose_refresher.apply_time_ns
      if self.tracking_trial is not None:
        from openpilot.selfdrive.car.tracking_context import feed_tracking_context
        feed_tracking_context(self.tracking_trial, now_ns=now_nanos,
                              state_ns=self.tracking_state_ns,
                              control_ns=self.sm.logMonoTime['carControl'],
                              control_valid=self.sm.valid['carControl'],
                              model_ns=self.sm.logMonoTime['modelV2'],
                              model_valid=self.sm.valid['modelV2'],
                              model=self.sm['modelV2'], state=CS)
      if self.tracking_trial is not None and hasattr(self.tracking_trial, "set_calibration"):
        from openpilot.selfdrive.car.calibration_context import feed_calibration_context
        feed_calibration_context(self.tracking_trial, CC, now_ns=now_nanos,
                                 control_ns=self.sm.logMonoTime['carControl'],
                                 control_valid=self.sm.valid['carControl'])
      if self.tracking_trial is not None and hasattr(self.tracking_trial, "set_motion"):
        from openpilot.selfdrive.car.motion_context import feed_motion_context
        feed_motion_context(self.tracking_trial, getattr(self, "tracking_motion", None), self.sm,
                            now_ns=now_nanos, state_valid=CS.canValid, replay=REPLAY)
      if self.longitudinal_coordination_enabled:
        from openpilot.selfdrive.car.longitudinal_context import feed_controller_context, speed_sample_ns
        feed_controller_context(self.CI.CC, control_valid=CS.canValid and self.sm.all_checks(['carControl']),
                                state_ns=self.pilot_state_ns, state_valid=self.pilot_state_valid,
                                speed_ns=speed_sample_ns(self.CI.can_parsers['pt']))
      if getattr(self, 'prediction_pilot', None) is not None:
        self.prediction_pilot.feed(state_ns=self.pilot_state_ns, state_valid=self.pilot_state_valid)
      if getattr(self, "vision_curve", None) is not None:
        parser = self.CI.can_parsers["pt"]
        self.CI.CC.vision_curve_button = self.vision_curve.update(now_nanos, self.sm, parser, CS, CC, self.is_metric)
      self.last_actuators_output, can_sends = self.CI.apply(CC, now_nanos)
      self.pm.send('sendcan', can_list_to_can_capnp(can_sends, msgtype='sendcan', valid=CS.canValid))

      self.CC_prev = CC

  def step(self):
    CS, RD = self.state_update()

    self.state_publish(CS, RD)

    initialized = (not any(e.name == EventName.selfdriveInitializing for e in self.sm['onroadEvents']) and
                   self.sm.seen['onroadEvents'])
    if not self.CP.passive and initialized:
      self.controls_update(CS, self.sm['carControl'])

    self.initialized_prev = initialized
    self.CS_prev = CS

  def params_thread(self, evt):
    while not evt.is_set():
      self.is_metric = self.params.get_bool("IsMetric")
      self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)
      time.sleep(0.1)

  def card_thread(self):
    e = threading.Event()
    t = threading.Thread(target=self.params_thread, args=(e, ))
    try:
      t.start()
      while True:
        self.step()
        self.rk.monitor_time()
    finally:
      e.set()
      t.join()
      if self.prediction_pilot is not None:
        self.prediction_pilot.worker.stop.set()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  car = Car()
  car.card_thread()


if __name__ == "__main__":
  main()
