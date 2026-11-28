# Turn-signal lane changes on the Navigator

## Proposed on-device behavior

**Settings → Driving → Nudgeless lane changes** is a single switch, off by default and editable while parked. With the switch off, the existing steering-nudge behavior applies. With it on, the driver checks the adjacent lane and signals. Active lateral assistance may request one lane change after the signal and destination-side checks have been continuously eligible for 0.5 seconds. The existing 20 mph lane-change minimum applies. The driver remains responsible for selecting a safe gap.

Use the normal model lane-change request and steering controller. Keep OEM ACC, Vision Curve Speed, Panda steering limits, driver monitoring, and the 1.20/0.97 tune. A brake press, disengagement, opposing steering input, hazards or a direction change cancels a pending automatic start. A held signal cannot start a second automatic change. Once the maneuver starts, the existing lane-change controller handles it and the driver retains steering control.

## Blind-spot and road-edge checks

For the intended side, require a recent physical Ford camera-bus status message, the blind-spot system enabled, a healthy sensor, and clear detection and warning-lamp fields. An old message, a sensor fault, or a startup default cannot authorize a lane change. Check for an available adjacent lane and inhibit an automatic request at a road edge. A vehicle outside the sensors’ coverage can still be present.

Two behaviors are possible when a vehicle occupies the blind spot during the delay. Requiring the driver to cancel and signal again gives the driver control of when to start after the car passes. Waiting for another continuous 0.5 seconds of clear reports allows the maneuver to begin on the same signal after a gap appears. The proposed default is to require a fresh signal. This is the remaining driver-facing choice.

## Evidence and checks

Across 46 saved segments from three Navigator routes, the camera bus contained 13,694 left and 13,722 right blind-spot reports. The normal interval was about 200 ms, the 99th percentile was 209 ms, and the longest observed gap was 401 ms. In 109 reports the detector read clear while the warning lamp was on or flashing. Another 36 had a clear detector during the lamp check. The recorded traffic exercised both left and right warnings. Faulted and disabled sensors need separate test cases.

Replay both directions, a persistent signal, warning transitions, sensor loss, braking, steering override, hazards and loss of lane evidence. Compare the default-off replay with the installed baseline. Check that the switch persists and can be operated from the Comma screen, then verify the native Navigator fingerprint, Chestnut, CAN health, OEM ACC and steering calibration in Park. A parked run verifies plumbing and settings. A supervised drive is needed to evaluate timing and steering feel.

BluePilot 7 and sunnypilot insert the timed request into the existing pre-lane-change state. BluePilot’s 0.5-second option and the optional wait after a blind-spot warning are separate settings. Current sunnypilot also offers a road-edge check. [BluePilot 7 controller](https://github.com/BluePilotDev/bluepilot/blob/773f7f1dc27cd10d622576a5074de4fefe60da73/sunnypilot/selfdrive/controls/lib/auto_lane_change.py#L68-L112) · [sunnypilot controller](https://github.com/sunnypilot/sunnypilot/blob/6b3ac127624cabc9e78e51145267a2a3c9cf02f7/openpilot/sunnypilot/selfdrive/controls/lib/auto_lane_change.py#L70-L129) · [On-device settings](https://github.com/sunnypilot/sunnypilot/blob/6b3ac127624cabc9e78e51145267a2a3c9cf02f7/openpilot/selfdrive/ui/sunnypilot/layouts/settings/steering_sub_layouts/lane_change_settings.py#L29-L90)
