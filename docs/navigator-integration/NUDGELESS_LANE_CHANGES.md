# Turn-signal lane changes on the Navigator

## Using the Comma 4 switch

**Settings → Driving → Nudgeless lane changes** is a single switch, off by default and editable while parked. With the switch off, the existing steering-nudge behavior applies. With it on, the driver checks the adjacent lane and signals. Active lateral assistance may request one lane change after the signal and destination-side checks have been continuously eligible for 0.5 seconds. The existing 20 mph lane-change minimum applies. The driver remains responsible for selecting a safe gap.

Use the normal model lane-change request and steering controller. Keep OEM ACC, Vision Curve Speed, Panda steering limits, driver monitoring, and the 1.20/0.97 tune. A brake press, disengagement, opposing steering input, hazards or a direction change cancels a pending automatic start. A held signal cannot start a second automatic change. Once the maneuver starts, the existing lane-change controller handles it and the driver retains steering control.

## Blind-spot and road-edge checks

For the intended side, require a recent physical Ford camera-bus status message, the blind-spot system enabled, a healthy sensor, and clear detection and warning-lamp fields. An old message, a sensor fault, or a startup default cannot authorize a lane change. Check for an available adjacent lane and inhibit an automatic request at a road edge. A vehicle outside the sensors’ coverage can still be present.

If a blind-spot warning appears while the signal is on, cancel the signal, check the lane, and signal again when you choose a new gap. Clearing the warning alone cannot start the maneuver. A sensor fault or a blind-spot report older than 450 ms also cancels the pending request. The automatic start requires recent vehicle, camera and attentive driver-monitoring data. The switch takes effect the next drive.

The camera check looks for both markings of the adjacent lane and sufficient distance to the road edge at roughly 5, 15 and 25 metres ahead. Uncertain markings reset the half-second timer. A same-direction steering nudge still uses the standard lane-change request when the vehicle and blind-spot checks permit it.

## Evidence and checks

Across 46 saved segments from three Navigator routes, the camera bus contained 13,694 left and 13,722 right blind-spot reports. The normal interval was about 200 ms, the 99th percentile was 209 ms, and the longest observed gap was 401 ms. In 109 reports the detector read clear while the warning lamp was on or flashing. Another 36 had a clear detector during the lamp check. The recorded traffic exercised both left and right warnings. Faulted and disabled sensors need separate test cases.

On the same 46 segments, the default-off replay reproduced all 53,345 recorded model-frame lane-change states and directions, including nine starts. The enabled replay retained seven driver-confirmed starts. One of the other two had a right-side blind-spot warning. In the other, driver monitoring flagged distraction during each nudge and the adjacent lane marking later became uncertain. None of these nine recordings demonstrated an earlier automatic start under all the checks. The half-second start in both directions is covered by controlled tests.

In a second replay, masking only the historical same-direction steering nudge produced two timed requests. Each passed the final check immediately before model input. Both occurred after the historical maneuver had already started. That exercises signal delivery using recorded inputs; it does not measure how the vehicle responds to an automatic start.

Tests cover a persistent signal, braking, opposing steering, hazards, missing sensors, and a warning that clears between two model frames. A side that reported a warning after the last signal-off sample requires a fresh signal even if it looks clear by the first signal-on sample. The model checks for newer warnings or driver intervention again before receiving the first timed request. Parked verification checks the native Navigator fingerprint, Chestnut, CAN health, OEM ACC, saved steering calibration and switch state. Timing and steering feel require a supervised drive.

BluePilot 7 and sunnypilot insert the timed request into the existing pre-lane-change state. BluePilot’s 0.5-second option and the optional wait after a blind-spot warning are separate settings. Current sunnypilot also offers a road-edge check. [BluePilot 7 controller](https://github.com/BluePilotDev/bluepilot/blob/773f7f1dc27cd10d622576a5074de4fefe60da73/sunnypilot/selfdrive/controls/lib/auto_lane_change.py#L68-L112) · [sunnypilot controller](https://github.com/sunnypilot/sunnypilot/blob/6b3ac127624cabc9e78e51145267a2a3c9cf02f7/openpilot/sunnypilot/selfdrive/controls/lib/auto_lane_change.py#L70-L129) · [On-device settings](https://github.com/sunnypilot/sunnypilot/blob/6b3ac127624cabc9e78e51145267a2a3c9cf02f7/openpilot/selfdrive/ui/sunnypilot/layouts/settings/steering_sub_layouts/lane_change_settings.py#L29-L90)
