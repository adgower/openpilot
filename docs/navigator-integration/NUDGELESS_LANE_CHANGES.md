# Turn-signal lane changes on the Navigator

## Using the Comma 4 switch

**Settings → Driving → Nudgeless lane changes** is a single switch, off by default and editable while parked. With the switch off, the existing steering-nudge behavior applies. With it on, the driver checks the adjacent lane and signals. Active lateral assistance may request one lane change after the signal and destination-side checks have been continuously eligible for 0.5 seconds. The existing 20 mph lane-change minimum applies. The driver remains responsible for selecting a safe gap.

A light tap of the turn-signal stalk works while Ford's blink cycle is active. On the Comma 4, “Right Signal Received” or “Left Signal Received” confirms that the tap reached the lane-change helper. “Checking Conditions” means the request is pending. If the camera cannot confirm the adjacent lane, “If Clear, Nudge Right” or “If Clear, Nudge Left” appears immediately. Check the gap yourself. If it is safe and you still intend to change lanes, a steering nudge toward that lane can confirm the same request while the signal is still blinking. Once the signal ends, the request expires.

A brief driver-monitor interruption keeps the same heading. If attention remains unconfirmed for half a second of fresh model reports, the second line changes to “Look Ahead When Ready.” Blind-spot warnings and “Cancel and Signal Again” appear immediately.

If you tap the same signal again while a lane change is finishing, the Comma can show “Steer Right” or “Steer Left” once the first maneuver ends. While the second signal is still blinking, check the gap, ease off any previous steering pressure, then nudge toward the lane to confirm. Letting that signal expire ends the request.

Use the normal model lane-change request and steering controller. Keep OEM ACC, Vision Curve Speed, Panda steering limits, driver monitoring, and the 1.20/0.97 tune. A brake press, disengagement, opposing steering input, hazards or a direction change cancels a pending automatic start. A held signal cannot start a second automatic change. Once the maneuver starts, the existing lane-change controller handles it and the driver retains steering control.

## Blind-spot and road-edge checks

For the intended side, require a recent physical Ford camera-bus status message, the blind-spot system enabled, a healthy sensor, and clear detection and warning-lamp fields. An old message, a sensor fault, or a startup default cannot authorize a lane change. Check for an available adjacent lane and inhibit an automatic request at a road edge. A vehicle outside the sensors’ coverage can still be present.

If a blind-spot warning appears while the signal is on, cancel the signal, check the lane, and signal again when you choose a new gap. Clearing the warning alone cannot start the maneuver. A sensor fault or a blind-spot report older than 450 ms also cancels the pending request. The automatic start requires recent vehicle, camera and attentive driver-monitoring data. The switch takes effect the next drive.

The camera check looks for both markings of the adjacent lane and sufficient distance to the road edge at roughly 5, 15 and 25 metres ahead. Uncertain markings reset the half-second timer. A same-direction steering nudge still uses the standard lane-change request when the vehicle and blind-spot checks permit it.

On the Comma 4, a bright right-hand line can mark the edge of your current lane. The nudge prompt means the camera still needs evidence of one or both adjacent lane boundaries, the lane's width, or its distance from the road edge. A paved shoulder can have an equally bright divider. Complete your mirror and shoulder check normally. The automatic request also waits for the driver monitor to confirm attention.

## Baseline follow-up from the first enabled drive

The first enabled drive ran `ed33a391a` and used “Waiting for Clear Lane” for several different conditions. Baseline `b99a64fde` shows “Checking Driver Attention” when the monitor cannot confirm attention, “Left Lane Unconfirmed” or “Right Lane Unconfirmed” when the camera cannot establish the adjacent lane, and “Lane Change Pending” during the normal delay. A Ford blind-spot warning keeps its own alert.

When a marked adjacent lane has been visible on every road-camera frame since signaling, the model can use a newly arrived driver-monitor report at its next input. The road camera and driver monitor must each have supplied at least half a second of evidence. Frame numbers distinguish consecutive observations from skipped updates. The input also checks the signal, driver intervention, engagement and current Ford clearance. When the lane marking first becomes clear later in the signal, the existing half-second wait starts from that observation.

The enabled drive contained eleven signals above the speed threshold with lateral assistance active. The recording showed three automatic requests and two more starts following a steering nudge. Replaying `b99a64fde` delivered four automatic requests. The extra request was a 61 mph right change where the driver monitor observed 500.043 ms of attention and the model callbacks counted 499.872 ms. A separate signal beside a painted gore ended before a request reached the model. Across five saved routes and two estimates of the model input time, disabling the feature reproduced the stock reference on all 107,206 frames.

## Mirror-check timing under evaluation

The local prototype addresses the wait after a brief interruption that the monitor attributes solely to head pose. Pose includes head pitch and yaw, so a recording alone cannot identify a mirror check. The screen prompts distinguish attention (“Look Ahead When Ready”) from uncertain lane geometry (“If Clear, Nudge Right” or “If Clear, Nudge Left”).

For an earlier automatic request, the prototype requires continuously confirmed adjacent-lane geometry for at least 0.5 seconds and current Ford blind-spot clearance. After the bounded pose interruption it requires at least 0.35 seconds of consecutive attentive camera reports, including a fresh report at the model input. Missing frames, a missing face, or eye, phone or sleep distraction disqualify this earlier request. A driver can take as long as needed to check the gap.

## Evidence and checks

Across 46 saved segments from three Navigator routes, the camera bus contained 13,694 left and 13,722 right blind-spot reports. The normal interval was about 200 ms, the 99th percentile was 209 ms, and the longest observed gap was 401 ms. In 109 reports the detector read clear while the warning lamp was on or flashing. Another 36 had a clear detector during the lamp check. The recorded traffic exercised both left and right warnings. Faulted and disabled sensors need separate test cases.

On the same 46 segments, the default-off replay reproduced all 53,345 recorded model-frame lane-change states and directions, including nine starts. The enabled replay retained seven driver-confirmed starts. One of the other two had a right-side blind-spot warning. In the other, driver monitoring flagged distraction during each nudge and the adjacent lane marking later became uncertain. None of these nine recordings demonstrated an earlier automatic start under all the checks. The half-second start in both directions is covered by controlled tests.

In a second replay, masking only the historical same-direction steering nudge produced two timed requests. Each passed the final check immediately before model input. Both occurred after the historical maneuver had already started. That exercises signal delivery using recorded inputs; it does not measure how the vehicle responds to an automatic start.

Tests cover a persistent signal, braking, opposing steering, hazards, missing sensors, and a warning that clears between two model frames. A side that reported a warning after the last signal-off sample requires a fresh signal even if it looks clear by the first signal-on sample. The model checks for newer warnings or driver intervention again before receiving the first timed request. Parked verification checks the native Navigator fingerprint, Chestnut, CAN health, OEM ACC, saved steering calibration and switch state. Timing and steering feel require a supervised drive.

BluePilot 7 and sunnypilot insert the timed request into the existing pre-lane-change state. BluePilot 7 counts elapsed model cycles and checks the brake, signal and blind spot. Its 0.5-second option and the optional wait after a blind-spot warning are separate settings. The Navigator also needs positive evidence of an adjacent lane and driver attention for a timed start. Current sunnypilot also offers a road-edge check. [BluePilot 7 controller](https://github.com/BluePilotDev/bluepilot/blob/e1d051d7ba270261b4455068bd68f1a58db15a4a/sunnypilot/selfdrive/controls/lib/auto_lane_change.py#L68-L112) · [sunnypilot controller](https://github.com/sunnypilot/sunnypilot/blob/6b3ac127624cabc9e78e51145267a2a3c9cf02f7/openpilot/sunnypilot/selfdrive/controls/lib/auto_lane_change.py#L70-L129) · [On-device settings](https://github.com/sunnypilot/sunnypilot/blob/6b3ac127624cabc9e78e51145267a2a3c9cf02f7/openpilot/selfdrive/ui/sunnypilot/layouts/settings/steering_sub_layouts/lane_change_settings.py#L29-L90)
