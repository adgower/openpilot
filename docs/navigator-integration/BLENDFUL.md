# Blendful for Navigator

On a comma 4 with an exact CAN-FD Navigator firmware match, open **Settings → Driving → Blendful** while parked with ignition off. The switch defaults off. Changing it takes effect on the next drive. It works with either Ford ACC or Alpha longitudinal and does not change the saved cruise selection. To return to the original steering behavior, turn the switch off before the next drive.

This is an experimental steering option. Two visible lines can still be misleading, and a model can intentionally plan away from the lane center. The driver remains responsible for steering.

## What the switch changes

The [sunnypilot policy](https://github.com/sunnypilot/sunnypilot/blob/487063e6378c177ac9e432adbd02cd3f1d15f586/openpilot/sunnypilot/modeld_v2/blendful.py) and [BluePilot 8.0 development policy](https://github.com/BluePilotDev/bluepilot/blob/94beb0aad3ef02271e245c13b6d0941870c208d9/openpilot/sunnypilot/modeld_v2/blendful.py) were identical at the reviewed revisions. They weight the lane lines by confidence and uncertainty, learn lane width and offset, and blend a curvature correction before smoothing the model action.

This fork implements the idea independently. The [Navigator helper](../../openpilot/selfdrive/controls/lib/navigator_blendful.py) compares the model path with both lane lines at three distances along the plan, about 0.8 to 1.4 seconds ahead. It requires a persistent offset and limits the centering term to 0.03 m/s² of lateral acceleration. On near-straights it can also soften repeated alternating corrections by up to 18%, capped at another 0.03 m/s². This second term can only oppose the current request. The combined limit is 0.06 m/s². These are experimental bounds.

- [modeld](../../openpilot/selfdrive/modeld/modeld.py) checks attention, calibration, control freshness, steering saturation, lane-change state and camera continuity. The lane width must be between 2.8 and 4.4 m with both line probabilities at least 0.75. The policy rejects abrupt lane movement and uncertain geometry. It needs 0.3 seconds of consistent evidence. It tapers out as the bend grows, reaching zero at 0.85 m/s² of model or estimated road demand.
- The original model action remains available to the planner, the next model cycle and monitoring. The separate logged field `modelV2.meta.navigatorBlendfulAccel` is a proposed lateral adjustment in m/s². Zero can mean disabled, ineligible or no correction needed.
- [controlsd](../../openpilot/selfdrive/controls/controlsd.py) rechecks freshness and driver input before the existing curvature limits. Steering input, braking, signaling, lane changes, inactive lateral control, a maneuver test or stale inputs suppress the adjustment. A fresh frame must qualify again after an interruption. The applied request is visible in `carControl.actuators.curvature`.
- [Vision Curve Speed](../../openpilot/selfdrive/car/vision_curve_context.py) retains the greater of the original and controller steering demands in its bend-exit load check when a suggestion is present. A smaller steering request alone cannot create extra room for that SET+ decision.

## What has been verified

Host tests cover [geometry, timing and overrides](../../openpilot/selfdrive/controls/tests/test_navigator_blendful.py), [toggle persistence and availability](../../openpilot/selfdrive/ui/tests/test_mici_navigator_toggles.py) and [cruise load checks](../../openpilot/selfdrive/car/tests/test_vision_curve_confirmed_load.py). The host build includes the new parameter and schema. Rebuild both before using this source.

In a selected 19-second recording near 84 mph, the recurring component in the steering request fell 7.0% in replay. The corresponding packed Ford angle component fell 6.8%. A separate 74 mph case stayed unchanged because the estimated lane was too narrow. Across 33 other windows on nine routes, requested oscillation decreased in 20, increased in 11 and barely changed in two. The median reduction was about 0.1%. Twelve bend and steering-limit windows retained their original steering requests.

Host safety replay started at the logged transition into Ford mode. The baseline matched all 580 recorded steering packets in the two main windows. The pinned Ford safety hooks accepted both sets of 580 packets with valid inputs. This check covered only the two examples and ran without vehicle hardware.

The reconstruction reused recorded camera predictions, feedback and driver input. It cannot show where the vehicle would have gone, whether it would have been smoother or how a different camera view would change subsequent requests. Before enabling on hardware, check the paired ARM build, timing, Panda acceptance, driver override and the powered stationary configuration. Assess actual lane position, steering reversals, driver input and bend tracking on independent recordings. Keep the original tune if benefits fail to repeat.
