### Navigator baseline, December 28

The baseline incorporates [openpilot master 8acf04083](https://github.com/commaai/openpilot/commit/8acf04083f23506c550aec6d19a8725c7c90a737) and retains [Navigator opendbc 762e13e5e](https://github.com/adgower/opendbc/commit/762e13e5e6dee29e0eb3bf40cbb9b03687676122). The 1.20/0.97 steering settings, Panda limits and choice of cruise controller are unchanged.

**Settings → Driving → Blendful** adds an optional lane-centering trial on comma 4. It defaults off. With ignition off, change the switch for the next drive. [How it works, when it pauses and what replay showed](BLENDFUL.md).

### Choosing cruise control on a comma 4

Park with the ignition off and wait for the home screen. Use **Settings → Developer → Alpha longitudinal** to choose who controls gas and braking on the next drive.

The two cruise switches are under **Settings → Driving**. Read the existing Alpha warning before accepting. Enabling Alpha may disable automatic emergency braking.

| Alpha longitudinal | Vision curve speed | Alpha smoothing | What to expect |
| --- | --- | --- | --- |
| Off | On | Paused | Ford ACC controls gas and braking. Vision Curve Speed can adjust the cruise set speed with SET− and SET+ in mph. |
| Off | Off | Paused | Ford ACC controls gas and braking without automatic curve speed adjustments. |
| On | Paused | Off | The existing Navigator Alpha controller handles gas and braking. |
| On | Paused | On | Experimental gentler throttle increases while following a steady lead at highway speeds. |

To return to Ford ACC, switch Alpha off. Vision Curve Speed and Alpha smoothing each remember their last selection. Neither changes steering settings. A release build or an unrecognized vehicle can clear the Alpha selection, so check it again after updates or a failed vehicle match.

### Alpha smoothing experiment

The switch defaults off. On the native Navigator development build, the experiment starts looking for a steady lead above 50 mph and drops out below 45 mph. It requires at least 0.2 seconds of fresh, consistent observations. A closing lead, driver override, or loss of valid tracking stops new smoothing. The normal throttle rise limit still applies as the command catches up.

Following the [BluePilot highway approach](https://github.com/ford-op/opendbc/blob/26727d5451954bb9ee9a055334d4b115aad99b99/opendbc/sunnypilot/car/ford/bluepilot/longitudinal_ext.py#L53-L111), this version eases the final part of small positive propulsion increases. It can lower a request by up to 0.02 m/s². It retains the Navigator's braking, precharge and measured brake-release logic. The controller reports actual gas and separately tracks the original ramp for the integral calculation. This experiment has only been evaluated in local replay. A smoother ride remains unverified.

### Navigator baseline, December 7

**Settings → Device → firmware report** on comma 4 shows the Ford steering module's strategy (F188), data file (F10A), calibration (F124) and your dongle ID after the car has been recognized. While parked on Wi-Fi, review the preview and tap **send to BluePilot** to contribute to their firmware coverage check. The submission includes the first 12 VIN characters, dongle ID, vehicle fingerprint, module part numbers, and software build. After it is accepted, BluePilot asks contributors to post their dongle ID in Discord’s **#tuning-database**. The report sends no drive recordings and does not apply a steering tune. [BluePilot’s reporting instructions](https://github.com/BluePilotDev/bluepilot/issues/362)

The baseline includes openpilot master `56cead858`, uses OEM ACC and retains the 1.20/0.97 steering settings. It also records which adjacent-lane geometry checks interrupt a signaled lane change and reduces repeated small steering commands on qualifying highway straights. Replay showed fewer reversals in two 72 mph windows. The specific 84 mph oscillation and Friday’s three unconfirmed left taps remain open.

### Navigator baseline, November 28

The Navigator baseline includes Ford wheel-target steering with the 1.20/0.97 tune, the camera heartbeat fix, OEM ACC and Vision Curve Speed. It incorporates upstream master `783741475`. **Settings → Driving → Nudgeless lane changes** adds optional half-second turn-signal lane changes with Ford blind-spot monitoring on the Comma 4. The switch defaults off. [Operating instructions and validation](NUDGELESS_LANE_CHANGES.md)

[Current body-confirmed high-speed integration and validation](HIGH_SPEED_20261018.md).

[Current atomic calibration / roll-mapping integration and validation](ROLL_MAPPING_20261017.md).

[Current bounded wait/catch-up revision and limits](WAIT_CATCHUP_20261015.md). The baseline snapshot and historical validation below describe earlier integration stages.

# Navigator master integration

This personal fork ports the installed Navigator steering trial onto public openpilot master snapshot `6eb63e045469a582f4c7b406705543e891113606` and its mass-normalized opendbc base `b3bd79a659dae961af169a3baac723961f720133`. The local branch is `codex/navigator-master-integration` in both repositories. It has not been published or installed on the Comma.

## Preserved behavior

- Deliberately forced `FORD_EXPEDITION_MK4` identity for this Navigator; this is not native Navigator recognition or an upstream Expedition correction.
- Navigator SWB wheelbase 3.1115 m and steering ratio 19.6; equivalent normalized vehicle dynamics replace the obsolete mass fields.
- Ford angle control, engagement ordering and owner **1.20/0.97** high-curvature factors.
- Optional paired pinion feedback, with fixed Python/Panda geometry and invalid/missing/stale signal protection.
- Optional low-speed trial: gentle ×1.15 and tight ×1.05, broad smooth curvature blend and 30–45 mph fade. Existing steering bounds and driver override remain unchanged.
- Offroad-only controls in standard and Comma 4 MICI settings; both custom parameters default off in new storage. Existing preferences must be deliberately restored during a later installation.

The internal CarParams option bits moved to avoid upstream `HAS_BSM=2`: pinion is 4, low-speed trial is 8. These are not portable saved settings; startup regenerates them from the persistent preferences. Panda pinion safety parameter remains 8, combined with CANFD as 10.

## Upstream changes retained

AGNOS 19.9, current model/Chestnut requirements and automatic Ford checksum generation remain at the pinned master versions. The old AGNOS 19.7 pin, prebuilt marker, staging symlink and any device-only build hacks were not copied. The child pinion guard uses normalized stiffness fields; its Panda model retains the equivalent fixed formula. Angle metadata conversions were made MISRA compliant with exhaustive signed-value equivalence verification.

## Verification and limits

The full child suite passes: **3746 tests**, **1690 skips**, **24673 passing subtests**, including normal MISRA mutation checks. The build uses an unsanitized native debug safety library on macOS; no sanitizer result is claimed. Targeted parent UI/Params tests and all four real Params-to-Ford startup option combinations pass. Matching H7 firmware and native Params/messaging targets build locally.

The original local build and collection blockers are resolved. Both the full minimal and full development Mac builds pass, including real model compilation, Cabana and generated native solvers. The complete project-scoped parent suite (`pytest openpilot`) passes: **957 passed, 86 skipped, 1 expected failure and 343 passing subtests**. Test-only macOS portability fixes preserve the functional assertions; vehicle control code and the paired child revision are unchanged. See [Mac validation and reproduction](MAC_VALIDATION.md) and the new `validation-*` logs. Earlier failed logs remain historical evidence. This does not establish AGNOS or Chestnut runtime behavior.

Final 45-segment replay uses the real trial selector and compiled final safety hooks: **252406 controller updates, 10082330 received CAN frames, 148765 accepted TX and zero rejected TX**. Complete generated CAN streams are byte-identical to the previous trial on all three saved drives. The 12425 messages at or above 45 mph match the regular pinion baseline. With both options off, all three complete CAN stream hashes also match the preserved original baseline; its existing one-angle rejection remains unchanged. Each drive has one initial RX warmup invalid tick, and pre-configuration TX is excluded.

The latest drive's recorded relevant RX/all-TX replay has the same two angle and eight button rejections as before; it does not equate those counts to hardware blocked counters or simulate changed vehicle response. A fresh-context source review found no important actionable issues in the paired implementation. These checks do not reproduce full forwarding/hardware behavior or provide sanitizer coverage.

Publication, AGNOS target verification, installation and road evaluation remain separate steps. See `replay-summary.json`, the mode-specific JSON files and `provenance.json` for exact evidence.

## Reproducing the focused checks

Use a Python 3.12 environment with this project's build/test dependencies and initialize the pinned submodules. Put the paired child first on PYTHONPATH. The captured `verification-environment.txt` records the local verification packages; it is not a replacement for the project's supported lock/setup workflow.

On macOS the replay debug library can be built with `cc -shared -fPIC -DALLOW_DEBUG -Wall -Wextra -Werror -Wno-pointer-to-int-cast -std=gnu11 -O0 -g -I opendbc_repo opendbc_repo/opendbc/safety/tests/libsafety/safety.c -o docs/navigator-integration/safety-debug-macos.so`. This deliberately omits sanitizer instrumentation, whose loading was not supported in the earlier Mac test environment. It is not the Panda firmware binary.

Set `NAVIGATOR_RECORDINGS` to the private complete 45-segment dataset directory, then run `python docs/navigator-integration/full_replay.py low-speed-prototype` and `python docs/navigator-integration/full_replay.py default-off`. The harness requires the documented anonymous route/segment layout and writes JSON beside itself; recordings are not bundled or committed. For the H7 target run SCons in `panda` with `PYTHONPATH` pointing to this paired opendbc checkout and the ARM toolchain on PATH. Do not flash the built artifact as part of local verification.

## Settings and source provenance

The [device settings snapshot](DEVICE_SETTINGS_SNAPSHOT.md) records the earlier read-only inventory. Before any installation take a new private parameter/source backup; do not commit full device parameters, credentials or device identifiers. Temporary updates remain paused on the device; this branch does not automatically change that preference.

The custom opendbc commit is pinned as a gitlink and the submodule URL points to Alex's fork. A public clean clone cannot fetch unpublished child commits yet. Publish the reviewed child and parent branches together when authorized, verify both remote SHAs, and test cloning before planning device installation.

The longitudinal coordination candidate, MADS, automatic calibration and new smoothing changes are intentionally outside this baseline.

## Calibrated high-speed wheel-target/unwind

See [paired integration](WHEEL_TARGET_20261018.md) for the locally integrated policy and evidence boundaries. It uses the existing high-speed opt-in and keeps the old controller as an independent reference. Device installation and road evaluation are separate.

- [Bounded sustained tracking and independent-history unwind](SUSTAINED_UNWIND_20261019.md): local paired integration; validation and scope recorded with the companion evidence package.

- [Calibrated tracking, bounded mid-speed correction and resolution-aware rearm](CALIBRATED_MID_REARM_20261020.md): local paired integration; preserved prerequisites and native limits, with separate controller/build and road proof.

## Earlier bounded unwind onset — October20

See [paired onset integration](EARLIER_UNWIND_ONSET_20261020.md). Local source/build proof; no device activation or physical improvement claim.

Latest local upstream merge: [October 20 Autospeed/defaults and preservation notes](UPSTREAM_SYNC_20261020.md).

Latest bounded onset port: [earlier20–25mph correction and70–75mph onset](EARLY_LOW_HIGH_ONSET_20261022.md). Existing opt-ins/defaults and1.20/0.97 retained; no new device proof.

Latest upstream refresh: [October 22 AGNOS 20 source sync and deployment boundary](UPSTREAM_SYNC_20261022.md).

Latest local longitudinal integration: [bounded precharge entry and versioned feedback](PRECHARGE_20261026.md).

- [Low-speed ramp anti-windup local integration](LOW_SPEED_RAMP_20261026.md)

Latest local longitudinal port: [bounded command recovery and local-constraint anti-windup](COMMAND_RECOVERY_20261026.md), superseding the earlier uninstalled broad low-speed ramp guard. Highway pulsing remains unresolved.
