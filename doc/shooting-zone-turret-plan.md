# BIOBUZZ TeleOp turret tracking plan

## Current field test

Select **Turret Tracking Test** in the Driver Hub’s **Test** group. During INIT, Gamepad 1 X selects Red and Y selects Blue. D-pad Left chooses the low-Y fence start at `(60, 12, 90°)`, and Right chooses the high-Y start at `(84, 132, 270°)`. Place the robot at the displayed pose facing into the field, with the turret near its forward zero. Back saves forward zero when the turret is physically centered.

After Play, Gamepad 1 A selects Pinpoint only, B selects Pinpoint plus Limelight, and X turns tracking off. Drive with the normal sticks and hold RT for slow drive. D-pad Left and Right jog the turret, and Down centers it. The test starts with aiming off and uses the competition tracker. The readout shows the field pose, zone, chassis speeds, HIVE, and turret target and power. While Limelight is polling it also shows the requested pipeline and visible tag.

The tracker measures the robot’s Pinpoint pose in Pedro inches. Both alliances use the same two shooting strips, one and a half 24-inch tiles deep. In `HiveFieldMap.java`, change `FENCE_DEPTH_TILES` to adjust the depth of both strips. With `1.5` tiles, the rectangles are `{0, 0, 144, 36}` and `{0, 108, 144, 144}`. Edit `SHOOTING_ZONES` directly to give a strip different X limits or replace it with smaller rectangles. Each row is `{min X, min Y, max X, max Y}`. `ZONE_ENTRY_MARGIN_IN` requires the robot pose to be 2 inches inside before entering and retains aim until the actual boundary is crossed.

Outside a zone, the tracker projects the robot's field position 0.4 seconds ahead using Pinpoint velocity. If the projection reaches a zone with its entry margin, Pinpoint pre-aims at that zone's HIVE using the current robot pose. This shows as `PINPOINT APPROACH AIM`. Pre-aim stops when the projected path misses the zone, and Limelight starts polling after the robot enters it. Change `APPROACH_LOOKAHEAD_SEC` in `HiveFieldMap.java` to tune the lead time.

| Motion condition | Current limits |
| --- | --- |
| Pinpoint pre-aim inside a shooting zone | Any chassis speed or turn rate, within turret travel limits |
| Begin settling for Limelight fine aim | At or below 3 in/s and 8°/s for the start of a 250 ms settling interval |
| Leave the near-stop state | Above 5 in/s or 12°/s |

Pinpoint pre-aim can use up to 45% motor power, with a power ramp of 2.0 per second. Limelight fine aim uses a separate 18% cap and a 1.25-per-second ramp.

## Archived prototype

The earlier prototype is saved locally on `codex/shooting-zone-turret-tracker` at `a45be5f`. Its feeder and acquisition design is recorded below.

## Design

Use Pinpoint for the robot’s position, heading, and motion. Use the turret’s absolute encoder and saved forward zero to control the turret angle. The turret-mounted Limelight polls the selected pipeline in parallel and corrects the aim once both the chassis and turret are steady.

Start with two candidate fence rows in Pedro coordinates. Both alliances can use either row. `SHOOTING_ZONES` defines rectangles in inches as `{min X, min Y, max X, max Y}`. The prototype uses `{0, 0, 144, 24}` and `{0, 120, 144, 144}`, with a 2-inch entry margin. Verify the fence orientation against the physical field and shrink or split the rectangles around repeatable shooting locations.

| Condition | Prototype behavior |
| --- | --- |
| Outside a shooting zone, Pinpoint unavailable, or chassis moving fast | Hold turret power at zero. The initial pre-aim ceilings are 18 in/s of translation and 45°/s of rotation. |
| Inside the zone and approaching slowly | Pre-aim at the selected hive with Pinpoint and the absolute encoder. Limelight polls in parallel. |
| Chassis comes to a stop before pre-aim finishes | Keep one Pinpoint bearing for that stop. Finish within 4° or stop after 1.25 s. If the tag still isn’t visible, hold the turret and feeder. |
| Chassis settles and a fresh tag is visible | Use fine vision aim after 250 ms below the near-stop thresholds of 3 in/s and 8°/s. Accept only fresh frames from the selected pipeline and alliance. Apply a bounded correction from a frame captured while the turret was steady. |
| Driver holds Gamepad 2 Right Bumper | Feed after aim has met the tolerance for 100 ms across fresh frames and the flywheel is within 70 ticks/s of its target. Loss of readiness pauses feeding. |

The prototype caps coarse and fine motor power at 0.30 and 0.18, respectively, and ramps normal power changes. The driver selects the CELL pipeline. An alliance tag alone cannot confirm that the CELL is upward-facing, so verify the pipeline, tag cluster, and scoring aim for both tipped states. [BIOBUZZ manual, HIVE geometry and AprilTag locations](https://ftc-resources.firstinspires.org/ftc/game/cm-html#_Toc244797800) · [Rule G417](https://ftc-resources.firstinspires.org/ftc/game/cm-html#G417)

## First field session

1. Verify Pinpoint pose at known tile centers, confirm turret zero and direction, and exercise the cable-safe travel limits.
2. Calibrate each fence approach for the relevant upward-facing CELL. Record the tested pose, CELL and pipeline, flywheel speed, aim offset, and makes out of ten. Use the same distance reference when recording and applying the calibration. With a fixed shooter angle, validate each usable patch on its own.
3. Test a HIVE tip with Shoot held. Confirm feeding pauses, then repeat from a tile that can score on the newly raised CELL and one that requires the driver to move.
4. Test a hard stop with the turret off-angle, a covered tag, a pipeline change, and a slow pass along the zone boundary. Watch chassis speed, pipeline and tag, frame age, turret target and power, and feed permission. Measure time from stopping to aim ready and tune the timeout and power limits from the results.

## Follow-ups after testing

- If the tag consistently lands just outside the camera view, calibrate the hive coordinates and camera offset first. Consider a single slow, bounded sweep only if those corrections leave a repeatable acquisition gap.
- Prevent repeated acquisition near the speed boundary by requiring meaningful chassis movement or a fresh driver request to retry. Verify encoder-jump handling and feeder speed hysteresis before competition use.
- Add explicit upward-facing CELL confirmation before relying on automatic feed through a HIVE tip. Keep the feeder paused while the CELL state is uncertain.
