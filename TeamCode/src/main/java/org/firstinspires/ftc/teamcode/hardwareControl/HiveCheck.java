package org.firstinspires.ftc.teamcode.hardwareControl;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

/**
 * Autonomous: during Init, the Limelight reads the HIVE AprilTags (IDs 30-45) and the
 * screen shows LIFTED or LOWERED. The answer is locked in when you press Start.
 * Keep the robot still during Init and point the camera at one cell.
 *
 * Height method: tag range from the 3D pose, plus the tag's raw (no-crosshair) tx/ty angles
 * and the camera mount, like other BIOBUZZ teams do. Estimated HIVE tag heights from the
 * manual's drawings: about 49.1 in raised, 33.6 in lowered.
 */
@Autonomous(name = "Hive Check Auto")
public class HiveCheck extends LinearOpMode {
    static final int APRILTAG_PIPELINE = 0;          // Limelight pipeline slot
    static final double CAMERA_HEIGHT_IN = 10.0;     // lens height above the floor (estimate)
    static final double CAMERA_PITCH_UP_DEG = 0.0;   // camera tilt above level

    // Midway between the estimated raised (49.1 in) and lowered (33.6 in) tag heights.
    // Tune live in Init with D-pad up/down (0.5 in per press).
    static final double START_THRESHOLD_IN = 41.35;

    static final int FIRST_ID = 30;
    static final int LAST_ID = 45;
    static final int TAGS_PER_CELL = 4;

    enum HiveState { LIFTED, LOWERED, UNKNOWN }

    // Height of the tag above the floor from its range and viewing direction.
    // Direction in camera frame (x right, y up, z forward) = (tan tx, tan ty, 1).
    double tagHeightIn(FiducialResult tag, double range) {
        double tx = Math.tan(Math.toRadians(tag.getTargetXDegreesNoCrosshair()));
        double ty = Math.tan(Math.toRadians(tag.getTargetYDegreesNoCrosshair()));
        double norm = Math.sqrt(tx * tx + ty * ty + 1.0);
        double pitch = Math.toRadians(CAMERA_PITCH_UP_DEG);
        double upComponent = (ty * Math.cos(pitch) + Math.sin(pitch)) / norm;
        return CAMERA_HEIGHT_IN + range * upComponent;
    }

    @Override
    public void runOpMode() {
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();

        double threshold = START_THRESHOLD_IN;
        boolean lastUp = false, lastDown = false;
        int liftedVotes = 0, loweredVotes = 0;

        // INIT: read the HIVE over and over and keep a vote count
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpad_up && !lastUp) { threshold += 0.5; liftedVotes = 0; loweredVotes = 0; }
            if (gamepad1.dpad_down && !lastDown) { threshold -= 0.5; liftedVotes = 0; loweredVotes = 0; }
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;

            double[] sum = new double[4];
            int[] count = new int[4];
            int zeroPose = 0;

            LLResult r = limelight.getLatestResult();
            boolean valid = r != null && r.isValid()
                    && r.getPipelineIndex() == APRILTAG_PIPELINE;

            if (valid) {
                for (FiducialResult tag : r.getFiducialResults()) {
                    int id = tag.getFiducialId();
                    if (id < FIRST_ID || id > LAST_ID) continue;

                    Position p = tag.getTargetPoseCameraSpace()
                            .getPosition().toUnit(DistanceUnit.INCH);
                    double range = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
                    if (range < 1e-6) {
                        zeroPose++;
                        continue;
                    }
                    int cell = (id - FIRST_ID) / TAGS_PER_CELL;
                    sum[cell] += tagHeightIn(tag, range);
                    count[cell]++;
                }
            }

            // Use the cell with the most tags visible
            int best = -1;
            for (int c = 0; c < 4; c++) {
                if (count[c] > 0 && (best < 0 || count[c] > count[best])) best = c;
            }

            if (!valid) {
                telemetry.addData("HIVE", "NO TAGS (check pipeline, tag size, exposure)");
            } else if (best < 0) {
                telemetry.addData("HIVE", "NOT SEEN");
            } else {
                double avg = sum[best] / count[best];
                if (avg > threshold) liftedVotes++; else loweredVotes++;
                telemetry.addData("HIVE now", avg > threshold ? "LIFTED" : "LOWERED");
                telemetry.addData("Tag height (in)", "%.1f", avg);
                telemetry.addData("Tags used", count[best] + " of " + TAGS_PER_CELL);
            }
            if (zeroPose > 0) {
                telemetry.addLine("WARNING: tag 3D pose is zero. Turn on Full 3D Targeting.");
            }
            telemetry.addData("Threshold (in) [D-pad up/down]", "%.2f", threshold);
            telemetry.addData("Votes lifted / lowered", liftedVotes + " / " + loweredVotes);
            telemetry.update();
        }

        // START: lock in the answer
        HiveState hive = (liftedVotes == loweredVotes) ? HiveState.UNKNOWN
                : (liftedVotes > loweredVotes) ? HiveState.LIFTED : HiveState.LOWERED;
        limelight.stop();

        if (opModeIsActive()) {
            telemetry.addData("HIVE (locked)", hive);
            telemetry.update();

            switch (hive) {
                case LIFTED:
                    // your auto for a lifted HIVE
                    break;
                case LOWERED:
                    // your auto for a lowered HIVE
                    break;
                default:
                    // fallback auto if the HIVE couldn't be read
                    break;
            }
        }
    }
}