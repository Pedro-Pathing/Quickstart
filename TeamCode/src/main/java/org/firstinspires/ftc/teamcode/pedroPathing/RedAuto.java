package org.firstinspires.ftc.teamcode.pedroPathing;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.HiveStatusChecker;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.TurretTracker;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Red Competition Autonomous (30s generous timing budget, 144x144 field, midline X = 72"):
 * <ol>
 *   <li>Starts at {@code (0, 84, 0°)} on the X &lt; 72" half (Red Pipeline 0) and shoots all
 *       preloaded pollen into the Red Hive.</li>
 *   <li>Steps slightly forward and turns left 90° to {@code (12, 84, 90°)}, drives straight to
 *       the top-left corner {@code (12, 128, 90°)}, and sweeps along the wall to {@code (36, 132, 0°)}
 *       with the intake running continuously the entire time, then shuts intake off.</li>
 *   <li>Returns to {@code (12, 84, 0°)} (starting position + 12") and checks via
 *       {@link HiveStatusChecker} whether the turret can still see the Red Hive AprilTags:
 *       <ul>
 *         <li><b>AprilTags visible (Hive UP):</b> Stays at {@code (12, 84, 0°)} and shoots the
 *             corner pollen into the same Red Hive (Pipeline 0).</li>
 *         <li><b>AprilTags NOT visible (Hive TIPPED):</b> Drives through the middle of the field
 *             {@code (72, 84, 90°)} while rotating 180° to {@code (132, 84, 180°)}. Crossing
 *             {@code X = 72"} automatically switches Limelight to Red Pipeline 4, then shoots the
 *             corner pollen into the far Red Hive.</li>
 *       </ul>
 *   </li>
 * </ol>
 */
@Autonomous(name = "Red Auto", group = "Competition", preselectTeleOp = "TurretTrackerTeleop")
public class RedAuto extends OpMode {

    private static final PoseFactory PF = PoseFactory.degrees();
    private static final String ALLIANCE = "RED";

    // Generous 30-second autonomous timing constants
    private static final int SHOOT_RPM = 1475;
    private static final double RPM_READY_TOLERANCE = 75.0;
    private static final double AIM_TIMEOUT_MS = 2200.0;
    private static final double SPINUP_TIMEOUT_MS = 3200.0;
    private static final double FEED_TIME_MS = 3200.0;
    private static final double INTAKE_SETTLE_MS = 700.0;
    private static final double HIVE_CHECK_WINDOW_MS = 1000.0;
    private static final int HIVE_CHECK_MIN_FRAMES = 3;
    private static final double PATH_TIMEOUT_MS = 6000.0;

    private static final double FLOWER_UP_POSITION = 0.1;

    // Field poses (inches, degrees; bottom-left = (0,0), midline X = 72")
    private final Pose startPose          = PF.of(0, 84, 0);     // Starting position facing Red Hive (Pipe 0)
    private final Pose forwardTurnPose    = PF.of(12, 84, 90);   // Slightly forward + turn left 90°
    private final Pose cornerEntryPose    = PF.of(12, 128, 90);  // Straight up to the corner
    private final Pose wallIntakeEndPose  = PF.of(36, 132, 0);   // Sweep along the wall intaking corner pollen
    private final Pose checkHivePose      = PF.of(12, 84, 0);    // Start + 12" facing Red Hive to check if tipped
    private final Pose middleTurnPose     = PF.of(72, 84, 90);   // Cross middle of map mid-180° (auto-switches to Pipe 4)
    private final Pose otherSideShootPose = PF.of(132, 84, 180); // Opposite side facing 180° toward far Red Hive (Pipe 4)

    private enum State {
        SPINUP_PRELOAD,
        SHOOT_PRELOAD,
        STEP_FORWARD_AND_TURN,
        DRIVE_STRAIGHT_TO_CORNER,
        SWEEP_WALL_INTAKE,
        INTAKE_SETTLE,
        RETURN_TO_CHECK_HIVE,
        CHECK_HIVE_STATUS,
        SPINUP_SAME_HIVE,
        SHOOT_SAME_HIVE,
        CROSS_MIDDLE_HALF,
        FINISH_180_TO_OTHER_SIDE,
        SPINUP_OTHER_HIVE,
        SHOOT_OTHER_HIVE,
        DONE
    }

    private Robot robot;
    private TurretTracker tracker;
    private HiveStatusChecker hiveChecker;
    private Follower follower;
    private Servo flowerServo;
    private Timer stateTimer;
    private State state = State.SPINUP_PRELOAD;

    private Path stepForwardTurnPath()   { return line(startPose, forwardTurnPose).linear(startPose, forwardTurnPose); }
    private Path driveToCornerPath()     { return line(forwardTurnPose, cornerEntryPose).linear(forwardTurnPose, cornerEntryPose); }
    private Path wallSweepPath()         { return line(cornerEntryPose, wallIntakeEndPose).linear(cornerEntryPose, wallIntakeEndPose); }
    private Path returnToCheckPath()     { return line(wallIntakeEndPose, checkHivePose).linear(wallIntakeEndPose, checkHivePose); }
    private Path crossMiddlePath()       { return line(checkHivePose, middleTurnPose).linear(checkHivePose, middleTurnPose); }
    private Path finishOtherSidePath()   { return line(middleTurnPose, otherSideShootPose).linear(middleTurnPose, otherSideShootPose); }

    @Override
    public void init() {
        Robot.updateAlliance(ALLIANCE);
        stateTimer = new Timer();
        hiveChecker = new HiveStatusChecker(HIVE_CHECK_WINDOW_MS, HIVE_CHECK_MIN_FRAMES);
        robot = new Robot(hardwareMap, telemetry);
        tracker = new TurretTracker(robot);
        tracker.setAlliance(ALLIANCE);
        tracker.setAutoFieldHalfSwitchEnabled(true);
        tracker.zeroTurretEncoder();
        tracker.start();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        robot.gate.close();
        try {
            flowerServo = hardwareMap.get(Servo.class, "flowerServo");
            flowerServo.setPosition(FLOWER_UP_POSITION);
        } catch (Exception e) {
            flowerServo = null;
        }

        telemetry.addLine("Red Auto Initialized: (0,84) Preload -> Corner Wall Intake -> Check (12,84) -> Same or (132,84)");
        telemetry.addData("Auto Field-Half Pipeline", "ON (RED: X<72=Pipe 0, X>72=Pipe 4 | Current=Pipe %d)",
                tracker.getPipelineIndex());
        telemetry.update();
    }

    @Override
    public void start() {
        tracker.setAlliance(ALLIANCE);
        tracker.setAutoFieldHalfSwitchEnabled(true);
        tracker.resetControllerState();
        hiveChecker.reset();
        setState(State.SPINUP_PRELOAD);
    }

    @Override
    public void loop() {
        follower.update();
        Pose pose = follower.pose();
        Robot.lastKnownPose = pose;

        updateStateMachine(pose);

        telemetry.addData("State", "%s (%.0f ms)", state, stateTimer.milliseconds());
        telemetry.addData("Pipeline", "Pipe %d | TagVisible=%s",
                tracker.getPipelineIndex(), tracker.isTargetVisible());
        telemetry.addData("Hive Check", "%s (seen=%d/%d frames)",
                hiveChecker.getLastStatus(),
                hiveChecker.getDetectedFrames(),
                hiveChecker.getMinDetectedFrames());
        telemetry.addData("Pose", "(%.1f, %.1f) @ %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Shooter RPM", "target=%d | actual=%.1f",
                robot.shooter.getCurrentRPM(), robot.shooter.getVelocity());
        tracker.addTelemetry(telemetry);
        telemetry.update();
    }

    private void updateStateMachine(Pose pose) {
        double elapsed = stateTimer.milliseconds();

        switch (state) {
            case SPINUP_PRELOAD:
                robot.gate.close();
                robot.shooter.setRPM(SHOOT_RPM);
                tracker.update(true, false, 0.0, pose);

                if (isReadyToShoot(elapsed)) {
                    robot.gate.open();
                    robot.intake.feedBalls();
                    setState(State.SHOOT_PRELOAD);
                }
                break;

            case SHOOT_PRELOAD:
                robot.shooter.setRPM(SHOOT_RPM);
                robot.gate.open();
                robot.intake.feedBalls();
                tracker.update(true, false, 0.0, pose);

                if (elapsed >= FEED_TIME_MS) {
                    robot.gate.close();
                    robot.shooter.stopShoot();
                    robot.turret.stop();
                    // Start intake as we step slightly forward and turn left 90°
                    robot.intake.startIntake();
                    follower.follow(stepForwardTurnPath());
                    setState(State.STEP_FORWARD_AND_TURN);
                }
                break;

            case STEP_FORWARD_AND_TURN:
                robot.intake.startIntake();
                tracker.update(false, false, 0.0, pose);
                if (!follower.isBusy() || elapsed >= PATH_TIMEOUT_MS) {
                    follower.follow(driveToCornerPath());
                    setState(State.DRIVE_STRAIGHT_TO_CORNER);
                }
                break;

            case DRIVE_STRAIGHT_TO_CORNER:
                robot.intake.startIntake();
                tracker.update(false, false, 0.0, pose);
                if (!follower.isBusy() || elapsed >= PATH_TIMEOUT_MS) {
                    follower.follow(wallSweepPath());
                    setState(State.SWEEP_WALL_INTAKE);
                }
                break;

            case SWEEP_WALL_INTAKE:
                robot.intake.startIntake();
                tracker.update(false, false, 0.0, pose);
                if (!follower.isBusy() || elapsed >= PATH_TIMEOUT_MS) {
                    setState(State.INTAKE_SETTLE);
                }
                break;

            case INTAKE_SETTLE:
                robot.intake.startIntake();
                tracker.update(false, false, 0.0, pose);
                if (elapsed >= INTAKE_SETTLE_MS) {
                    // Turn intake OFF after collecting all corner wall balls
                    robot.intake.stopIntake();
                    if (tracker.isEncoderConnected()) {
                        tracker.requestReturnToZero();
                    }
                    follower.follow(returnToCheckPath());
                    setState(State.RETURN_TO_CHECK_HIVE);
                }
                break;

            case RETURN_TO_CHECK_HIVE:
                // Return to (12, 84, 0°) while centering turret to inspect the Red Hive AprilTags
                tracker.update(false, false, 0.0, pose);
                if (!follower.isBusy() || elapsed >= PATH_TIMEOUT_MS) {
                    tracker.cancelReturnToZero();
                    tracker.resetControllerState();
                    hiveChecker.reset();
                    setState(State.CHECK_HIVE_STATUS);
                }
                break;

            case CHECK_HIVE_STATUS:
                // Check if Limelight (Red Pipe 0) can still see the Red Hive AprilTags
                tracker.update(true, false, 0.0, pose);
                HiveStatusChecker.HiveStatus status = hiveChecker.update(tracker.isTargetVisible(), elapsed);
                if (status == HiveStatusChecker.HiveStatus.UP) {
                    // Hive is still UP -> shoot the corner balls into this same Red Hive (Pipe 0)
                    robot.shooter.setRPM(SHOOT_RPM);
                    setState(State.SPINUP_SAME_HIVE);
                } else if (status == HiveStatusChecker.HiveStatus.DOWN) {
                    // Hive is TIPPED -> cross through middle of map while doing a 180° to (132, 84, 180°)
                    if (tracker.isEncoderConnected()) {
                        tracker.requestReturnToZero();
                    }
                    follower.follow(crossMiddlePath());
                    setState(State.CROSS_MIDDLE_HALF);
                }
                break;

            case SPINUP_SAME_HIVE:
                robot.gate.close();
                robot.shooter.setRPM(SHOOT_RPM);
                tracker.update(true, false, 0.0, pose);

                if (isReadyToShoot(elapsed)) {
                    robot.gate.open();
                    robot.intake.feedBalls();
                    setState(State.SHOOT_SAME_HIVE);
                }
                break;

            case SHOOT_SAME_HIVE:
                robot.shooter.setRPM(SHOOT_RPM);
                robot.gate.open();
                robot.intake.feedBalls();
                tracker.update(true, false, 0.0, pose);

                if (elapsed >= FEED_TIME_MS) {
                    robot.intake.stopFeeding();
                    robot.gate.close();
                    robot.shooter.stopShoot();
                    robot.turret.stop();
                    setState(State.DONE);
                }
                break;

            case CROSS_MIDDLE_HALF:
                // Crossing X = 72" automatically switches Red pipeline 0 -> 4
                tracker.update(false, false, 0.0, pose);
                if (!follower.isBusy() || elapsed >= PATH_TIMEOUT_MS) {
                    robot.shooter.setRPM(SHOOT_RPM); // pre-spin flywheel while completing 180° to (132, 84)
                    follower.follow(finishOtherSidePath());
                    setState(State.FINISH_180_TO_OTHER_SIDE);
                }
                break;

            case FINISH_180_TO_OTHER_SIDE:
                robot.shooter.setRPM(SHOOT_RPM);
                // X > 72" keeps Red Pipeline 4 active automatically
                tracker.update(false, false, 0.0, pose);
                if (!follower.isBusy() || elapsed >= PATH_TIMEOUT_MS) {
                    tracker.cancelReturnToZero();
                    tracker.resetControllerState();
                    setState(State.SPINUP_OTHER_HIVE);
                }
                break;

            case SPINUP_OTHER_HIVE:
                robot.gate.close();
                robot.shooter.setRPM(SHOOT_RPM);
                tracker.update(true, false, 0.0, pose);

                if (isReadyToShoot(elapsed)) {
                    robot.gate.open();
                    robot.intake.feedBalls();
                    setState(State.SHOOT_OTHER_HIVE);
                }
                break;

            case SHOOT_OTHER_HIVE:
                robot.shooter.setRPM(SHOOT_RPM);
                robot.gate.open();
                robot.intake.feedBalls();
                tracker.update(true, false, 0.0, pose);

                if (elapsed >= FEED_TIME_MS) {
                    robot.intake.stopFeeding();
                    robot.gate.close();
                    robot.shooter.stopShoot();
                    robot.turret.stop();
                    setState(State.DONE);
                }
                break;

            case DONE:
                robot.intake.stopIntake();
                robot.gate.close();
                robot.shooter.stopShoot();
                robot.turret.stop();
                break;
        }
    }

    private boolean isReadyToShoot(double elapsedMs) {
        boolean flywheelReady = robot.shooter.getVelocity() >= (SHOOT_RPM - RPM_READY_TOLERANCE);
        boolean aimReady = tracker.isLockedOnTarget() || elapsedMs >= AIM_TIMEOUT_MS;
        return (flywheelReady && aimReady) || elapsedMs >= SPINUP_TIMEOUT_MS;
    }

    private void setState(State next) {
        state = next;
        stateTimer.reset();
    }

    @Override
    public void stop() {
        if (follower != null) Robot.lastKnownPose = follower.pose();
        if (tracker != null) tracker.stop();
        if (robot != null) {
            robot.intake.stopIntake();
            robot.gate.close();
            robot.shooter.stopShoot();
            robot.turret.stop();
        }
    }
}
