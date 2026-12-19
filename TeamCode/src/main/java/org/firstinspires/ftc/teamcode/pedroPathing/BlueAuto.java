package org.firstinspires.ftc.teamcode.pedroPathing;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;

import org.firstinspires.ftc.teamcode.FlowerArm;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.TurretZero;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Blue Competition Autonomous (same logic, flywheel speed and turret angles as {@link RedAuto}; only the paths differ):
 * <ol>
 *   <li>Shoots the preload from the start pose {@code (86.75, 133.62, 0°)}; every shot feeds only while the flywheel is at speed.</li>
 *   <li>Runs the intake, drives to Stack 1 and keeps intaking there for 2 s.</li>
 *   <li>Stops the intake, curves to the Stack 1 shooting spot and shoots.</li>
 *   <li>Drives to the Stack 2 approach, pulls the flower arm down and starts the intake, then pauses briefly so the arm settles.</li>
 *   <li>Drives into Stack 2 and keeps intaking for 3 s.</li>
 *   <li>Shoots Stack 2 from that same position.</li>
 *   <li>Parks.</li>
 * </ol>
 * The turret is not vision-tracked here: it is driven to hard-coded turret angles for each shot,
 * measured with the "Turret Encoder Test" teleop. Both use the zero saved in {@code turretZero.txt},
 * so the angles mean the same thing here as in that teleop. The turret must start within ±65° of
 * that zero (the range where the 2.75:1 encoder reading is unique).
 */
@Autonomous(name = "Blue Auto", group = "Competition", preselectTeleOp = "RobotTeleop")
public class BlueAuto extends OpMode {

    // Enable detailed Driver Station telemetry for this OpMode when debugging.
    private static final boolean ENABLE_DEBUG_TELEMETRY = false;

    private static final PoseFactory PF = PoseFactory.degrees();
    private static final String ALLIANCE = "BLUE";

    private static final int SHOOT_RPM = 1475;
    private static final double FEED_TIME_MS = 2000.0;      // total time the intake feeds while at speed
    private static final double SHOOT_TIMEOUT_MS = 5000.0;  // safety cap if the flywheel never reaches speed
    private static final double FLOWER_DROP_MS = 500.0;     // let the flower arm settle before driving into Stack 2
    private static final double STACK1_DRIVE_TIMEOUT_MS = 3000.0; // leave Stack 1 drive after this even if path isn't done
    private static final double STACK1_INTAKE_WAIT_MS = 2000.0;
    private static final double STACK2_INTAKE_WAIT_MS = 3000.0;
    private static final double PATH_TIMEOUT_MS = 6000.0;
    private static final double STACK1_DRIVE_SPEED_SCALE = 0.75; // fraction of max speed while driving to Stack 1

    // Hard-coded turret aim: "Turret angle (deg)" from the Turret Encoder Test teleop.
    // 0.0 = straight ahead (the saved zero).
    private static final double PRELOAD_TURRET_DEG = 90.0;
    private static final double STACK1_TURRET_DEG = 150.0;
    private static final double STACK2_TURRET_DEG = 175.0;

    // Same encoder setup and controller as TurretEncoderTest
    private static final String TURRET_ENCODER_NAME = "turretEncoder";
    private static final double ENCODER_PER_TURRET = 2.75;    // encoder spins 2.75x per turret turn
    private static final double TURRET_KP = 0.02;             // power per turret degree of error
    private static final double TURRET_MIN_POWER = 0.08;
    private static final double TURRET_MAX_POWER = 0.5;
    private static final double TURRET_TOLERANCE_DEG = 2.0;


    // Field poses (inches, degrees)
    private final Pose start                    = PF.of(86.7518, 133.6181, 0);
    private final Pose intakeStack1             = PF.of(132.8521, 134.9032, 0);
    private final Pose shootStack1Start         = PF.of(132.8521, 134.9032, 0);
    private final Pose shootStack1              = PF.of(117.4221, 24.4405, 270);
    private final Pose shootStack1Control1      = PF.of(114.6217, 128.6606, 0);
    private final Pose initialIntakeStack2Start = PF.of(117.4221, 24.4405, 270);
    private final Pose initialIntakeStack2      = PF.of(94.947, 24.5925, 270);
    private final Pose intakeStack2Start        = PF.of(94.947, 24.5925, 270);
    private final Pose intakeStack2             = PF.of(94.9098, 18.7114, 270);
    private final Pose parkStart                = PF.of(94.9098, 18.7114, 270);
    private final Pose park                     = PF.of(128.4289, 26.8775, 270);

    private enum State {
        SHOOT_PRELOAD,
        INTAKE_STACK1,
        WAIT_INTAKE_STACK1,
        DRIVE_TO_SHOOT_STACK1,
        SHOOT_STACK1,
        DRIVE_TO_INITIAL_INTAKE_STACK2,
        DROP_FLOWER_ARM,
        INTAKE_STACK2,
        WAIT_INTAKE_STACK2,
        SHOOT_STACK2,
        PARK,
        DONE
    }

    private Robot robot;
    private AnalogInput turretEncoder;
    private Follower follower;
    private FlowerArm flowerArm;
    private Timer stateTimer;
    private Double savedMaxPathSpeed;
    private State state = State.SHOOT_PRELOAD;
    private double feedMs;
    private double lastShootElapsedMs;

    // Turret angle tracking, matching TurretEncoderTest
    private boolean turretZeroLoaded;
    private double zeroEncoderDeg;            // absolute encoder angle (0-360) that is turret 0°
    private double turretDirection = 1.0;     // saved with the zero (Y in Turret Encoder Test)
    private double lastRawEncoderDeg;
    private double encoderFromZeroDeg;        // unwrapped encoder degrees relative to the zero
    private double turretTargetDeg;
    private boolean turretOnTarget;

    private Path intakeStack1Path() {
        return line(start, intakeStack1).linear(start, intakeStack1);
    }

    private Path shootStack1Path() {
        return curve(shootStack1Start, shootStack1Control1, shootStack1).linear(shootStack1Start, shootStack1);
    }

    private Path initialIntakeStack2Path() {
        return line(initialIntakeStack2Start, initialIntakeStack2).linear(initialIntakeStack2Start, initialIntakeStack2);
    }

    private Path intakeStack2Path() {
        return line(intakeStack2Start, intakeStack2).linear(intakeStack2Start, intakeStack2);
    }

    private Path parkPath() {
        return line(parkStart, park).linear(parkStart, park);
    }

    @Override
    public void init() {
        Robot.updateAlliance(ALLIANCE);
        Robot.lastKnownPose = null;
        Robot.lastKnownTurretAngleDeg = Double.NaN;
        stateTimer = new Timer();
        robot = new Robot(hardwareMap, telemetry);
        try {
            turretEncoder = hardwareMap.get(AnalogInput.class, TURRET_ENCODER_NAME);
            lastRawEncoderDeg = readRawEncoderDeg();
        } catch (Exception e) {
            turretEncoder = null;
        }
        turretZeroLoaded = loadTurretZero();
        encoderFromZeroDeg = wrap180(lastRawEncoderDeg - zeroEncoderDeg);
        setTurretTarget(PRELOAD_TURRET_DEG);

        follower = Constants.create(hardwareMap);
        follower.setPose(start);

        robot.gate.close();
        flowerArm = FlowerArm.tryCreate(hardwareMap);

        telemetry.addLine("Blue Auto Initialized: Preload -> Stack 1 -> Stack 2 -> Park");
        if (turretEncoder == null) {
            telemetry.addLine("WARNING: turretEncoder NOT FOUND - turret will not aim");
        } else if (!turretZeroLoaded) {
            telemetry.addLine("WARNING: no turretZero.txt - run Turret Encoder Test and press X to set 0. Turret will not aim");
        } else if (ENABLE_DEBUG_TELEMETRY) {
            telemetry.addData("Turret angle", "%.1f° (must be within ±65° of 0)", getTurretDeg());
        }
        telemetry.update();
    }

    @Override
    public void start() {
        setTurretTarget(PRELOAD_TURRET_DEG);
        setState(State.SHOOT_PRELOAD);
    }

    @Override
    public void loop() {
        follower.update();
        Pose pose = follower.pose();
        Robot.lastKnownPose = pose;

        updateStateMachine(pose);
        if (flowerArm != null) flowerArm.update();
        updateTurret();

        telemetry.addData("Alliance", ALLIANCE);
        telemetry.addData("State", state);
        if (ENABLE_DEBUG_TELEMETRY) {
            if (flowerArm != null) flowerArm.addTelemetry(telemetry);
            telemetry.addData("State time", "%.0f ms", stateTimer.milliseconds());
            telemetry.addData("Pose", "(%.1f, %.1f) @ %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("Shooter Speed", "target=%d | actual=%.1f",
                    robot.shooter.getCurrentRPM(), robot.shooter.getVelocity());
            telemetry.addData("Turret", "angle=%.1f° | target=%.1f° | onTarget=%s",
                    getTurretDeg(), turretTargetDeg, turretOnTarget);
        }
        telemetry.update();
    }

    private void updateStateMachine(Pose pose) {
        double elapsed = stateTimer.milliseconds();

        switch (state) {
            // 1. Shoot the preload
            case SHOOT_PRELOAD:
                if (shoot(pose, elapsed)) {
                    // 2. Start the intake and go intake Stack 1
                    robot.intake.startIntake();
                    limitDriveSpeed(STACK1_DRIVE_SPEED_SCALE);
                    follower.follow(intakeStack1Path());
                    setState(State.INTAKE_STACK1);
                }
                break;

            case INTAKE_STACK1:
                robot.intake.startIntake();
                // Move on once the path is done, or after 3 s at the stack if the follower never settles
                if (!follower.isBusy() || elapsed >= STACK1_DRIVE_TIMEOUT_MS) {
                    restoreDriveSpeed(); // full speed for everything after Stack 1
                    setState(State.WAIT_INTAKE_STACK1);
                }
                break;

            case WAIT_INTAKE_STACK1:
                // Hold at Stack 1 and keep intaking for 2 s
                robot.intake.startIntake();
                if (elapsed >= STACK1_INTAKE_WAIT_MS) {
                    // 3. Stop the intake and drive to the Stack 1 shooting spot
                    robot.intake.stopIntake();
                    robot.shooter.setRPM(SHOOT_RPM);
                    setTurretTarget(STACK1_TURRET_DEG);
                    follower.follow(shootStack1Path());
                    setState(State.DRIVE_TO_SHOOT_STACK1);
                }
                break;

            case DRIVE_TO_SHOOT_STACK1:
                robot.shooter.setRPM(SHOOT_RPM);
                if (pathDone(elapsed)) {
                    // Stop holding the end pose so the drive doesn't fight turret/flywheel/shot nudges (shaking)
                    follower.stop();
                    setState(State.SHOOT_STACK1);
                }
                break;

            case SHOOT_STACK1:
                if (shoot(pose, elapsed)) {
                    // 4. Move to the Stack 2 approach
                    follower.follow(initialIntakeStack2Path());
                    setState(State.DRIVE_TO_INITIAL_INTAKE_STACK2);
                }
                break;

            case DRIVE_TO_INITIAL_INTAKE_STACK2:
                if (pathDone(elapsed)) {
                    // Pull the flower arm down and start the intake before going into Stack 2
                    if (flowerArm != null) flowerArm.lower();
                    robot.intake.startIntake();
                    setState(State.DROP_FLOWER_ARM);
                }
                break;

            case DROP_FLOWER_ARM:
                robot.intake.startIntake();
                if (elapsed >= FLOWER_DROP_MS && (flowerArm == null || !flowerArm.isMoving())) {
                    // 5. Move into Stack 2
                    follower.follow(intakeStack2Path());
                    setState(State.INTAKE_STACK2);
                }
                break;

            case INTAKE_STACK2:
                robot.intake.startIntake();
                if (pathDone(elapsed)) {
                    // Stop holding the end pose; the robot waits and shoots here with the drive just braked
                    follower.stop();
                    setTurretTarget(STACK2_TURRET_DEG);
                    setState(State.WAIT_INTAKE_STACK2);
                }
                break;

            case WAIT_INTAKE_STACK2:
                // Hold position and keep intaking for 3 s; pre-spin the flywheel and pre-aim meanwhile
                robot.intake.startIntake();
                robot.shooter.setRPM(SHOOT_RPM);
                if (elapsed >= STACK2_INTAKE_WAIT_MS) {
                    robot.intake.stopIntake();
                    if (flowerArm != null) flowerArm.home();
                    // 6. Shoot from this same position
                    setState(State.SHOOT_STACK2);
                }
                break;

            case SHOOT_STACK2:
                if (shoot(pose, elapsed)) {
                    // 7. Park
                    follower.follow(parkPath());
                    setState(State.PARK);
                }
                break;

            case PARK:
                if (pathDone(elapsed)) setState(State.DONE);
                break;

            case DONE:
                robot.intake.stopIntake();
                robot.gate.close();
                robot.shooter.stopShoot();
                break;
        }
    }

    /**
     * Shoots at the hard-coded turret angle. The flywheel spins the whole time, but the intake only
     * feeds while {@link org.firstinspires.ftc.teamcode.Shooter#reachedSpeed()} is true and the
     * turret is on its target angle, so it pauses whenever a shot drops the flywheel below speed. Returns true (with everything shut off) once
     * the intake has fed for {@link #FEED_TIME_MS} in total, or after {@link #SHOOT_TIMEOUT_MS}.
     */
    private boolean shoot(Pose pose, double elapsedMs) {
        robot.shooter.setRPM(SHOOT_RPM);
        robot.gate.open();

        double dtMs = elapsedMs - lastShootElapsedMs;
        lastShootElapsedMs = elapsedMs;
        if (robot.shooter.reachedSpeed() && turretOnTarget) {
            robot.intake.feedBalls();
            feedMs += dtMs;
        } else {
            robot.intake.stopFeeding();
        }

        if (feedMs >= FEED_TIME_MS || elapsedMs >= SHOOT_TIMEOUT_MS) {
            robot.intake.stopFeeding();
            robot.gate.close();
            robot.shooter.stopShoot();
            return true;
        }
        return false;
    }

    /** Sets the turret angle (degrees from the saved zero) to aim at; held until a new target is set. */
    private void setTurretTarget(double turretDeg) {
        turretTargetDeg = turretDeg;
        turretOnTarget = false;
    }

    /** Drives the turret toward its target angle, same control as TurretEncoderTest. Call once per loop. */
    private void updateTurret() {
        if (turretEncoder == null || !turretZeroLoaded) {
            robot.turret.stop();
            turretOnTarget = true; // can't aim without the encoder/zero; don't block shooting
            return;
        }
        double raw = readRawEncoderDeg();
        encoderFromZeroDeg += wrap180(raw - lastRawEncoderDeg);
        lastRawEncoderDeg = raw;

        double error = turretTargetDeg - getTurretDeg();
        turretOnTarget = Math.abs(error) <= TURRET_TOLERANCE_DEG;
        if (turretOnTarget) {
            robot.turret.stop();
        } else {
            double power = Math.max(TURRET_MIN_POWER, Math.min(TURRET_MAX_POWER, Math.abs(error) * TURRET_KP));
            robot.turret.turn(Math.signum(error) * power);
        }
    }

    private double getTurretDeg() {
        return turretDirection * encoderFromZeroDeg / ENCODER_PER_TURRET;
    }

    private double readRawEncoderDeg() {
        return turretEncoder.getVoltage() / turretEncoder.getMaxVoltage() * 360.0;
    }

    /** Loads the shared turret zero and direction (set with X / Y in Turret Encoder Test). */
    private boolean loadTurretZero() {
        TurretZero saved = TurretZero.load();
        if (saved == null) return false;
        zeroEncoderDeg = saved.zeroEncoderDeg;
        turretDirection = saved.direction;
        return true;
    }

    private static double wrap180(double deg) {
        while (deg > 180) deg -= 360;
        while (deg < -180) deg += 360;
        return deg;
    }

    /** Caps path speed to {@code scale} x the robot's max forward speed (shared config, so restore it after). */
    private void limitDriveSpeed(double scale) {
        if (savedMaxPathSpeed == null) savedMaxPathSpeed = Constants.foresightConfig.maxPathSpeed.get();
        Constants.foresightConfig.maxPathSpeed.set(
                scale * Constants.foresightConfig.maxAchievableForwardVelocity.get());
    }

    private void restoreDriveSpeed() {
        if (savedMaxPathSpeed != null) {
            Constants.foresightConfig.maxPathSpeed.set(savedMaxPathSpeed);
            savedMaxPathSpeed = null;
        }
    }

    private boolean pathDone(double elapsedMs) {
        return !follower.isBusy() || elapsedMs >= PATH_TIMEOUT_MS;
    }

    private void setState(State next) {
        state = next;
        stateTimer.reset();
        feedMs = 0.0;
        lastShootElapsedMs = 0.0;
    }

    @Override
    public void stop() {
        if (flowerArm != null) flowerArm.stop();
        if (follower != null) Robot.lastKnownPose = follower.pose();
        restoreDriveSpeed();
        Robot.lastKnownTurretAngleDeg = turretEncoder != null && turretZeroLoaded
                ? getTurretDeg() : Double.NaN;
        if (robot != null) {
            robot.intake.stopIntake();
            robot.gate.close();
            robot.shooter.stopShoot();
            robot.turret.stop();
        }
    }
}
