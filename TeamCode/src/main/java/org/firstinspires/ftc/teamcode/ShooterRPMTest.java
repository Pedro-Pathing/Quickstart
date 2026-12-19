package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Utility OpMode for live testing and tuning Shooter RPM in increments of 25 RPM.
 */
@TeleOp(name = "Shooter RPM Test", group = "Test")
public class ShooterRPMTest extends OpMode {
    private static final double DEAD_ZONE = 0.1;
    // Same standalone start as RobotTeleop; place the robot here before Play
    private static final Pose START_POSE = new Pose(56.0, 8.0, Math.toRadians(90.0));

    public int currentRPM = 500;

    public DcMotorEx shooterMotor;
    public RevBlinkinLedDriver shooterLight;

    public Robot robot;
    private Timer buttontimer;
    private Follower follower;
    private GoBildaPinpointDriver pinpoint;
    private TurretTracker tracker;

    @Override
    public void init() {
        robot = new Robot(hardwareMap, telemetry);
        follower = Constants.create(hardwareMap);
        follower.setPose(START_POSE);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.pinpointConfig.name.get());
        tracker = new TurretTracker(robot, Double.NaN);
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        shooterMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        try {
            shooterLight = hardwareMap.get(RevBlinkinLedDriver.class, "shooterLight");
        } catch (Exception ignored) {}

        buttontimer = new Timer();
        buttontimer.reset();

        telemetry.addLine("Shooter RPM Test Initialized (Pedro Pathing 3)");
        telemetry.update();
    }

    @Override
    public void start() {
        buttontimer.reset();
    }

    @Override
    public void loop() {
        // Drive (same sticks as RobotTeleop)
        double xInput = Math.abs(gamepad1.left_stick_x) > DEAD_ZONE ? -gamepad1.left_stick_x : 0;
        double yInput = Math.abs(gamepad1.left_stick_y) > DEAD_ZONE ? -gamepad1.left_stick_y : 0;
        double turnInput = Math.abs(gamepad1.right_stick_x) > DEAD_ZONE ? -gamepad1.right_stick_x : 0;
        double powerScale = gamepad1.right_trigger > 0.5 ? 0.25 : 1.0;
        follower.manual(yInput * powerScale, xInput * powerScale, turnInput * powerScale);
        follower.update();

        // Same hive tracking as auto/TeleOp, using the pose Pedro just read from Pinpoint,
        // locked to Red Hive 1 (pipeline 0)
        boolean poseReady = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        Pose pose = poseReady ? follower.pose() : null;
        tracker.update(pose, pose == null ? null : follower.velocity(), new TurretTracker.Inputs(
                false, TurretTracker.AimMode.PINPOINT_AND_LIMELIGHT, false, 0.0, HiveFieldMap.Hive.RED_LOW));

        if (gamepad2.y && buttontimer.milliseconds() > 300) {
            currentRPM += 25;
            buttontimer.reset();
        } else if (gamepad2.a && buttontimer.milliseconds() > 300) {
            currentRPM -= 25;
            buttontimer.reset();
        }

        if (gamepad2.b) {
            shooterMotor.setVelocity(currentRPM);
        } else if (gamepad2.x) {
            shooterMotor.setVelocity(0);
        }

        if (shooterLight != null) {
            if (currentRPM > 0 && shooterMotor.getVelocity() >= currentRPM) {
                shooterLight.setPattern(RevBlinkinLedDriver.BlinkinPattern.GREEN);
            } else {
                shooterLight.setPattern(RevBlinkinLedDriver.BlinkinPattern.RED);
            }
        }

        if (gamepad2.dpad_up) {
            robot.gate.open();
        } else {
            robot.gate.close();
        }
        if (gamepad2.dpad_up) {
            if (shooterMotor.getVelocity() >= currentRPM) {
                robot.intake.startIntakeOnly();
                gamepad1.rumble(500);
                gamepad2.rumble(500);
            }
        } else if (gamepad2.left_bumper) {
            robot.intake.startIntakeOnly();
        } else {
            robot.intake.stopIntake();
        }

        telemetry.addData("Target RPM", currentRPM);
        telemetry.addData("Current Velocity", "%.1f", shooterMotor.getVelocity());
        telemetry.addData("Motor Power", "%.2f", shooterMotor.getPower());
        telemetry.addData("Distance to Hive", "%.1f in", tracker.getPinpointDistanceInches());
        telemetry.addData("Turret", tracker.getTrackingStatus());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (shooterMotor != null) shooterMotor.setVelocity(0);
        if (tracker != null) tracker.stop();
        if (robot != null) {
            robot.intake.stopIntake();
        }
    }
}
