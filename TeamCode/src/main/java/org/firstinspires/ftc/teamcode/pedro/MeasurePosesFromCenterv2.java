package org.firstinspires.ftc.teamcode.pedro;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp(name = "Measure Poses from Center v2", group = "Tools")
public class MeasurePosesFromCenterv2 extends OpMode {

    private Follower follower;
    private DcMotorEx launcher;
    private DcMotor intake;
    private CRServo windmillCR;

    private final Pose FIELD_CENTER = new Pose(0, 0, Math.toRadians(0));

    public final double START_DRIVE_SPEED = 0.45;
    public final double MAX_DRIVE_SPEED = 1.0;
    public final double START_STRAFE_SPEED = 0.30;
    public final double MAX_STRAFE_SPEED = 0.55;

    // Shooter values from the sweet-spot code
    public final double SHOOTER_RPM = 2500;//2300;
    public final double TICKS_PER_REV = 28;
    public final double TARGET_TPS = SHOOTER_RPM * TICKS_PER_REV / 60.0;

    public final double LAUNCHER_KP = 23.0;
    public final double LAUNCHER_KI = 0.0;
    public final double LAUNCHER_KD = 0.0;
    public final double LAUNCHER_KF = 10.0;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(FIELD_CENTER);

        // Launcher with PIDF
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setDirection(DcMotorSimple.Direction.FORWARD);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(LAUNCHER_KP, LAUNCHER_KI, LAUNCHER_KD, LAUNCHER_KF));
        launcher.setVelocity(0);

        // Intake and Windmill
        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        windmillCR = hardwareMap.get(CRServo.class, "windmillservo");
    }

    @Override
    public void start() {
        follower.setPose(FIELD_CENTER);
        follower.update();
    }

    @Override
    public void loop() {
        follower.update();
        Pose current = follower.pose();

        double rawForward = deadband(gamepad1.left_stick_y);
        double rawStrafe  = deadband(gamepad1.left_stick_x);
        double turn       = -deadband(gamepad1.right_stick_x);

        double forwardPower = mapStick(Math.abs(rawForward), START_DRIVE_SPEED, MAX_DRIVE_SPEED);
        double strafePower  = mapStick(Math.abs(rawStrafe),  START_STRAFE_SPEED, MAX_STRAFE_SPEED);

        double forward = (rawForward == 0) ? 0 : -Math.signum(rawForward) * forwardPower;
        double strafe  = (rawStrafe == 0)  ? 0 : -Math.signum(rawStrafe)  * strafePower;

        follower.manual(forward, strafe, turn);

        // Right trigger → shooter + intake (0.25) + windmill
        if (gamepad1.right_trigger > 0.3) {
            launcher.setVelocity(TARGET_TPS);
            intake.setPower(0.25);   // same power as sweet-spot shooting
            if (windmillCR != null) windmillCR.setPower(-0.30);
        } else {
            launcher.setVelocity(0);
            intake.setPower(0);
            if (windmillCR != null) windmillCR.setPower(0);
        }

        double liveRpm = launcher.getVelocity() * 60.0 / TICKS_PER_REV;

        telemetry.addData("CURRENT X", "%.2f", current.x());
        telemetry.addData("CURRENT Y", "%.2f", current.y());
        telemetry.addData("CURRENT HEADING", "%.2f", Math.toDegrees(current.heading()));
        telemetry.addLine("");
        telemetry.addData("Shooter Target RPM", "%.0f", SHOOTER_RPM);
        telemetry.addData("Shooter Live RPM", "%.0f", liveRpm);
        telemetry.addData("Intake Power", "%.2f", intake.getPower());
        telemetry.addData("Windmill", (windmillCR != null && windmillCR.getPower() != 0) ? "ON" : "off");
        telemetry.addData("Right Trigger", gamepad1.right_trigger > 0.3 ? "SHOOTING" : "off");
        telemetry.addLine("");
        telemetry.addLine("Place robot on field center, then press START");
        telemetry.addLine("Drive to your real start pose or sweet spots");
        telemetry.addLine("Write down the numbers shown");
        telemetry.update();
    }

    @Override
    public void stop() {
        follower.stop();
        follower.update();
        launcher.setVelocity(0);
        intake.setPower(0);
        if (windmillCR != null) windmillCR.setPower(0);
    }

    private double deadband(double v) {
        return Math.abs(v) < 0.08 ? 0 : v;
    }

    private double mapStick(double stickAbs, double startSpeed, double maxSpeed) {
        if (stickAbs < 0.08) return 0;
        double t = (stickAbs - 0.08) / (1.0 - 0.08);
        return startSpeed + t * (maxSpeed - startSpeed);
    }
}