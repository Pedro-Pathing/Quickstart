package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/** Drives the chassis and tests the competition turret tracker with a known starting pose. */
@TeleOp(name = "Turret Tracking Test", group = "Test")
public final class TurretTrackingTest extends OpMode {
    // Centers of two fence tiles, facing into the field. Adjust for your marked test locations.
    private static final Pose LOW_FENCE_START = new Pose(60.0, 12.0, Math.toRadians(90.0));
    private static final Pose HIGH_FENCE_START = new Pose(84.0, 132.0, Math.toRadians(270.0));
    private static final double DEAD_ZONE = 0.1;
    private static final double MANUAL_TURRET_POWER = 0.25;

    private Follower follower;
    private GoBildaPinpointDriver pinpoint;
    private TurretTracker tracker;
    private boolean blueAlliance;
    private boolean highFence;
    private TurretTracker.AimMode mode = TurretTracker.AimMode.OFF;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.pinpointConfig.name.get());
        tracker = new TurretTracker(hardwareMap);
        blueAlliance = "BLUE".equalsIgnoreCase(Robot.currentAlliance);
        highFence = blueAlliance;
    }

    @Override
    public void init_loop() {
        if (gamepad1.x) blueAlliance = false;
        else if (gamepad1.y) blueAlliance = true;
        if (gamepad1.dpad_left) highFence = false;
        else if (gamepad1.dpad_right) highFence = true;
        if (gamepad1.backWasPressed()) tracker.zeroTurretEncoder();

        telemetry.addLine("G1 X Red | Y Blue | D-pad Left low-Y fence | Right high-Y fence");
        telemetry.addLine("Place the robot at the displayed pose. G1 Back saves forward turret zero.");
        telemetry.addData("Alliance", blueAlliance ? "BLUE" : "RED");
        addPoseTelemetry("Starting pose", startingPose());
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(startingPose());
        gamepad1.resetEdgeDetection();
        Robot.lastKnownPose = null;
        Robot.lastKnownTurretAngleDeg = Double.NaN;
    }

    @Override
    public void loop() {
        boolean offPressed = gamepad1.xWasPressed();
        boolean pinpointPressed = gamepad1.aWasPressed();
        boolean combinedPressed = gamepad1.bWasPressed();
        if (offPressed) {
            mode = TurretTracker.AimMode.OFF;
            tracker.cancelReturnToZero();
        } else if (pinpointPressed) {
            mode = TurretTracker.AimMode.PINPOINT_ONLY;
        } else if (combinedPressed) {
            mode = TurretTracker.AimMode.PINPOINT_AND_LIMELIGHT;
        }
        if (gamepad1.dpadDownWasPressed()) tracker.requestReturnToZero();

        double scale = gamepad1.right_trigger > 0.5 ? 0.25 : 1.0;
        follower.manual(driveInput(-gamepad1.left_stick_y) * scale,
                driveInput(-gamepad1.left_stick_x) * scale, driveInput(-gamepad1.right_stick_x) * scale);
        follower.update();

        double manualTurretPower = 0.0;
        if (gamepad1.dpad_left != gamepad1.dpad_right) {
            manualTurretPower = gamepad1.dpad_left ? MANUAL_TURRET_POWER : -MANUAL_TURRET_POWER;
        }

        GoBildaPinpointDriver.DeviceStatus pinpointStatus = pinpoint.getDeviceStatus();
        boolean ready = pinpointStatus == GoBildaPinpointDriver.DeviceStatus.READY;
        Pose pose = ready ? follower.pose() : null;
        tracker.update(pose, ready ? follower.velocity() : null,
                new TurretTracker.Inputs(blueAlliance, mode, false, manualTurretPower));

        telemetry.addData("G1 A / Cross", mode == TurretTracker.AimMode.PINPOINT_ONLY
                ? "Pinpoint only (selected)" : "Pinpoint only");
        telemetry.addData("G1 B / Circle", mode == TurretTracker.AimMode.PINPOINT_AND_LIMELIGHT
                ? "Pinpoint + Limelight (selected)" : "Pinpoint + Limelight");
        telemetry.addData("G1 X / Square", mode == TurretTracker.AimMode.OFF
                ? "Tracking off (selected)" : "Tracking off");
        telemetry.addData("Turret status", tracker.getTrackingStatus());
        telemetry.addLine("D-pad Left/Right jog turret | Down centers | RT slow drive");
        telemetry.addData("Pinpoint", pinpointStatus);
        if (pose != null) addPoseTelemetry("Field pose", pose);
        tracker.addZoneTelemetry(telemetry);
        telemetry.update();
    }

    private Pose startingPose() {
        return highFence ? HIGH_FENCE_START : LOW_FENCE_START;
    }

    private void addPoseTelemetry(String label, Pose pose) {
        telemetry.addData(label, "(%.1f, %.1f) in | %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }

    private static double driveInput(double stick) {
        return Math.abs(stick) > DEAD_ZONE ? stick : 0.0;
    }

    @Override
    public void stop() {
        try {
            if (tracker != null) tracker.stop();
        } finally {
            if (follower != null) follower.stop();
        }
    }
}
