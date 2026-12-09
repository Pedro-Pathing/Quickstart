package org.firstinspires.ftc.teamcode.pedro;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Pose Test", group = "Test")
public class PoseTest extends OpMode {

    private Follower follower;
    private final Pose START_POSE = new Pose(160.27, 124.25, Math.toRadians(165.77));

    // Test target — change these to any spot you want
    private final double TARGET_X = 22.80;
    private final double TARGET_Y = 134.23;
    private final double TARGET_HEADING = 130.82;

    public final double DRIVE_POWER = 0.35;
    public final double ARRIVE_DISTANCE = 1.0;
    public final double HEADING_TOLERANCE = 1.0;
    public final double TURN_POWER = 0.20;

    private boolean moving = false;
    private boolean turning = false;
    private boolean xWas = false;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(START_POSE);
    }

    @Override
    public void start() {
        follower.setPose(START_POSE);
        follower.update();
    }

    @Override
    public void loop() {
        follower.update();
        Pose current = follower.pose();
        double headingDeg = Math.toDegrees(current.heading());

        // Press X to start move
        if (gamepad1.x && !xWas) {
            moving = true;
            turning = false;
        }
        xWas = gamepad1.x;

        // Joystick cancels
        if (Math.abs(gamepad1.left_stick_y) > 0.15 || Math.abs(gamepad1.left_stick_x) > 0.15) {
            moving = false;
            turning = false;
            follower.manual(0, 0, 0);
        }

        double dx = TARGET_X - current.x();
        double dy = TARGET_Y - current.y();
        double distance = Math.hypot(dx, dy);
        double headingError = wrapDeg(TARGET_HEADING - headingDeg);

        if (moving) {
            if (distance <= ARRIVE_DISTANCE) {
                moving = false;
                turning = true;
                follower.manual(0, 0, 0);
            } else {
                double headingRad = Math.toRadians(headingDeg);
                double forward = (dx * Math.cos(headingRad) + dy * Math.sin(headingRad));
                double strafe  = (-dx * Math.sin(headingRad) + dy * Math.cos(headingRad));
                double mag = Math.hypot(forward, strafe);
                if (mag > 0.01) {
                    forward = (forward / mag) * DRIVE_POWER;
                    strafe  = (strafe / mag) * DRIVE_POWER;
                }
                follower.manual(forward, strafe, 0);
            }
        } else if (turning) {
            if (Math.abs(headingError) < HEADING_TOLERANCE) {
                turning = false;
                follower.manual(0, 0, 0);
            } else {
                double turn = (headingError > 0) ? TURN_POWER : -TURN_POWER;
                follower.manual(0, 0, turn);
            }
        } else {
            // Manual drive when idle
            double forward = -gamepad1.left_stick_y * 0.45;
            double strafe  = -gamepad1.left_stick_x * 0.45;
            double turn    = -gamepad1.right_stick_x * 0.45;
            follower.manual(forward, strafe, turn);
        }

        telemetry.addData("x", "%.2f", current.x());
        telemetry.addData("y", "%.2f", current.y());
        telemetry.addData("heading", "%.1f", headingDeg);
        telemetry.addData("dist", "%.2f", distance);
        telemetry.addData("phase", moving ? "DRIVING" : (turning ? "TURNING" : "idle"));
        telemetry.update();
    }

    private double wrapDeg(double d) {
        while (d > 180) d -= 360;
        while (d < -180) d += 360;
        return d;
    }
}