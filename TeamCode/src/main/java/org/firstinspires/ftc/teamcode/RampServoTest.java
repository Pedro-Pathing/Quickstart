package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/**
 * TeleOp test for finding/verifying the left and right ramp servo positions.
 *
 * Hardware config names: "leftServoRamp", "rightServoRamp"
 * (left is reversed, matching AutoPathFlower, so the same position value
 * should move both sides the same way).
 *
 * Controls (gamepad1):
 *   Left side   - D-pad Up / Down     : nudge LEFT servo  +/- STEP
 *   Right side  - Y / A               : nudge RIGHT servo +/- STEP
 *   Both        - Right bumper / Left bumper : nudge BOTH +/- STEP
 *   Presets     - X : both to STOWED    B : both to DEPLOYED
 *   Fine step   - Hold right trigger to use FINE_STEP instead of STEP
 *   Sync        - Back : copy LEFT position to RIGHT
 *
 * All constants are tunable live from FTC Dashboard (http://192.168.43.1:8080/dash).
 */
@Disabled
@Config
@TeleOp(name = "Ramp_Servo_Test", group = "Test")
public class RampServoTest extends LinearOpMode {

    public static double STEP = 0.05;
    public static double FINE_STEP = 0.01;
    public static double STOWED_POSITION = AutoPathFlower.RAMP_STOWED_POSITION;
    public static double DEPLOYED_POSITION = AutoPathFlower.RAMP_DEPLOYED_POSITION;
    public static boolean REVERSE_LEFT = true;
    public static boolean REVERSE_RIGHT = false;

    private Servo leftServo = null;
    private Servo rightServo = null;

    private double leftPos = STOWED_POSITION;
    private double rightPos = STOWED_POSITION;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        try {
            leftServo = hardwareMap.get(Servo.class, "leftServoRamp");
        } catch (Exception e) {
            telemetry.addData("Hardware Warning", "'leftServoRamp' missing from config");
        }
        try {
            rightServo = hardwareMap.get(Servo.class, "rightServoRamp");
        } catch (Exception e) {
            telemetry.addData("Hardware Warning", "'rightServoRamp' missing from config");
        }

        telemetry.addLine("Ready. Servos will move to STOWED on start.");
        telemetry.update();

        waitForStart();

        applyPositions();

        // Previous button states for edge detection
        boolean prevDpadUp = false, prevDpadDown = false;
        boolean prevY = false, prevA = false;
        boolean prevRB = false, prevLB = false;
        boolean prevX = false, prevB = false, prevBack = false;

        while (opModeIsActive()) {
            double step = gamepad1.right_trigger > 0.5 ? FINE_STEP : STEP;

            // Left servo
            if (gamepad1.dpad_up && !prevDpadUp) leftPos += step;
            if (gamepad1.dpad_down && !prevDpadDown) leftPos -= step;

            // Right servo
            if (gamepad1.y && !prevY) rightPos += step;
            if (gamepad1.a && !prevA) rightPos -= step;

            // Both together
            if (gamepad1.right_bumper && !prevRB) { leftPos += step; rightPos += step; }
            if (gamepad1.left_bumper && !prevLB) { leftPos -= step; rightPos -= step; }

            // Presets
            if (gamepad1.x && !prevX) { leftPos = STOWED_POSITION; rightPos = STOWED_POSITION; }
            if (gamepad1.b && !prevB) { leftPos = DEPLOYED_POSITION; rightPos = DEPLOYED_POSITION; }

            // Sync right to left
            if (gamepad1.back && !prevBack) rightPos = leftPos;

            prevDpadUp = gamepad1.dpad_up;
            prevDpadDown = gamepad1.dpad_down;
            prevY = gamepad1.y;
            prevA = gamepad1.a;
            prevRB = gamepad1.right_bumper;
            prevLB = gamepad1.left_bumper;
            prevX = gamepad1.x;
            prevB = gamepad1.b;
            prevBack = gamepad1.back;

            applyPositions();

            telemetry.addData("Step", "%.3f %s", step, step == FINE_STEP ? "(fine)" : "");
            telemetry.addData("Left  target", "%.3f", leftPos);
            telemetry.addData("Right target", "%.3f", rightPos);
            if (leftServo != null) telemetry.addData("Left  reported", "%.3f", leftServo.getPosition());
            if (rightServo != null) telemetry.addData("Right reported", "%.3f", rightServo.getPosition());
            telemetry.addLine();
            telemetry.addLine("Dpad U/D: left | Y/A: right | RB/LB: both");
            telemetry.addLine("X: stowed | B: deployed | Back: right=left | RT: fine");
            telemetry.update();
        }
    }

    private void applyPositions() {
        leftPos = Range.clip(leftPos, 0.0, 1.0);
        rightPos = Range.clip(rightPos, 0.0, 1.0);

        if (leftServo != null) {
            leftServo.setDirection(REVERSE_LEFT ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
            leftServo.setPosition(leftPos);
        }
        if (rightServo != null) {
            rightServo.setDirection(REVERSE_RIGHT ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
            rightServo.setPosition(rightPos);
        }
    }
}
