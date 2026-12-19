package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Flower Arm Continuous Test", group = "Test")
public final class FlowerArmTest extends OpMode {
    private FlowerArm arm;
    private int gamepad1DownPresses;
    private int gamepad2DownPresses;

    @Override
    public void init() {
        arm = new FlowerArm(hardwareMap);
        arm.stop(); // Wait for a manual home command in this bench test.
    }

    @Override
    public void init_loop() {
        showStatus();
    }

    @Override
    public void start() {
        gamepad1.resetEdgeDetection();
        gamepad2.resetEdgeDetection();
    }

    @Override
    public void loop() {
        boolean gamepad1Up = gamepad1.dpadUpWasPressed();
        boolean gamepad2Up = gamepad2.dpadUpWasPressed();
        boolean gamepad1Down = gamepad1.dpadDownWasPressed();
        boolean gamepad2Down = gamepad2.dpadDownWasPressed();
        boolean gamepad1A = gamepad1.aWasPressed();
        boolean gamepad2A = gamepad2.aWasPressed();
        if (gamepad1Down) gamepad1DownPresses++;
        if (gamepad2Down) gamepad2DownPresses++;

        if (gamepad1.x || gamepad2.x) {
            arm.stop();
        } else {
            if (gamepad1Up || gamepad2Up) {
                arm.home();
            } else if (gamepad1Down || gamepad2Down || gamepad1A || gamepad2A) {
                arm.lower();
            }
            arm.update();
        }
        showStatus();
    }

    private void showStatus() {
        telemetry.addLine("Either gamepad: Up raises, Down or A (Cross) lowers, X stops.");
        telemetry.addData("G1 D-pad", "Up=%b Down=%b | Down presses=%d",
                gamepad1.dpad_up, gamepad1.dpad_down, gamepad1DownPresses);
        telemetry.addData("G2 D-pad", "Up=%b Down=%b | Down presses=%d",
                gamepad2.dpad_up, gamepad2.dpad_down, gamepad2DownPresses);
        arm.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (arm != null) arm.stop();
    }
}
