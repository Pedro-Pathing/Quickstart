package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Flower Arm Continuous Test", group = "Test")
public final class FlowerArmTest extends OpMode {
    private FlowerArm arm;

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
    public void loop() {
        if (gamepad1.x) {
            arm.stop();
        } else {
            if (gamepad1.dpad_up) {
                arm.home();
            } else if (gamepad1.dpad_down) {
                arm.lower();
            }
            arm.update();
        }
        showStatus();
    }

    private void showStatus() {
        telemetry.addLine("Gamepad 1 Up returns home, Down lowers from home, X stops.");
        telemetry.addData("Home switch", arm.isHomeSwitchPressed() ? "PRESSED" : "RELEASED");
        arm.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (arm != null) arm.stop();
    }
}
