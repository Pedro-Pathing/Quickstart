package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "One Motor Test")
public class OneMotorTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        DcMotor motor = hardwareMap.dcMotor.get("LF");

        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addLine("One Motor Test");
        telemetry.addLine("Motor name: LF");
        telemetry.addLine("Left stick Y = power");
        telemetry.addLine("Press START");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Stick up = positive on most gamepads after the flip
            double power = -gamepad1.left_stick_y;

            if (Math.abs(power) < 0.05) {
                power = 0;
            }

            motor.setPower(power);

            telemetry.addData("Power", "%.2f", power);
            telemetry.addData("Encoder", motor.getCurrentPosition());
            telemetry.addLine("If encoder stays 0, motor may have no encoder wired.");
            telemetry.update();
        }
    }
}