package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Hello World")
public class HelloWorld extends LinearOpMode {

    @Override
    public void runOpMode() {
        telemetry.addLine("Hello World");
        telemetry.addLine("Code is running.");
        telemetry.addLine("Press START on the Driver Station.");
        telemetry.update();

        waitForStart();

        int count = 0;
        while (opModeIsActive()) {
            count++;
            telemetry.addLine("Hello World — robot is alive");
            telemetry.addData("Loop count", count);
            telemetry.addData("A button", gamepad1.a);
            telemetry.update();
        }
    }
}