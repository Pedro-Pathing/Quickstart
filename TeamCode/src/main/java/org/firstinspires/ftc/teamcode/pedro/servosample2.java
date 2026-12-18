package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@Autonomous(name = "servosample2", group = "Test")
public class servosample2 extends LinearOpMode {

    private Servo leftintake;
    private DcMotor intake;

    @Override
    public void runOpMode() {
        leftintake = hardwareMap.get(Servo.class, "leftintake");
        intake = hardwareMap.get(DcMotor.class, "intake");

        waitForStart();

        // Start position (arm in)
        leftintake.setPosition(0.0);
        sleep(500);

        // Move arm out
        leftintake.setPosition(0.997);   // try 0.8 to 0.9
        sleep(1000);

        // Intake on
        intake.setPower(1.0);
        sleep(20000);

        // Intake off
        intake.setPower(0);

        // Reverse arm back
        leftintake.setPosition(0.0);
        sleep(1000);

        telemetry.addData("Status", "Done");
        telemetry.update();
    }
}