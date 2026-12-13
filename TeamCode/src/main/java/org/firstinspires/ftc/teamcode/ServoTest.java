package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

//@TeleOp(name = "Flower Servo Test")
public class ServoTest extends OpMode {

    private Servo flowerMotor;

    // Tune angles here
    private double UP_ANGLE = 8;
    private double DOWN_ANGLE = 93;

    private double angleToPosition(double angle) {
        return angle / 180.0;
    }

    @Override
    public void init() {
        flowerMotor = hardwareMap.get(Servo.class, "flowerMotor");
        flowerMotor.setPosition(angleToPosition(UP_ANGLE));
    }

    @Override
    public void loop() {

        if (gamepad1.y) {
            flowerMotor.setPosition(angleToPosition(DOWN_ANGLE));
        } else {
            flowerMotor.setPosition(angleToPosition(UP_ANGLE));
        }

        telemetry.addData("Current Target Angle",
                gamepad1.y ? DOWN_ANGLE : UP_ANGLE);
        telemetry.update();
    }
}