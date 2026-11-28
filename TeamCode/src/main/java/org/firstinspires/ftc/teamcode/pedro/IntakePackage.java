package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.race;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
public class IntakePackage {
    private DcMotor intake;
    private Servo flowerLeft;
    private Servo flowerRight;
    private final double DOWN = 1;
    private final double UP = 0;
    Telemetry telemetry;
    Gamepad gamepad;
    Command runIntakeFor;


    public IntakePackage(HardwareMap hardwareMap, Gamepad gamepad, Telemetry telemetry) {
        this.intake = hardwareMap.get(DcMotorEx.class,"intake");
        this.flowerLeft = hardwareMap.get(Servo.class, "flowerLeft");
        this.flowerRight = hardwareMap.get(Servo.class, "flowerRight");
        flowerRight.setDirection(Servo.Direction.REVERSE);
        this.gamepad = gamepad;
        this.telemetry = telemetry;
    }

    public void update() {
        intake.setPower(gamepad.right_trigger - gamepad.left_trigger); //Change to flower down, start intake?
        if(gamepad.rightBumperWasPressed()) {
            flowerLeft.setPosition(1);
            flowerRight.setPosition(1);
        } else if(gamepad.leftBumperWasPressed()) {
            flowerLeft.setPosition(0);
            flowerRight.setPosition(0);
        }

        telemetry.addData("Intake Power", intake.getPower());
    }

    public Command runIntakeFor(float seconds) {
        return race(
                waitMs(seconds * 1000),
                runIntake()
        );
    }
    public Command runIntake() {

        return Command.build()
                .setStart(() -> {
                    // executed on start
                    intake.setPower(1);
                })
                .setExecute(() -> {
                })
                .setDone(() -> {
                    return false;
                })
                .setEnd((endCondition) -> {
                    intake.setPower(0);
                });

    }

    public Command armDown() {

        return Command.build()
                .setStart(() -> {
                    // executed on start
                    flowerLeft.setPosition(DOWN);
                    flowerRight.setPosition(DOWN);
                })
                .setExecute(() -> {
                })
                .setDone(() -> {
                    return flowerLeft.getPosition() <= 0.2 && flowerRight.getPosition() <= 0.2; // 5 seconds pass
                })
                .setEnd((endCondition) -> {
                    //flower.setPosition(0);
                });

    }
    public Command armUp() {

        return Command.build()
                .setStart(() -> {
                    // executed on start
                    flowerLeft.setPosition(UP);
                    flowerRight.setPosition(UP);
                })
                .setExecute(() -> {
                })
                .setDone(() -> {
                    return flowerLeft.getPosition() >= 0.8 && flowerRight.getPosition() >= 0.8; //flower.getPosition() <= 0.2 && flower.getPosition() >= 0;
                })
                .setEnd((endCondition) -> {
                    //flower.setPosition(0);
                });

    }
}