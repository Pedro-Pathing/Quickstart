package org.firstinspires.ftc.teamcode.uhhersSetCodes.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Drive {
    private final DcMotor frontLeft, frontRight, backLeft, backRight;

    public Drive(HardwareMap hardwareMap) {
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backRight = hardwareMap.get(DcMotor.class, "backRight");

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    public void driveRobotCentric(double x, double y, double turn) {
        double theta = Math.atan2(y, x);
        double power = Math.hypot(x, y);
        double sin = Math.sin(theta - Math.PI / 4);
        double cos = Math.cos(theta - Math.PI / 4);
        double max = Math.max(Math.abs(sin), Math.abs(cos));

        double fl = power * cos / max + turn;
        double fr = power * sin / max - turn;
        double bl = power * sin / max + turn;
        double br = power * cos / max - turn;

        double maxPower = Math.max(1.0, Math.max(
                Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))));

        frontLeft.setPower(fl / maxPower);
        frontRight.setPower(fr / maxPower);
        backLeft.setPower(bl / maxPower);
        backRight.setPower(br / maxPower);
    }

    public void driveFieldCentric(double x, double y, double turn, double heading) {
        double rx = x * Math.cos(heading) + y * Math.sin(heading);
        double ry = -x * Math.sin(heading) + y * Math.cos(heading);
        driveRobotCentric(rx, ry, turn);
    }

    public void stop() {
        driveRobotCentric(0, 0, 0);
    }
}