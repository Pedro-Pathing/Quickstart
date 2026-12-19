package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Intake {
    public static final double DEFAULT_INTAKE_POWER = 1.0;
    public static final double DEFAULT_SHOOTING_POWER = 1.0;
    private static final double INTAKE_OFF = 0.0;

    public DcMotorEx intakeMotor;
    private double intakePower = DEFAULT_INTAKE_POWER;
    private double shootingPower = DEFAULT_SHOOTING_POWER;
    private double currentPower = 0.0;
    private boolean feeding;

    public Intake(HardwareMap hardwareMap) {
        if (hardwareMap != null) {
            intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
            intakeMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            intakeMotor.setDirection(DcMotorEx.Direction.REVERSE);
        }
    }

    public void setPower(double power) {
        feeding = false;
        currentPower = Math.max(-1.0, Math.min(1.0, power));
        if (intakeMotor != null) {
            intakeMotor.setPower(currentPower);
        }
    }

    public double getPower() {
        if (intakeMotor != null) {
            return intakeMotor.getPower();
        }
        return currentPower;
    }

    public double getIntakePower() {
        return intakePower;
    }

    public void setIntakePower(double power) {
        this.intakePower = Math.max(0.05, Math.min(1.0, power));
    }

    public double getShootingPower() {
        return shootingPower;
    }

    public void setShootingPower(double power) {
        this.shootingPower = Math.max(0.05, Math.min(1.0, power));
    }

    public void startIntake() {
        setPower(intakePower);
    }

    public void startIntakeOnly() {
        setPower(intakePower);
    }

    public void shootArtifacts() {
        setPower(shootingPower);
        feeding = true;
    }

    boolean isFeeding() {
        return feeding;
    }

    public void intakeStop() {
        setPower(INTAKE_OFF);
    }

    public void stopIntake() {
        intakeStop();
    }

    public void feedBalls() {
        shootArtifacts();
    }

    public void stopFeeding() {
        intakeStop();
    }

    public void startReverseIntake() {
        setPower(-intakePower);
    }
}
