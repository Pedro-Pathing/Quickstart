package org.firstinspires.ftc.teamcode.hardwareControl;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Shooter PIDF Tuner", group = "Tuning")
public class ShooterPIDFTuner extends LinearOpMode {

    // ===== THE ONLY TWO LINES YOU MAY NEED TO CHANGE =====
    static final String SHOOTER_NAME = "launcher";  // shooter motor name from Step 1
    static final boolean SPIN_BACKWARD = false;     // change to true if the flywheel spins the wrong way
    // =====================================================

    static final double READY_WINDOW = 40;  // this close to target (ticks/sec) = ready to shoot

    @Override
    public void runOpMode() {
        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, SHOOTER_NAME);
        shooter.setDirection(SPIN_BACKWARD ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        // The 4 numbers, in the same order the robot uses them: P, I, D, F
        PIDFCoefficients now = shooter.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        double[] k = {now.p, now.i, now.d, now.f};
        String[] kName = {"P", "I", "D", "F"};
        double[] kFirst = {0.5, 0.05, 0.1, 1.0};  // used when a number starts at 0
        int selected = 3;                          // start with F chosen

        double target = 1000;
        double topSpeed = 0;
        boolean shooterOn = false, measuring = false, pretending = false;
        ElapsedTime pretendTimer = new ElapsedTime();

        boolean wasReady = false, inDip = false;
        double lowest = 0, lastDrop = 0, lastRecovery = 0;
        ElapsedTime dipTimer = new ElapsedTime();
        ElapsedTime wobbleTimer = new ElapsedTime();
        double wobbleMax = 0, wobbleMin = 99999, wobble = 0;

        boolean prevA = false, prevB = false, prevX = false, prevY = false, prevRB = false;
        boolean prevUp = false, prevDown = false, prevLeft = false, prevRight = false;

        telemetry.addLine("Shooter PIDF Tuner is loaded. Press PLAY.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            boolean a = gamepad1.a, b = gamepad1.b, x = gamepad1.x, y = gamepad1.y;
            boolean rb = gamepad1.right_bumper, lb = gamepad1.left_bumper;
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
            double speed = shooter.getVelocity();
            boolean changed = false;

            // Y (hold): measure top speed at full power
            if (y && !prevY) {
                topSpeed = 0;
                shooterOn = false;
                pretending = false;
                measuring = true;
                shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                shooter.setPower(1.0);
            }
            if (measuring) {
                if (speed > topSpeed) topSpeed = speed;
                if (!y) {
                    measuring = false;
                    shooter.setPower(0);
                    shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                }
            }

            // B: calculate starting numbers from the top speed
            if (b && !prevB && topSpeed > 0) {
                k[3] = 32767.0 / topSpeed;  // F
                k[0] = 0.1 * k[3];          // P
                k[1] = 0.1 * k[0];          // I
                k[2] = 0;                   // D
                target = Math.round(topSpeed * 0.7 / 10) * 10;
                changed = true;
            }

            // A: choose which number to change
            if (a && !prevA) selected = (selected + 1) % 4;

            // D-pad right / left: make the chosen number 10% bigger / smaller
            if (right && !prevRight) {
                k[selected] = (k[selected] == 0) ? kFirst[selected] : k[selected] * 1.1;
                changed = true;
            }
            if (left && !prevLeft) {
                k[selected] = k[selected] / 1.1;
                if (k[selected] < 0.001) k[selected] = 0;
                changed = true;
            }

            // D-pad up / down: change the target speed
            if (up && !prevUp) target += 20;
            if (down && !prevDown) target = Math.max(0, target - 20);

            if (changed) shooter.setVelocityPIDFCoefficients(k[0], k[1], k[2], k[3]);

            // Bumpers: shooter on / off
            if (rb && !prevRB && !measuring) {
                shooterOn = true;
                wasReady = false;
                inDip = false;
            }
            if (lb) shooterOn = false;

            // X: pretend shot (cut the power for a moment so the flywheel slows down)
            if (x && !prevX && shooterOn && !pretending && !measuring) {
                pretending = true;
                pretendTimer.reset();
                shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                shooter.setPower(0);
            }
            if (pretending && pretendTimer.seconds() > 0.25) {
                pretending = false;
                shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            }

            // Run the shooter
            if (!measuring && !pretending) {
                if (shooterOn) shooter.setVelocity(target);
                else shooter.setPower(0);
            }

            // Ready check, plus drop and recovery time after each slow-down
            double difference = target - speed;
            boolean ready = shooterOn && !measuring && Math.abs(difference) <= READY_WINDOW;
            if (!shooterOn) { wasReady = false; inDip = false; }
            if (ready) wasReady = true;
            if (shooterOn && wasReady) {
                if (!inDip && speed < target - READY_WINDOW) {
                    inDip = true;
                    lowest = speed;
                    dipTimer.reset();
                }
                if (inDip) {
                    if (speed < lowest) lowest = speed;
                    if (ready) {
                        inDip = false;
                        lastDrop = target - lowest;
                        lastRecovery = dipTimer.seconds();
                    }
                }
            }

            // Wobble: how much the speed bounces over 2 seconds
            if (shooterOn && wasReady && !inDip) {
                wobbleMax = Math.max(wobbleMax, speed);
                wobbleMin = Math.min(wobbleMin, speed);
            }
            if (wobbleTimer.seconds() >= 2) {
                wobble = (wobbleMax >= wobbleMin) ? wobbleMax - wobbleMin : 0;
                wobbleMax = 0;
                wobbleMin = 99999;
                wobbleTimer.reset();
            }

            // Show everything on the Driver Hub
            String status;
            if (measuring) status = "MEASURING TOP SPEED - keep holding Y";
            else if (!shooterOn) status = "SHOOTER OFF";
            else if (ready) status = "READY TO SHOOT";
            else status = "NOT READY - wait";

            telemetry.addLine("===== SHOOTER PIDF TUNER =====");
            telemetry.addData("STATUS", status);
            telemetry.addData("Target speed", "%.0f", target);
            telemetry.addData("Actual speed", "%.0f", speed);
            telemetry.addData("Difference", "%.0f", difference);
            telemetry.addData("Wobble", "%.0f", wobble);
            telemetry.addData("Last drop", "%.0f", lastDrop);
            telemetry.addData("Last recovery (sec)", "%.2f", lastRecovery);
            telemetry.addLine("--- The 4 numbers (>> = chosen) ---");
            for (int n = 0; n < 4; n++) {
                String arrow = (n == selected) ? ">> " : "   ";
                telemetry.addLine(arrow + kName[n] + " = " + String.format("%.3f", k[n]));
            }
            telemetry.addData("Top speed", "%.0f", topSpeed);
            telemetry.addData("Battery (volts)", "%.1f", battery.getVoltage());
            telemetry.update();

            prevA = a; prevB = b; prevX = x; prevY = y; prevRB = rb;
            prevUp = up; prevDown = down; prevLeft = left; prevRight = right;
        }
        shooter.setPower(0);
    }
}
