package org.firstinspires.ftc.teamcode.OpModes.TeleOp;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx; // Needed for encoder velocity methods

import org.firstinspires.ftc.teamcode.Hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.Hardware.Subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.Software.Variables;

@TeleOp
public class TeleOp_Test extends OpMode {
    public static int WTH = 32;
    Variables var;
    RobotHardware rob;
    Drivetrain drivetrain;
    LLResult llInfo;

    // Independent speeds for each motor
    public float NectarSpeed = 0.5f;
    public float PollenSpeed = 0.5f;

    // Toggle states for buttons
    private boolean nectarRunning = false;
    private boolean pollenRunning = false;

    // Edge detection state trackers for all directional / toggle buttons
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;
    private boolean lastDpadRight = false;
    private boolean lastDpadLeft = false;
    private boolean lastButtonB = false;
    private boolean lastButtonX = false;

    @Override
    public void init() {
        var = new Variables();
        rob = new RobotHardware(hardwareMap);
        drivetrain = new Drivetrain(rob, var);

        // Optional: If your hardware class initializes them as standard DcMotor,
        // you can ensure encoders are reset or set to RUN_USING_ENCODER here if desired.
    }

    @Override
    public void loop() {
        // --- 1. Button & D-Pad State Captures ---
        boolean currentDpadUp = gamepad1.dpad_up;
        boolean currentDpadDown = gamepad1.dpad_down;
        boolean currentDpadRight = gamepad1.dpad_right;
        boolean currentDpadLeft = gamepad1.dpad_left;
        boolean currentButtonB = gamepad1.b;
        boolean currentButtonX = gamepad1.x;

        // --- 2. Nectar Motor Speed (D-pad Up / Down by 0.05) ---
        if (currentDpadUp && !lastDpadUp) {
            NectarSpeed = Math.min(1.0f, NectarSpeed + 0.05f);
        }
        if (currentDpadDown && !lastDpadDown) {
            NectarSpeed = Math.max(0.0f, NectarSpeed - 0.05f);
        }

        // --- 3. Pollen Motor Speed (D-pad Right / Left by 0.05) ---
        if (currentDpadRight && !lastDpadRight) {
            PollenSpeed = Math.min(1.0f, PollenSpeed + 0.05f);
        }
        if (currentDpadLeft && !lastDpadLeft) {
            PollenSpeed = Math.max(0.0f, PollenSpeed - 0.05f);
        }

        // --- 4. Toggle States (Button B for Nectar, Button X for Pollen) ---
        if (currentButtonB && !lastButtonB) {
            nectarRunning = !nectarRunning; // Flip toggle state
        }
        if (currentButtonX && !lastButtonX) {
            pollenRunning = !pollenRunning; // Flip toggle state
        }

        // Save states for next loop iteration
        lastDpadUp = currentDpadUp;
        lastDpadDown = currentDpadDown;
        lastDpadRight = currentDpadRight;
        lastDpadLeft = currentDpadLeft;
        lastButtonB = currentButtonB;
        lastButtonX = currentButtonX;

        // --- 5. Motor Power Output ---
        // Nectar Motor: Right trigger overrides toggle if held, otherwise follows toggle state
        double nectarTargetPower = 0;
        if (gamepad1.right_trigger > 0.1) {
            nectarTargetPower = gamepad1.right_trigger;
        } else if (nectarRunning) {
            nectarTargetPower = NectarSpeed;
        }
        rob.NectarMotor.setPower(nectarTargetPower);

        // Pollen Motor: Follows its toggle state and PollenSpeed
        double pollenTargetPower = pollenRunning ? PollenSpeed : 0;
        rob.PollenMotor.setPower(pollenTargetPower);

        // --- 6. Telemetry Feedback with Encoder Velocity ---
        // Note: If rob.NectarMotor is a standard DcMotor, cast it to (DcMotorEx) to use .getVelocity()
        double nectarVelocity = (rob.NectarMotor instanceof DcMotorEx) ?
                ((DcMotorEx) rob.NectarMotor).getVelocity() : 0.0;

        double pollenVelocity = (rob.PollenMotor instanceof DcMotorEx) ?
                ((DcMotorEx) rob.PollenMotor).getVelocity() : 0.0;

        telemetry.addData("--- NECTAR MOTOR ---", "");
        telemetry.addData("Target Power / Setting", String.format("%.2f", nectarTargetPower));
        telemetry.addData("Actual Velocity (ticks/s)", nectarVelocity);

        telemetry.addData("--- POLLEN MOTOR ---", "");
        telemetry.addData("Target Power / Setting", String.format("%.2f", pollenTargetPower));
        telemetry.addData("Actual Velocity (ticks/s)", pollenVelocity);

        telemetry.update();
    }
}