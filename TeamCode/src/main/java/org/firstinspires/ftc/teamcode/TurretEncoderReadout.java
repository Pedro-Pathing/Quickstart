package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;

/**
 * Read-only test of the turret's absolute (analog) encoder. No motor power, no gamepad input:
 * turn the turret by hand and watch the telemetry.
 */
@TeleOp(name = "Turret Encoder Readout", group = "Test")
public class TurretEncoderReadout extends OpMode {

    // Name of the analog port in the Robot Configuration the encoder signal is plugged into.
    private static final String ENCODER_NAME = "turretEncoder";

    private AnalogInput encoder;

    @Override
    public void init() {
        encoder = hardwareMap.get(AnalogInput.class, ENCODER_NAME);
    }

    @Override
    public void loop() {
        double voltage = encoder.getVoltage();
        telemetry.addData("Encoder angle (deg)", "%.2f", voltage / encoder.getMaxVoltage() * 360.0);
        telemetry.addData("Encoder voltage", "%.3f V", voltage);
        telemetry.addData("Max voltage", "%.3f V", encoder.getMaxVoltage());
        telemetry.update();
    }
}
