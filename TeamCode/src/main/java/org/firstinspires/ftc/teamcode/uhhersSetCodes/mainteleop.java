package org.firstinspires.ftc.teamcode.uhhersSetCodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.uhhersSetCodes.subsystems.Drive;
import org.firstinspires.ftc.teamcode.uhhersSetCodes.subsystems.Odometry;

@TeleOp(name="uhhersOP", group="Linear OpMode")
public class mainteleop extends LinearOpMode {
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        final boolean fieldCentric = true;

        Drive drive = new Drive(hardwareMap);
        Odometry odometry = new Odometry(hardwareMap);

        final double stickDeadband = 0.05;

        waitForStart();
        odometry.start();

        while (opModeIsActive()) {
            odometry.update();

            if (gamepad1.options) odometry.resetHeading();

            double sx = gamepad1.left_stick_x;
            double sy = -gamepad1.left_stick_y;
            if (Math.hypot(sx, sy) < stickDeadband) { sx = 0; sy = 0; }
            double turn = Math.abs(gamepad1.right_stick_x) > stickDeadband ? gamepad1.right_stick_x : 0;

            if (fieldCentric) {
                drive.driveFieldCentric(sx, sy, turn, odometry.heading());
            } else {
                drive.driveRobotCentric(sx, sy, turn);
            }

            telemetry.addData("Mode", fieldCentric ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
            telemetry.addData("X right (in)", odometry.x());
            telemetry.addData("Y forward (in)", odometry.y());
            telemetry.addData("Heading (deg)", odometry.headingDegrees());
            telemetry.update();
        }

        drive.stop();
    }
}