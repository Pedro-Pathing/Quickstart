package org.firstinspires.ftc.teamcode.uhhersSetCodes.subsystems;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Constants;

public class Odometry {
    private final PinpointLocalizer localizer;
    private Pose pose = Pose.zero();

    public Odometry(HardwareMap hardwareMap) {
        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
    }

    public void start() {
        localizer.setPose(Pose.zero());
        update();
    }

    public void update() {
        localizer.update();
        pose = localizer.pose();
    }

    public double x() { return -pose.y(); }

    public double y() { return pose.x(); }

    public double heading() { return pose.heading(); }

    public double headingDegrees() { return Math.toDegrees(pose.heading()); }

    public void resetHeading() {
        localizer.setPose(new Pose(pose.x(), pose.y(), 0));
        update();
    }

    public Pose pedroPose() { return pose; }
}