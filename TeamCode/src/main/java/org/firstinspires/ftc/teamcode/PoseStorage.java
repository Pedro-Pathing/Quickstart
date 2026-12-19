package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

/**
 * Hands the robot's pose from Autonomous to TeleOp.
 *
 * Static fields survive between OpModes while the Robot Controller app keeps running.
 * They are cleared on a robot power cycle or a code redeploy, so TeleOp must handle null.
 */
public class PoseStorage {
    public static Pose lastPose = null;
}
