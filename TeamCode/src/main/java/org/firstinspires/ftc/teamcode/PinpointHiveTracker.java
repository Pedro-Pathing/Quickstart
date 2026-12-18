package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

/** Computes a chassis-relative aim from the pose already read by Pedro. */
final class PinpointHiveTracker {
    static boolean hasPose(Pose pose) {
        return pose != null && Double.isFinite(pose.x()) && Double.isFinite(pose.y())
                && Double.isFinite(pose.heading());
    }

    static boolean hasFieldPose(Pose pose) {
        return hasPose(pose) && (pose.x() != 0.0 || pose.y() != 0.0
                || Math.IEEEremainder(pose.heading(), 2.0 * Math.PI) != 0.0);
    }

    static double bearingDeg(Pose pose, HiveFieldMap.Hive hive) {
        return bearingDeg(
                pose.x(), pose.y(), Math.toDegrees(pose.heading()), hive.x, hive.y);
    }

    static double distanceInches(Pose pose, HiveFieldMap.Hive hive) {
        return distanceInches(pose.x(), pose.y(), hive.x, hive.y);
    }

    static double bearingDeg(double robotX, double robotY, double headingDeg, double goalX, double goalY) {
        double fieldAngleDeg = Math.toDegrees(Math.atan2(goalY - robotY, goalX - robotX));
        return LimelightVision.normalizeAngleDeg(fieldAngleDeg - headingDeg);
    }

    static double distanceInches(double robotX, double robotY, double goalX, double goalY) {
        if (Double.isNaN(robotX) || Double.isNaN(robotY) || Double.isNaN(goalX) || Double.isNaN(goalY)) {
            return Double.NaN;
        }
        return Math.hypot(goalX - robotX, goalY - robotY);
    }
}
