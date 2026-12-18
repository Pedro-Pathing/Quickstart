package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

/** Field targets and candidate shooting locations, in Pedro field inches. */
final class HiveFieldMap {
    // Verify these fence rows on the field and narrow them to repeatable shot locations.
    private static final double[][] SHOOTING_ZONES = {
            {0, 0, 144, 24},
            {0, 120, 144, 144}
    };
    private static final double ZONE_ENTRY_MARGIN_IN = 2.0;

    enum Hive {
        // Goal coordinates from the Pinpoint field calibration.
        RED_LOW("Red Hive 1", Robot.PIPELINE_ID_RED,
                57.0, 118.0, 30, 37),
        RED_HIGH("Red Hive 2", Robot.PIPELINE_ID_RED_2,
                57.0, 92.0, 30, 37),
        BLUE_LOW("Blue Hive 1", Robot.PIPELINE_ID_BLUE,
                84.0, 51.0, 38, 45),
        BLUE_HIGH("Blue Hive 2", Robot.PIPELINE_ID_BLUE_2,
                85.0, 87.0, 38, 45);

        final String label;
        final int pipeline;
        final double x;
        final double y;
        // Each Limelight pipeline selects the CELL. These bounds reject other alliances' tags.
        final int firstTag;
        final int lastTag;

        Hive(String label, int pipeline, double x, double y, int firstTag, int lastTag) {
            this.label = label;
            this.pipeline = pipeline;
            this.x = x;
            this.y = y;
            this.firstTag = firstTag;
            this.lastTag = lastTag;
        }
    }

    static Hive select(boolean blue, double robotY) {
        return forFieldHalf(blue, robotY >= Robot.FIELD_MIDLINE_Y_IN);
    }

    static Hive forFieldHalf(boolean blue, boolean high) {
        if (high) {
            return blue ? Hive.BLUE_HIGH : Hive.RED_HIGH;
        }
        return blue ? Hive.BLUE_LOW : Hive.RED_LOW;
    }

    static boolean inShootingZone(Pose pose, boolean wasInZone) {
        double margin = wasInZone ? 0.0 : ZONE_ENTRY_MARGIN_IN;
        for (double[] zone : SHOOTING_ZONES) {
            if (pose.x() >= zone[0] + margin && pose.x() <= zone[2] - margin
                    && pose.y() >= zone[1] + margin && pose.y() <= zone[3] - margin) {
                return true;
            }
        }
        return false;
    }
}
