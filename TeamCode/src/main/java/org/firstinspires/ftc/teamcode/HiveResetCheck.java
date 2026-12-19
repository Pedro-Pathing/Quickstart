package org.firstinspires.ftc.teamcode;

/** Require a stationary robot and two consistent, distinct camera frames before a driver reset. */
final class HiveResetCheck {
    long stillSinceMs;
    private long firstFrameMs;
    private double firstAngle;

    void reset() {
        stillSinceMs = 0;
        firstFrameMs = 0;
    }

    boolean settled(boolean still, long nowMs) {
        if (!still) {
            reset();
            return false;
        }
        if (stillSinceMs == 0) stillSinceMs = nowMs;
        return nowMs - stillSinceMs >= 250;
    }

    boolean confirm(double candidate, long frameMs) {
        if (!Double.isFinite(candidate) || frameMs <= stillSinceMs) {
            firstFrameMs = 0;
            return false;
        }
        if (firstFrameMs == 0 || frameMs < firstFrameMs || Math.abs(firstAngle - candidate) > 2.0) {
            firstFrameMs = frameMs;
            firstAngle = candidate;
            return false;
        }
        return frameMs > firstFrameMs;
    }
}
