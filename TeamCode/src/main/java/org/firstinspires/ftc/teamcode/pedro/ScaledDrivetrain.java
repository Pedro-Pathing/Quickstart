package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;

import java.util.Map;

/**
 * Wraps a drivetrain and caps every wheel at {@code maxPower} (0-1). Unlike Foresight's
 * {@code maxPathSpeed} (which only affects coasting), this limits the actual motor power the
 * follower can send, for every path and hold.
 */
public class ScaledDrivetrain implements Drivetrain {
    private final Drivetrain base;
    private double maxPower = 1.0;

    public ScaledDrivetrain(Drivetrain base) {
        this.base = base;
    }

    public void setMaxPower(double maxPower) {
        this.maxPower = Math.max(0.0, Math.min(1.0, maxPower));
    }

    public double getMaxPower() {
        return maxPower;
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {
        if (maxPower < 1.0) {
            // |forward| + |strafe| + |turn| bounds every mecanum wheel's power, so normalizing it
            // to 1 first and then scaling keeps every wheel at or below maxPower.
            double sum = Math.abs(powers.forward()) + Math.abs(powers.strafe()) + Math.abs(powers.turn());
            double scale = maxPower / Math.max(1.0, sum);
            powers = new DrivePowers(powers.forward() * scale, powers.strafe() * scale, powers.turn() * scale);
        }
        base.drive(powers, manual);
    }

    @Override
    public double maxScaling(DrivePowers a, DrivePowers b) {
        return base.maxScaling(a, b);
    }

    @Override
    public void stop() {
        base.stop();
    }

    @Override
    public void stop(boolean brake) {
        base.stop(brake);
    }

    @Override
    public Map<String, Object> debug() {
        return base.debug();
    }

    @Override
    public double interpolateAcceleration(double forward, double strafe, double angle) {
        return base.interpolateAcceleration(forward, strafe, angle);
    }

    @Override
    public double interpolateVelocity(double forward, double strafe, double angle) {
        return base.interpolateVelocity(forward, strafe, angle);
    }
}
