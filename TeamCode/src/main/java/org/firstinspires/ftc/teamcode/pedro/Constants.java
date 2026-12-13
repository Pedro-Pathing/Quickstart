
package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeftMotor");
        c.frontRightName.set("frontRightMotor");
        c.backLeftName.set("backLeftMotor");
        c.backRightName.set("backRightMotor");

        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        c.xPodOffset.set(-2.3275026937169354);
        c.yPodOffset.set(2.8948181632935532);

        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);

        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward =
                        Controller.proportional(0.3162061841075517);
                Controller secondaryTranslationalForward =
                        Controller.proportional(0.11682973584289014);

                Controller primaryTranslationalLateral =
                        Controller.proportional(0.5664252625497443);
                Controller secondaryTranslationalLateral =
                        Controller.proportional(0.20927899935036695);

                c.forwardTranslational.set(
                        Controller.piecewise(secondaryTranslationalForward)
                                .put(2.5, primaryTranslationalForward)
                );

                c.strafeTranslational.set(
                        Controller.piecewise(secondaryTranslationalLateral)
                                .put(2.5, primaryTranslationalLateral)
                );

                c.coast.set(
                        Controller.proportionalFeedforward(0.012488327745917814)
                );

                c.brake.set(
                        Controller.proportionalFeedforward(0.010615078584030142)
                );

                c.headingFeedback.set(
                        Controller.proportional(5.3723260293704564)
                );

                c.headingBrakeCoefficients.set(
                        Vector2D.cartesian(0.058412235000127564, 0.004142950591834777)
                );

                c.linearBrakeCoefficients.set(
                        Matrix.diag(0.11167653978578376, 0.06667612577296123)
                );

                c.quadraticBrakeCoefficients.set(
                        Matrix.diag(0.0012068806979048062, 0.0016558855666259004)
                );

                c.maxAchievableForwardVelocity.set(69.14839939368267);
                c.maxAchievableStrafeVelocity.set(57.04899651721288);

                c.naturalForwardDeceleration.set(35.50383254917922);
                c.naturalStrafeDeceleration.set(60.77474355488077);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
