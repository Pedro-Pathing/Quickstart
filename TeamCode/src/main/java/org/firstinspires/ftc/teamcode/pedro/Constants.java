package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeft");
        c.frontRightName.set("frontRight");
        c.backLeftName.set("backLeft");
        c.backRightName.set("backRight");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(0.3596940003042146);
        c.yPodOffset.set(-2.4750257477046937);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.18912143113780008);
                Controller secondaryTranslationalForward = Controller.proportional(0.06987531538770701);
                Controller primaryTranslationalLateral = Controller.proportional(0.2831487886613524);
                Controller secondaryTranslationalLateral = Controller.proportional(0.10461591153539394);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.011908451586409484));
                c.brake.set(Controller.proportionalFeedforward(0.010122183848448062));

                c.headingFeedback.set(Controller.proportional(2.089899750459675));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.046297707438249944, 0.007109813718292131));

                c.linearBrakeCoefficients.set(Matrix.diag(0.06293182388929591, 0.04856121971436847));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0024760563458155983, 0.0030230718588493796));

                c.maxAchievableForwardVelocity.set(64.79090992100704);
                c.maxAchievableStrafeVelocity.set(62.43752855886595);
                c.naturalForwardDeceleration.set(24.499710320031674);
                c.naturalStrafeDeceleration.set(25.337507815046166);
            }
    );
    public static Follower create(HardwareMap h) {
        // return new Follower(Drivetrain, Localizer, Foresight);
        return null;
    }
}