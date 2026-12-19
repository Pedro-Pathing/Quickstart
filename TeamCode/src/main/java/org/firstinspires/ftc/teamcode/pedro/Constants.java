package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {

    public static MecanumConfig mecanumConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFront");
        c.backLeftName.set("leftRear");
        c.frontRightName.set("rightFront");
        c.backRightName.set("rightRear");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    public static PinpointConfig pinpointConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.xPodOffset.set(-1.9388078704593688);
        c.yPodOffset.set(4.229079419233668);
        c.offsetUnits.set(DistanceUnit.INCH);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        Controller primaryTranslationalForward = Controller.proportional(0.4579926612518035);
        Controller secondaryTranslationalForward = Controller.proportional(0.16921605054324618);
        Controller primaryTranslationalLateral = Controller.proportional(0.7950962636751002);
        Controller secondaryTranslationalLateral = Controller.proportional(0.29376682406450266);

        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.017017690456147774));
        c.brake.set(Controller.proportionalFeedforward(0.014465036887725607));

        c.headingFeedback.set(Controller.proportional(6.8380216002512695));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06323771119920642, 0.003566734898697886));

        c.linearBrakeCoefficients.set(Matrix.diag(0.07923511499036585, 0.010383485734040729));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0019211391807947523, 1.3464463347719922E-4));

        c.maxAchievableForwardVelocity.set(68.8556439405418);
        c.maxAchievableStrafeVelocity.set(49.15912752495903);
        c.naturalForwardDeceleration.set(31.176200481411442);
        c.naturalStrafeDeceleration.set(140.5676523219408);
    });

    public static Drivetrain createDrivetrain(HardwareMap hardwareMap) {
        if (hardwareMap != null) {
            try {
                DcMotorEx fl = hardwareMap.get(DcMotorEx.class, "leftFront");
                DcMotorEx fr = hardwareMap.get(DcMotorEx.class, "rightFront");
                DcMotorEx bl = hardwareMap.get(DcMotorEx.class, "leftRear");
                DcMotorEx br = hardwareMap.get(DcMotorEx.class, "rightRear");

                for (DcMotorEx motor : new DcMotorEx[]{fl, fr, bl, br}) {
                    motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                }
            } catch (Exception ignored) {}
        }
        return new Mecanum(hardwareMap, mecanumConfig);
    }

    public static Localizer createLocalizer(HardwareMap hardwareMap) {
        return new PinpointLocalizer(hardwareMap, pinpointConfig);
    }

    public static Algorithm createAlgorithm() {
        return new Foresight(foresightConfig);
    }

    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(createLocalizer(hardwareMap), createDrivetrain(hardwareMap), createAlgorithm());
    }

    public static Follower createFollower(HardwareMap hardwareMap) {
        return create(hardwareMap);
    }
}