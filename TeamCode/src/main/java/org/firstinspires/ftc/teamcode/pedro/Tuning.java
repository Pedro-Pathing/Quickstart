package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

public class Tuning {
    // Step 1: check drive motor directions
    @Tuner
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    // Step 2: find Pinpoint pod directions and offsets
    @Tuner
    public static Procedure pinpointTuner() {
        return new PinpointTuner();
    }

    // Step 3: tune path following (run only after Steps 1 and 2 are pasted into Constants)
    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner(
                hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig));
    }

    @Tuner
    public static Procedure tests(){
        return new Tests(hardwareMap ->new Mecanum(hardwareMap,Constants.drivetrainConfig),(hardwareMap -> new PinpointLocalizer(hardwareMap,Constants.localizerConfig)),()->new Foresight(Constants.foresightConfig));
    }
}
