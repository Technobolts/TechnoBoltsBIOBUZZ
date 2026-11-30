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
        c.frontLeftName.set("front-left");
        c.frontRightName.set("front-right");
        c.backLeftName.set("back-left");
        c.backRightName.set("back-right");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(4.052313857191191);
        c.yPodOffset.set(6.430513877568282);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.38129089837584046);
                Controller secondaryTranslationalForward = Controller.proportional(0.1408767986694282);
                Controller primaryTranslationalLateral = Controller.proportional(0.5822723944467292);
                Controller secondaryTranslationalLateral = Controller.proportional(0.21513409114313992);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.015548959657658486));
                c.brake.set(Controller.proportionalFeedforward(0.013216615709009713));

                c.headingFeedback.set(Controller.proportional(6.75452647492449));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.039198041543135484, 0.007999830138623964));

                c.linearBrakeCoefficients.set(Matrix.diag(0.08521351779091742, 0.01807590336726925));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0011281036023457968, 0.002664681366373371));

                c.maxAchievableForwardVelocity.set(60.851284598854114);
                c.maxAchievableStrafeVelocity.set(45.7960472280508);
                c.naturalForwardDeceleration.set(38.84866632999815);
                c.naturalStrafeDeceleration.set(74.30059484697395);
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