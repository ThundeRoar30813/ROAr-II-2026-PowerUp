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
        c.frontLeftName.set("mfl");
        c.frontRightName.set("mfr");
        c.backLeftName.set("mbl");
        c.backRightName.set("mbr");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);


    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pip");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(2.114244446041077);
        c.yPodOffset.set(4.519837146668922);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.41168851904054615);
                Controller secondaryTranslationalForward = Controller.proportional(0.15210790726565354);
                Controller primaryTranslationalLateral = Controller.proportional(1.1084252070503016);
                Controller secondaryTranslationalLateral = Controller.proportional(0.40953349633807773);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01641107886663607));
                c.brake.set(Controller.proportionalFeedforward(0.01394941703664066));

                c.headingFeedback.set(Controller.proportional(5.609393387285119));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05684058105633652, 0.005959387249818427));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10057848858489185, 0.05103665808876037));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001442188097142752, 0.0024865346656861975));

                c.maxAchievableForwardVelocity.set(63.61099256379943);
                c.maxAchievableStrafeVelocity.set(47.170354589099254);
                c.naturalForwardDeceleration.set(28.26361053327987);
                c.naturalStrafeDeceleration.set(65.57725268907251);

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