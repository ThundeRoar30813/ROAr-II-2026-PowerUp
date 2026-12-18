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


public class Constans2 {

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
        c.xPodOffset.set(2.114244446099999);
        c.yPodOffset.set(4.519837146668922);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                // Calibracion especifica para robot pesado (~15 kg / 33 lbs)
                Controller primaryTranslationalForward = Controller.proportional(0.44);
                Controller secondaryTranslationalForward = Controller.proportional(0.20);
                Controller primaryTranslationalLateral = Controller.proportional(0.68);
                Controller secondaryTranslationalLateral = Controller.proportional(0.28);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(3.0, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(3.0, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01641107886663607));
                c.brake.set(Controller.proportionalFeedforward(0.0175));

                // Mayor torque de correccion angular para vencer el momento de inercia de 15 kg
                c.headingFeedback.set(Controller.proportional(6.85));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.075, 0.0085));

                c.linearBrakeCoefficients.set(Matrix.diag(0.130, 0.068));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0019, 0.0031));

                // Velocidad de crucero controlada (80%) para cero derrape en curvas Bezier
                c.maxAchievableForwardVelocity.set(67.0);
                c.maxAchievableStrafeVelocity.set(47.0);
                // Frenado anticipado para absorber la inercia de 15 kg
                c.naturalForwardDeceleration.set(28.5);
                c.naturalStrafeDeceleration.set(65.0);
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