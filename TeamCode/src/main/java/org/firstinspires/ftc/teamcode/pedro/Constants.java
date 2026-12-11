package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.OTOSConfig;
import com.pedropathing.revhub.localizers.OTOSLocalizer;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Pedro Pathing config. Every value in here is a placeholder: run the matching tuner from
 * {@link Tuning} and paste the code it spits out over the config below.
 */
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

    // TODO: replace with OTOS Tuner output
    public static OTOSConfig localizerConfig = new OTOSConfig(c -> {
        c.name.set("otos");
        c.linearScalar.set(1.0);
        c.angularScalar.set(1.0);
        c.offset.set(new Pose(-3.641732, 1.10236, Math.PI)); // sensor is mounted backwards (180 deg)
        c.linearUnit.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.22618473963869962);
                Controller secondaryTranslationalForward = Controller.proportional(0.0835692175289467);
                Controller primaryTranslationalLateral = Controller.proportional(0.326809145170237);
                Controller secondaryTranslationalLateral = Controller.proportional(0.12074724663921484);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.02167530562935605));
                c.brake.set(Controller.proportionalFeedforward(0.018424009784952643));

                c.headingFeedback.set(Controller.proportional(2.08412630421652));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.07471958546026071, 4.326567909445501E-4));

                c.linearBrakeCoefficients.set(Matrix.diag(0.06429666538487462, 0.04551154849903275));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014765396786556306, 0.00202553467868767));

                c.maxAchievableForwardVelocity.set(47.85670322868221);
                c.maxAchievableStrafeVelocity.set(38.35934658211307);
                c.naturalForwardDeceleration.set(31.92426340011165);
                c.naturalStrafeDeceleration.set(68.0405339569674);
            }
    );

    public static Drivetrain createDrivetrain(HardwareMap hardwareMap) {
        // scaled by battery voltage so paths run the same on any battery
        return new VoltageCompensatedDrivetrain(hardwareMap, new Mecanum(hardwareMap, drivetrainConfig));
    }

    public static Localizer createLocalizer(HardwareMap hardwareMap) {
        return new OTOSLocalizer(hardwareMap, localizerConfig);
    }

    public static Algorithm createAlgorithm() {
        return new Foresight(foresightConfig);
    }

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new Follower(createLocalizer(hardwareMap), createDrivetrain(hardwareMap), createAlgorithm());
    }
}
