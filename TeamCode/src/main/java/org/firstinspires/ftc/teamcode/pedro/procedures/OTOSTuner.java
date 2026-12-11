package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.OTOSConfig;
import com.pedropathing.revhub.localizers.OTOSLocalizer;
import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.List;

public class OTOSTuner extends Procedure {
    public OTOSTuner() {
        super("OTOS Tuner", "A procedure for tuning the OTOS localizer.");
    }

    @Override
    public void run() throws InterruptedException {
        Inputs inputs = inputs("Setup", "Set OTOS HardwareMap Name");
        Inputs.Field<String> name = inputs.s("HardwareMap Name").withDefault("otos");
        awaitInputs(inputs);

        Inputs scalar = inputs(
                "Scalar Identification",
                "Set the distance you will push your robot forward in inches and the number of full rotations for the angular test"
        );
        Inputs.Field<Double> distance = scalar.d("Distance to push robot").withDefault(48.0);
        Inputs.Field<Integer> turns = scalar.i("Full rotations").withDefault(10);
        awaitInputs(scalar);

        if (!(distance.get() > 0.0)) {
            abort("Enter a positive push distance in inches.");
            return;
        }
        if (turns.get() <= 0) {
            abort("Enter a positive number of full rotations.");
            return;
        }

        Double angularScalar = runOpMode(new OTOSAngularScalar(name.get(), turns.get()));
        if (angularScalar == null) {
            abort("The OTOS didn't see the robot turn. Check it's plugged in, named " + name.get()
                    + " in the config, about 10 mm off the floor, and that you spun the robot before pressing Stop.");
            return;
        }
        double[] linear = runOpMode(new OTOSLinearScalar(name.get(), distance.get()));
        if (linear == null) {
            abort("The OTOS didn't see the robot move (under 1 in). Check it's about 10 mm off the floor and reading the "
                    + "field tiles, and that you pushed the robot before pressing Stop.");
            return;
        }
        double linearScalar = linear[0];
        double mountRad = linear[1]; // which way the sensor's turned on the robot, from the direction of the push

        List<Double> offsets = runOpMode(new OTOSOffsets(name.get(), linearScalar, angularScalar, mountRad));
        if (offsets == null) {
            abort("Offset stage ended without a saved pose. Rotate the robot 180 degrees about the robot center, then press Stop.");
            return;
        }

        result("name", name.get());
        result("linearScalar", linearScalar);
        result("angularScalar", angularScalar);
        result("xOffset", offsets.get(0));
        result("yOffset", offsets.get(1));
        result("mountAngleDeg", Math.toDegrees(mountRad));

        code(Language.JAVA,"public static OTOSConfig localizerConfig = new OTOSConfig(c -> {\n" +
                "    c.name.set(\"" + name.get() + "\");\n" +
                "    c.linearScalar.set(" + linearScalar + ");\n" +
                "    c.angularScalar.set(" + angularScalar + ");\n" +
                "    c.offset.set(new Pose(" + offsets.get(0) + ", " + offsets.get(1) + ", " + mountRad + ")); // x, y in, mount angle rad\n" +
                "    c.linearUnit.set(DistanceUnit.INCH);\n" +
                "});");
    }

}

// returns {linear scalar, mount angle in radians}. The robot gets pushed straight forward, so whatever direction
// the sensor saw the push in is how far it's turned on the robot
class OTOSLinearScalar extends TuningOpMode<double[]> {
    String name;
    double distance;

    public OTOSLinearScalar(String name, double distance) {
        super("Linear Scalar Identification",
                "Determines the linear scalar for the OTOS localizer. \n"
                        + "Push your robot forward " + distance + " inches, stop moving, then press Stop",
                true);
        this.name = name;
        this.distance = distance;
    }

    @Override
    protected double[] runTuningOpMode() {
        OTOSConfig config = new OTOSConfig(c -> {
            c.name.set(name);
            c.linearUnit.set(DistanceUnit.INCH);
            c.linearScalar.set(1.0);
            c.angularScalar.set(1.0);
            c.offset.set(Pose.zero());
        });
        OTOSLocalizer localizer = new OTOSLocalizer(hardwareMap, config);
        localizer.setPose(Pose.zero());
        localizer.update();

        Pose position = null;

        waitForStart();
        while (!isStopRequested()) {
            localizer.update();
            position = localizer.pose();
            telemetry.addData("OTOS sees x / y (in)", "%.1f / %.1f", position.x(), position.y());
            telemetry.addLine("Both stay 0 while pushing = the sensor isn't reading the floor");
            telemetry.update();
        }

        if (position == null) return null;
        double moved = Math.hypot(position.x(), position.y());
        if (moved < 1) return null;
        // pushed straight forward but seen at angle a: the sensor is turned -a on the robot
        return new double[]{distance / moved, -Math.atan2(position.y(), position.x())};
    }
}

class OTOSAngularScalar extends TuningOpMode<Double> {
    String name;
    int turns;
    double targetRadians;

    public OTOSAngularScalar(String name, int turns) {
        super("Angular Scalar Identification",
                "Determines the angular scalar for the OTOS localizer. \n"
                        + "Spin your robot " + turns + " full rotations, stop moving, then press Stop",
                true);
        this.name = name;
        this.turns = turns;
        this.targetRadians = turns * 2.0 * Math.PI;
    }

    @Override
    protected Double runTuningOpMode() {
        OTOSConfig config = new OTOSConfig(c -> {
            c.name.set(name);
            c.linearUnit.set(DistanceUnit.INCH);
            c.linearScalar.set(1.0);
            c.angularScalar.set(1.0);
            c.offset.set(Pose.zero());
        });
        OTOSLocalizer localizer = new OTOSLocalizer(hardwareMap, config);
        localizer.setPose(Pose.zero());
        localizer.update();

        waitForStart();

        localizer.update();
        double prevHeading = localizer.pose().heading();
        double totalHeading = 0.0;

        while (!isStopRequested()) {
            localizer.update();

            Pose position = localizer.pose();
            double currentHeading = position.heading();
            totalHeading += Angle.normalizeSigned(currentHeading - prevHeading);
            prevHeading = currentHeading;


        }

        if (Math.abs(totalHeading) <= 1e-9) {
            return null;
        }

        return Math.abs(targetRadians / totalHeading);
    }
}

class OTOSOffsets extends TuningOpMode<List<Double>> {
    String name;
    double linearScalar, angularScalar, mountRad;

    public OTOSOffsets(String name, double linearScalar, double angularScalar, double mountRad) {
        super("OTOS Offset Identification",
                "Automatically identifies the X/Y offset for your OTOS localizer. \n"
                        + "Rotate the robot 180 degrees counterclockwise about the robot center without translating it, stop moving, then press Stop",
                true);
        this.name = name;
        this.linearScalar = linearScalar;
        this.angularScalar = angularScalar;
        this.mountRad = mountRad;
    }

    @Override
    protected List<Double> runTuningOpMode() {
        OTOSConfig config = new OTOSConfig(c -> {
            c.name.set(name);
            c.linearUnit.set(DistanceUnit.INCH);
            c.linearScalar.set(linearScalar);
            c.angularScalar.set(angularScalar);
            c.offset.set(new Pose(0, 0, mountRad)); // so it reads in the robot's directions
        });
        OTOSLocalizer localizer = new OTOSLocalizer(hardwareMap, config);
        localizer.setPose(Pose.zero());
        localizer.update();

        Pose position = null;

        waitForStart();

        while (!isStopRequested()) {
            localizer.update();
            position = localizer.pose();
            telemetry.addData("heading", localizer.pose().heading());
            telemetry.update();
        }

        if (position == null) {
            return null;
        }

        return List.of(-position.x() / 2.0, -position.y() / 2.0);
    }
}
