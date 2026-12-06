package org.firstinspires.ftc.teamcode.OpModes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.StartEndCommand;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.Commands.AimCommand;
import org.firstinspires.ftc.teamcode.Commands.DriveCommand;
import org.firstinspires.ftc.teamcode.Commands.ShootCommand;
import org.firstinspires.ftc.teamcode.RobotConstants.Drive;
import org.firstinspires.ftc.teamcode.RobotConstants.Flower;
import org.firstinspires.ftc.teamcode.RobotConstants.Shooter;
import org.firstinspires.ftc.teamcode.RobotConstants.Turret;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.PoseStorage;
import org.firstinspires.ftc.teamcode.util.ShotLookupTable;

import java.util.List;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

/**
 * Controls (gamepad 1):
 *   sticks          drive (left translate, right turn), field centric
 *   left trigger    intake (hold), the intake is down while held and fully stowed otherwise
 *   B               outtake (hold)
 *   right trigger   shoot (hold), gate opens once the flywheel is up to speed, then it feeds
 *   right bumper    gate override toggle (holds the gate open)
 *   X               battle mode: cancels shooting and everything else, fully stows
 *   A               flower toggle, the intake goes down for it (only when Flower.ENABLED)
 *   dpad up/down    pollen hood +/- 0.02
 *   dpad right/left nectar hood +/- 0.02
 *   start           reset field centric
 *
 * Gamepad 2 tunes the turret live, see configureTurretTuning().
 *
 * The turret points at the middle of our 4 tags (AimCommand, LimelightSubsystem), and the flywheel and
 * hoods follow the shot table at the camera's distance (fixed shot with no tag). Dpad nudges are on
 * top of the table.
 * During INIT: B picks red, X picks blue. That picks the Limelight pipeline (blue 0, red 1), and field
 * centric uses it too. It remembers, and auto picks it too.
 *
 * Rumble: one short buzz when the gate opens (shooting), three blips when it thinks it's empty.
 * If auto ran just before, the robot keeps auto's pose and field centric is already set up.
 */
@TeleOp(name = "ChunkMode", group = "TeleOp")
public class ChunkMode extends RobotOpMode {

    private static final double TRIGGER_THRESHOLD = 0.1;
    private static final double HOOD_STEP = 0.02;
    // auto (30s) + the transition + a slow driver, older than this and the pose is stale
    private static final double AUTO_POSE_MAX_AGE_SEC = 120;

    private GamepadEx gamepad;
    private GamepadEx tuner; // gamepad 2, turret tuning

    private boolean gateOverride = false;
    // without a camera auto aim would block the gate forever
    private boolean autoAimEnabled = false;

    // on top of the shot table, from the dpad
    private double pollenTrim = 0;
    private double nectarTrim = 0;

    private ShootCommand shootCommand;
    private DriveCommand driveCommand;
    private Command intakeCommand;
    private Command outtakeCommand;
    private ShootCommand.Status lastShootStatus = ShootCommand.Status.IDLE;

    private Pose autoPose;

    @Override
    protected Pose startPose() {
        // runs before setup(), picks up where auto left the robot if it's recent
        autoPose = PoseStorage.take(AUTO_POSE_MAX_AGE_SEC);
        return autoPose != null ? autoPose : Pose.zero();
    }

    @Override
    protected void setup() {
        gamepad = new GamepadEx(gamepad1);
        tuner = new GamepadEx(gamepad2);
        autoAimEnabled = robot.limelight.isPresent(); // no camera, no waiting on one
        robot.limelight.setAlliance(PoseStorage.pickedAlliance()); // blue = pipeline 0, red = pipeline 1

        // field centric: with a known alliance "forward" is away from our drivers, otherwise it's
        // whichever way the robot faces at init (START on the gamepad re-zeroes it either way)
        Alliance alliance = PoseStorage.alliance();
        if (alliance != null) robot.drive.setDriverForwardHeading(alliance.driverForwardRad);

        // Default commands, these run whenever nothing else is using the subsystem
        driveCommand = new DriveCommand(
                robot.drive,
                () -> -gamepad1.left_stick_y,
                () -> -gamepad1.left_stick_x,
                () -> -gamepad1.right_stick_x,
                () -> Drive.FULL_SPEED_SCALE * robot.driveScale(),
                this::headingBiasAllowed
        );
        robot.drive.setDefaultCommand(driveCommand);

        robot.turret.setDefaultCommand(new AimCommand(robot.turret, robot.limelight, () -> autoAimEnabled,
                // no sweeping mid-shot: gate open, or closed for a moment while the flywheel recovers
                () -> !robot.gate.isOpen() && shootCommand.getStatus() != ShootCommand.Status.RECOVERING));

        // gate: closed unless the override is on, ShootCommand takes it over while shooting
        robot.gate.setDefaultCommand(new RunCommand(() -> {
            if (gateOverride) robot.gate.open();
            else robot.gate.close();
        }, robot.gate));

        // hoods follow the table from the first loop after START. Whole percents only, so camera noise
        // doesn't have the servos twitching
        robot.hood.setDefaultCommand(new RunCommand(() -> {
            ShotLookupTable.Setting shot = Shooter.SHOT_TABLE.get(shotDistance());
            robot.hood.setPositions(
                    Math.round((shot.pollenHood + pollenTrim) * 100) / 100.0,
                    Math.round((shot.nectarHood + nectarTrim) * 100) / 100.0);
        }, robot.hood));

        // Telemetry + driver feedback, every loop
        schedule(new RunCommand(() -> {
            rumbleOnShooterChanges();
            List<String> faults = robot.faults();
            telemetry.addData("STATUS", faults.isEmpty() ? "OK" : faults.toString());
            telemetry.addData("Shooter", shootCommand.getStatus());
            if (shootCommand.getPauses() > 0) {
                telemetry.addData("Gate paused for low rpm", "%dx this shot", shootCommand.getPauses());
            }
            telemetry.addData("Loop (ms)", "%.1f%s", loopMs, loopMs > 40 ? "  SLOW" : "");
            telemetry.addData("Gate override", gateOverride);
            telemetry.addData("Auto aim", autoAimEnabled);
            telemetry.addData("Snap to 90", "%s  (heading %.0f deg)", driveCommand.getBiasStatus(),
                    Math.toDegrees(robot.drive.fieldHeading()));
            telemetry.addData("Turret tune (gp2)", tuneLine());
            telemetry.addData("Shot distance (in)", "%.1f%s", shotDistance(),
                    robot.limelight.isShotDistanceFromCamera() ? "" : "  (no tag, fixed shot)");
            robot.telemetrize(telemetry);
            telemetry.update();
        }));

        configureButtonBindings();
    }

    @Override
    protected void initTelemetry() {
        telemetry.addLine(autoPose != null
                ? String.format("Pose from auto: (%.1f, %.1f) %.0f deg", autoPose.x(), autoPose.y(), Math.toDegrees(autoPose.heading()))
                : "No auto pose, starting at (0, 0), robot facing = forward");
        if (gamepad1.b) PoseStorage.pickAlliance(Alliance.RED);
        if (gamepad1.x) PoseStorage.pickAlliance(Alliance.BLUE);
        Alliance picked = PoseStorage.pickedAlliance();
        robot.limelight.setAlliance(picked);
        telemetry.addLine("Alliance: " + (picked != null ? picked : "NOT PICKED, using blue pipeline") + " (B red, X blue)");
    }

    private void rumbleOnShooterChanges() {
        ShootCommand.Status status = shootCommand.getStatus();
        if (status != lastShootStatus) {
            boolean nowShooting = status == ShootCommand.Status.SHOOTING
                    || status == ShootCommand.Status.SHOOTING_LOW_RPM
                    || status == ShootCommand.Status.SHOOTING_NO_ENCODER;
            if (nowShooting && lastShootStatus == ShootCommand.Status.SPINNING_UP) gamepad1.rumble(150);
            if (status == ShootCommand.Status.EMPTY) gamepad1.rumbleBlips(3);
            lastShootStatus = status;
        }
    }

    private void configureButtonBindings() {
        // intake and outtake just turn requests on and off, the intake subsystem sorts out the rest
        intakeCommand = new StartEndCommand(
                () -> robot.intake.setIntaking(true),
                () -> robot.intake.setIntaking(false));
        outtakeCommand = new StartEndCommand(
                () -> robot.intake.setOuttaking(true),
                () -> robot.intake.setOuttaking(false));

        // shoot, waits for the aim unless there's no camera to aim with
        shootCommand = new ShootCommand(
                robot.shooter,
                robot.gate,
                robot.intake,
                () -> !autoAimEnabled
                        || !robot.limelight.isAlive()
                        || (robot.turret.isReadyToShoot() && robot.limelight.hasTarget()),
                this::shootRpm);

        new Trigger(this::intakeHeld).whileActiveOnce(intakeCommand);
        new Trigger(this::shootHeld).whileActiveOnce(shootCommand);
        gamepad.getGamepadButton(GamepadKeys.Button.B).whileActiveOnce(outtakeCommand);

        // battle mode
        gamepad.getGamepadButton(GamepadKeys.Button.X).whenPressed(this::battleMode);

        // gate override
        gamepad.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenPressed(() -> gateOverride = !gateOverride);

        // flower, the intake goes down for it
        gamepad.getGamepadButton(GamepadKeys.Button.A)
                .whenPressed(() -> {
                    if (Flower.ENABLED) robot.intake.setFlowerWanted(!robot.intake.isFlowerWanted());
                });

        // hoods, dpad up/down is pollen and right/left is nectar
        gamepad.getGamepadButton(GamepadKeys.Button.DPAD_UP)
                .whenPressed(() -> pollenTrim = Range.clip(pollenTrim + HOOD_STEP, -1, 1));
        gamepad.getGamepadButton(GamepadKeys.Button.DPAD_DOWN)
                .whenPressed(() -> pollenTrim = Range.clip(pollenTrim - HOOD_STEP, -1, 1));
        gamepad.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT)
                .whenPressed(() -> nectarTrim = Range.clip(nectarTrim + HOOD_STEP, -1, 1));
        gamepad.getGamepadButton(GamepadKeys.Button.DPAD_LEFT)
                .whenPressed(() -> nectarTrim = Range.clip(nectarTrim - HOOD_STEP, -1, 1));

        // reset field centric
        gamepad.getGamepadButton(GamepadKeys.Button.START)
                .whenPressed(robot.drive::resetFieldCentric);

        configureTurretTuning();
    }

    /**
     * One turret number gamepad 2 can change: its name, how much one press moves it, and how to get/set it
     */
    private static final class TuneValue {
        final String name;
        final double step;
        final DoubleSupplier get;
        final DoubleConsumer set;

        TuneValue(String name, double step, DoubleSupplier get, DoubleConsumer set) {
            this.name = name;
            this.step = step;
            this.get = get;
            this.set = set;
        }
    }

    private final TuneValue[] tuneValues = {
            new TuneValue("kV", 0.0001, () -> Turret.kV, v -> Turret.kV = v),
            new TuneValue("kP", 0.005, () -> Turret.kP, v -> Turret.kP = v),
            new TuneValue("kD", 0.0002, () -> Turret.kD, v -> Turret.kD = v),
            new TuneValue("kS", 0.01, () -> Turret.kS, v -> Turret.kS = v),
            new TuneValue("MAX_VEL", 20, () -> Turret.MAX_VEL, v -> Turret.MAX_VEL = v),
            new TuneValue("MAX_ACCEL", 100, () -> Turret.MAX_ACCEL, v -> Turret.MAX_ACCEL = v),
            new TuneValue("RESTART_DEG", 0.5, () -> Turret.RESTART_DEG,
                    v -> Turret.RESTART_DEG = Math.max(Turret.TOLERANCE_DEG, v)),
    };
    private int tuneSelected = 0;

    /**
     * Gamepad 2 tunes the turret live. Numbers only last until the OpMode stops, so copy them from
     * telemetry ("Turret tune") into RobotConstants.Turret when it looks good.
     *   dpad left/right  pick which number (the one in [brackets])
     *   dpad up/down     change it
     *   X                auto aim on/off (turn it off to test steps without the camera)
     *   B                gyro tracking on/off (off = camera only)
     *   bumpers          step the goal 45 deg left / right (watch it settle)
     */
    private void configureTurretTuning() {
        tuner.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT)
                .whenPressed(() -> tuneSelected = (tuneSelected + 1) % tuneValues.length);
        tuner.getGamepadButton(GamepadKeys.Button.DPAD_LEFT)
                .whenPressed(() -> tuneSelected = (tuneSelected - 1 + tuneValues.length) % tuneValues.length);
        tuner.getGamepadButton(GamepadKeys.Button.DPAD_UP).whenPressed(() -> nudgeTuneValue(1));
        tuner.getGamepadButton(GamepadKeys.Button.DPAD_DOWN).whenPressed(() -> nudgeTuneValue(-1));
        tuner.getGamepadButton(GamepadKeys.Button.X)
                .whenPressed(() -> autoAimEnabled = !autoAimEnabled);
        tuner.getGamepadButton(GamepadKeys.Button.B)
                .whenPressed(() -> Turret.FOLLOW_WITH_GYRO = !Turret.FOLLOW_WITH_GYRO);
        // seen from above, left is counterclockwise = a bigger angle
        tuner.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .whenPressed(() -> robot.turret.aimAtAngle(robot.turret.getTargetAngle() + 45));
        tuner.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenPressed(() -> robot.turret.aimAtAngle(robot.turret.getTargetAngle() - 45));
    }

    private void nudgeTuneValue(int direction) {
        TuneValue t = tuneValues[tuneSelected];
        double v = t.get.getAsDouble() + direction * t.step;
        v = Math.round(v / t.step) * t.step; // no 0.30000000004s
        t.set.accept(Math.max(0, v));
    }

    private String tuneLine() {
        StringBuilder line = new StringBuilder();
        for (int i = 0; i < tuneValues.length; i++) {
            TuneValue t = tuneValues[i];
            String value = String.format(t.step < 0.001 ? "%.4f" : t.step < 0.1 ? "%.3f" : "%.1f", t.get.getAsDouble());
            line.append(i == tuneSelected ? "[" + t.name + " " + value + "]" : t.name + " " + value).append("  ");
        }
        return line.toString();
    }

    /**
     * Cancels shooting, intaking and outtaking, closes the gate and fully stows everything.
     * Holding a trigger through it doesn't restart anything, you have to press it again.
     */
    private void battleMode() {
        shootCommand.cancel();
        intakeCommand.cancel();
        outtakeCommand.cancel();
        gateOverride = false;
        robot.intake.clearRequests();
    }

    private boolean intakeHeld() {
        return gamepad.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > TRIGGER_THRESHOLD;
    }

    // only for getting around the field: when it's picking up or shooting the driver wants the heading it has
    private boolean headingBiasAllowed() {
        return !intakeHeld() && !shootHeld() && !gamepad1.b && !robot.intake.isFlowerWanted();
    }

    private boolean shootHeld() {
        return gamepad.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > TRIGGER_THRESHOLD;
    }

    private double shootRpm() {
        return Shooter.SHOT_TABLE.get(shotDistance()).rpm;
    }

    // the camera's distance (smoothed, held through short dropouts), otherwise the fixed shot
    private double shotDistance() {
        return robot.limelight.getShotDistance();
    }
}
