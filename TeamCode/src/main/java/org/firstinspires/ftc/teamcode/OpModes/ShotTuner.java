package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotConstants.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterGateSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.Commands.AimCommand;
import org.firstinspires.ftc.teamcode.Commands.ShootCommand;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.ShotLookupTable;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

/**
 * For filling in the shot table. Put the robot somewhere, shoot, adjust, repeat. When the shots go in, copy
 * the .add(...) line from telemetry into Shooter.SHOT_TABLE.
 *
 * The distance in that line is the Limelight's (LimelightSubsystem.getShotDistance), the exact number ChunkMode
 * looks the table up with, so don't type in a tape-measured one. The turret aims by itself like in ChunkMode.
 * During INIT: B picks red, X picks blue (which pipeline / tags).
 * No tag in view: it falls back to the hand-set distance (right bumper / back) and says so.
 *
 * Controls (gamepad 1):
 *   right trigger  shoot: the same ShootCommand as ChunkMode and auto (gate only open within the deadband)
 *   left trigger   intake
 *   left bumper    outtake
 *   dpad up/down   rpm +/- 50
 *   dpad right/left rpm +/- 10
 *   Y / A          pollen hood +/- 0.02
 *   X / B          nectar hood +/- 0.02
 *   right bumper   hand-set distance + 6 in, back resets it to 24 (only used with no tag in view)
 *   right stick X  turn the turret by hand (camera aim off), right stick button: camera aim back on
 *
 * Autos: park on the auto's shooting spot, get the shots going in, copy the "Auto shot" line into the auto
 * (new Shot(turret, rpm, pollen, nectar)). The turret number is robot relative: 0 straight ahead, + left.
 *
 * Flywheel gains (gamepad 2), copy them into Shooter.kS, kV and kP when it holds speed:
 *   dpad up/down    kV +/- 0.000005
 *   dpad right/left kV +/- 0.000001
 *   Y / A           kP +/- 0.0001
 *   X               kP to 0 (tune kV first with kP at 0)
 *   bumpers         kS +/- 0.01
 *
 * "Shots fired" should go up by exactly one per ball, if it doesn't tune SHOT_DIP_RPM.
 */
@TeleOp(name = "ShotTuner", group = "Tuning")
public class ShotTuner extends LinearOpMode {

    private static final double TRIGGER_THRESHOLD = 0.1;
    private double rpm = Shooter.SHOOT_RPM; // hand-set, the shoot command reads it every loop
    private static final double HOOD_STEP = 0.02;

    @Override
    public void runOpMode() {

        Robot robot = new Robot(hardwareMap);
        ShooterSubsystem shooter = robot.shooter;
        ShooterGateSubsystem gate = robot.gate;
        IntakeSubsystem intake = robot.intake;
        GamepadEx gamepad = new GamepadEx(gamepad1);
        GamepadEx gainPad = new GamepadEx(gamepad2);

        double pollen = 0.5;
        double nectar = 0.5;
        double distance = 24;
        double lowestRPM = 0; // how far the flywheel dips while feeding, lower = worse recovery
        boolean wasShooting = false;
        boolean cameraAim = true; // false once the turret's been moved by hand
        // the exact same shooting and aiming as ChunkMode and the autos, only the rpm and hoods are hand-set
        ShootCommand shoot = robot.shootCommand(() -> true, () -> rpm);
        AimCommand aim = robot.aimCommand(() -> true);

        intake.stowNow();

        while (opModeInInit()) {
            intake.stowNow();
            if (gamepad1.b) PoseStorage.pickAlliance(Alliance.RED);
            if (gamepad1.x) PoseStorage.pickAlliance(Alliance.BLUE);
            Alliance picked = PoseStorage.pickedAlliance();
            robot.limelight.setAlliance(picked);
            telemetry.addLine("Alliance: " + (picked != null ? picked : "NOT PICKED, using blue") + " (B red, X blue)");
            telemetry.update();
        }
        if (isStopRequested()) return;
        boolean wasInit = true;

        while (opModeIsActive()) {
            gamepad.readButtons();
            gainPad.readButtons();

            double kS = shooter.getKS();
            double kV = shooter.getKV();
            double kP = shooter.getKP();
            if (gainPad.wasJustPressed(GamepadKeys.Button.DPAD_UP)) kV += 0.000005;
            if (gainPad.wasJustPressed(GamepadKeys.Button.DPAD_DOWN)) kV -= 0.000005;
            if (gainPad.wasJustPressed(GamepadKeys.Button.DPAD_RIGHT)) kV += 0.000001;
            if (gainPad.wasJustPressed(GamepadKeys.Button.DPAD_LEFT)) kV -= 0.000001;
            if (gainPad.wasJustPressed(GamepadKeys.Button.Y)) kP += 0.0001;
            if (gainPad.wasJustPressed(GamepadKeys.Button.A)) kP -= 0.0001;
            if (gainPad.wasJustPressed(GamepadKeys.Button.X)) kP = 0;
            if (gainPad.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER)) kS += 0.01;
            if (gainPad.wasJustPressed(GamepadKeys.Button.LEFT_BUMPER)) kS -= 0.01;
            shooter.setGains(Math.max(kS, 0), Math.max(kV, 0), Math.max(kP, 0));

            if (gamepad.wasJustPressed(GamepadKeys.Button.DPAD_UP)) rpm += 50;
            if (gamepad.wasJustPressed(GamepadKeys.Button.DPAD_DOWN)) rpm -= 50;
            if (gamepad.wasJustPressed(GamepadKeys.Button.DPAD_RIGHT)) rpm += 10;
            if (gamepad.wasJustPressed(GamepadKeys.Button.DPAD_LEFT)) rpm -= 10;
            rpm = Math.max(rpm, 0);

            if (gamepad.wasJustPressed(GamepadKeys.Button.Y)) pollen += HOOD_STEP;
            if (gamepad.wasJustPressed(GamepadKeys.Button.A)) pollen -= HOOD_STEP;
            if (gamepad.wasJustPressed(GamepadKeys.Button.X)) nectar += HOOD_STEP;
            if (gamepad.wasJustPressed(GamepadKeys.Button.B)) nectar -= HOOD_STEP;
            pollen = Range.clip(pollen, 0, 1);
            nectar = Range.clip(nectar, 0, 1);
            robot.hood.setPositions(pollen, nectar);

            double turretStick = gamepad.getRightX();
            if (Math.abs(turretStick) > 0.15) {
                cameraAim = false;
                robot.turret.nudgeClockwise(turretStick * 0.75); // up to 0.75 deg per loop, right stick right = right
            }
            if (gamepad.wasJustPressed(GamepadKeys.Button.RIGHT_STICK_BUTTON)) cameraAim = true;

            if (gamepad.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER)) distance += 6;
            if (gamepad.wasJustPressed(GamepadKeys.Button.BACK)) distance = 24;

            boolean shooting = gamepad.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > TRIGGER_THRESHOLD;
            if (shooting && !wasShooting) {
                lowestRPM = rpm;
                shoot.initialize();
            }
            if (!shooting && wasShooting) shoot.end(false);
            wasShooting = shooting;

            intake.setIntaking(gamepad.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > TRIGGER_THRESHOLD);
            intake.setOuttaking(gamepad.getButton(GamepadKeys.Button.LEFT_BUMPER));

            // no scheduler here, so do what it does: subsystems first, then the commands
            robot.drive.periodic();
            robot.limelight.periodic();
            robot.turret.periodic();
            shooter.periodic();
            gate.periodic();
            intake.periodic();
            if (wasInit) {
                aim.initialize();
                wasInit = false;
            }
            if (cameraAim) aim.execute();
            if (shooting) shoot.execute();
            if (gate.isOpen()) lowestRPM = Math.min(lowestRPM, shooter.getRPM());

            boolean fromCamera = robot.limelight.isShotDistanceFromCamera();
            double tableDistance = fromCamera ? robot.limelight.getShotDistance() : distance;

            telemetry.addLine(String.format("Auto shot: new Shot(%.1f, %.0f, %.2f, %.2f)",
                    robot.turret.getRobotRelativeDeg(), rpm, pollen, nectar));
            telemetry.addData("Turret robot relative (deg)", "%.1f  (0 ahead, + left)  %s",
                    robot.turret.getRobotRelativeDeg(), cameraAim ? "camera aiming" : "BY HAND (stick button: camera)");
            telemetry.addData("Distance (in)", fromCamera ? "%.1f from the camera" : "%.0f HAND-SET, no tag in view",
                    tableDistance);
            telemetry.addData("Turret on target", robot.turret.isReadyToShoot());
            telemetry.addData("Lowest RPM while feeding", "%.0f", lowestRPM);
            telemetry.addData("Battery (V)", "%.2f", robot.batteryVolts());
            shooter.telemetrize(telemetry);
            telemetry.addData("kS", "%.3f", shooter.getKS());
            telemetry.addData("kV", "%.6f (top speed about %.0f rpm)", shooter.getKV(),
                    shooter.getKV() > 0 ? 1 / shooter.getKV() : 0);
            telemetry.addData("kP", "%.4f", shooter.getKP());
            gate.telemetrize(telemetry);
            robot.hood.telemetrize(telemetry);
            intake.telemetrize(telemetry);
            telemetry.addLine();
            telemetry.addLine(String.format(".add(%.0f, %.0f, %.2f, %.2f, %.2f)", tableDistance, rpm, pollen, nectar,
                    Shooter.SHOT_TABLE.get(tableDistance).flightSec)); // time a real shot if you can
            ShotLookupTable.Setting table = Shooter.SHOT_TABLE.get(tableDistance);
            telemetry.addData("Table says now", "rpm %.0f, pollen %.2f, nectar %.2f", table.rpm, table.pollenHood,
                    table.nectarHood);
            telemetry.update();
        }

        shooter.stop();
        shooter.periodic();
        gate.close();
        CommandScheduler.getInstance().reset();
    }
}
