package org.firstinspires.ftc.teamcode.auto;

import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.Commands.ShootCommand;
import org.firstinspires.ftc.teamcode.Commands.WaitForHiveTipCommand;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotConstants.Shooter;
import org.firstinspires.ftc.teamcode.autokit.AutoCommands;
import org.firstinspires.ftc.teamcode.autokit.AutoCommands.Param;

/**
 * THIS SEASON'S AUTO COMMANDS. The only auto file you rewrite next year.
 * Everything registered here shows up in the web editor by itself, with a box for each parameter.
 *
 * Positions, speeds, waits and shot numbers are NOT here: they're in the files you edit in the web editor
 * (TeamCode/src/main/assets/auto).
 */
public final class RobotCommands {

    private RobotCommands() {}

    /**
     * What the commands work with while an auto runs
     */
    static final class State {
        final Robot robot;
        AutoCommands.Args hoodShot = null;      // the hoods hold this shot's positions, null = leave them
        WaitForHiveTipCommand hiveWatch = null; // the last "wait for the Hive", for telemetry

        State(Robot robot) {
            this.robot = robot;
        }
    }

    static AutoCommands<State> create() {
        AutoCommands<State> commands = new AutoCommands<>();

        // the editor also offers every subsystem method and Command class in the robot code, nothing to register
        commands.discover(Robot.class, s -> s.robot, "org.firstinspires.ftc.teamcode");

        // everything for shooting from one spot, found with ShotTuner parked on that spot.
        // The turret angle is ShotTuner's "Turret robot relative"
        commands.presetType("shot", "Shot",
                Param.number("turretDeg", "Turret (0 ahead, + left)", 0),
                Param.number("rpm", "Flywheel rpm", Shooter.SHOOT_RPM),
                Param.number("pollenHood", "Pollen hood", 0.72),
                Param.number("nectarHood", "Nectar hood", 0));

        // auto feeds the shooter slower than teleop so every ball gets a recovered flywheel
        commands.setting("feedSpeed", "Feed speed (1 = teleop speed)", 0.5);
        // the turret has to be this close to the shot's angle before a ball goes
        commands.setting("aimToleranceDeg", "Turret aim tolerance (deg)", 1.5);

        commands.command("shoot", "Shoot")
                .preset("shot", "Shot", "shot")
                .number("balls", "Balls", 4)
                .number("timeoutMs", "Give up after (ms)", 5000)
                // how long the gate can sit open with no ball before it calls it empty. Make it longer when
                // balls are still being intaked while shooting, there are gaps between them
                .number("emptyAfterMs", "Empty after no ball for (ms)", Shooter.EMPTY_AFTER_MS)
                .takesAbout(2500)
                .runs((s, args) -> {
                    AutoCommands.Args shot = args.preset("shot");
                    int balls = (int) Math.round(args.number("balls"));
                    double timeoutMs = args.number("timeoutMs");
                    long emptyAfterMs = (long) args.number("emptyAfterMs");
                    ShootCommand shoot = new ShootCommand(s.robot.shooter, s.robot.gate, s.robot.intake,
                            s.robot.turret::isReadyToShoot, () -> shot.number("rpm"));
                    shoot.finishWhen(() -> s.robot.shooter.getShotsFired() >= balls
                            || shoot.isEmpty(emptyAfterMs)
                            || shoot.elapsedMs() >= timeoutMs);
                    return new SequentialCommandGroup(
                            new InstantCommand(() -> {
                                s.robot.turret.aimAtRobotRelative(shot.number("turretDeg"));
                                s.hoodShot = shot;
                            }),
                            shoot);
                });

        commands.command("aimForShot", "Aim turret for a shot")
                .preset("shot", "Shot", "shot")
                .instant((s, args) -> s.robot.turret.aimAtRobotRelative(args.preset("shot").number("turretDeg")));

        commands.command("aimTurret", "Turn turret")
                .number("degrees", "Angle (0 ahead, + left)", 0)
                .instant((s, args) -> s.robot.turret.aimAtRobotRelative(args.number("degrees")));

        commands.command("intake", "Intake")
                .bool("on", "On", true)
                .instant((s, args) -> s.robot.intake.setIntaking(args.bool("on")));

        commands.command("flower", "Flower")
                .bool("down", "Down", true)
                .instant((s, args) -> s.robot.intake.setFlowerWanted(args.bool("down")));

        // only watches: point the turret at the Hive first
        commands.command("waitForHiveTip", "Wait for the Hive to tip")
                .number("timeoutMs", "Give up after (ms)", 5000)
                .takesAbout(2000)
                .runs((s, args) -> {
                    WaitForHiveTipCommand watch =
                            new WaitForHiveTipCommand(s.robot.limelight, (long) args.number("timeoutMs"));
                    return new SequentialCommandGroup(new InstantCommand(() -> s.hiveWatch = watch), watch);
                });

        return commands;
    }
}
