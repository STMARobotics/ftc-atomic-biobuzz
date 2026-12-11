package org.firstinspires.ftc.teamcode.OpModes;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelDeadlineGroup;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.firstinspires.ftc.teamcode.Commands.AimCommand;
import org.firstinspires.ftc.teamcode.Commands.FollowPathCommand;
import org.firstinspires.ftc.teamcode.Commands.ShootCommand;
import org.firstinspires.ftc.teamcode.Commands.WaitForHiveTipCommand;
import org.firstinspires.ftc.teamcode.RobotConstants.Shooter;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.PoseStorage;
import org.firstinspires.ftc.teamcode.util.ShotLookupTable;

/**
 * Base for autos made from visualizer.pedropathing.com files (tools/pp_to_auto.py writes the subclasses).
 *
 * Paths are drawn for RED. Blue gets the same auto turned 180 degrees around the middle of the field
 * (x -> 144 - x, y -> 144 - y, heading + 180). VERIFY on the real field that blue's elements really are red's
 * turned around, if they're mirrored instead change mirror() below.
 *
 * No camera aiming in auto: every shooting spot has its own Shot (turret angle, rpm, hoods), found with
 * ShotTuner from that spot. The turret just goes to the angle and holds it. Feeding is the same ShootCommand
 * teleop uses (gate opens when the flywheel's at speed and the turret's at its angle).
 */
public abstract class PathAuto extends RobotOpMode {

    // auto feeds the shooter slower than teleop so every ball gets a recovered flywheel: accuracy over
    // speed. Fraction of IntakeWheels.FEED_POWER, 1 = teleop speed. TUNE
    public static final double FEED_SPEED = 0.5;
    // the turret has to be this close to the shot's angle before a ball goes (teleop allows
    // Turret.SHOOT_TOLERANCE_DEG). Tighter = more accurate, waits a bit longer. TUNE
    public static final double AIM_TOLERANCE_DEG = 1.5;
    // a path that isn't done after (its length / this speed) + FOLLOW_SLACK_MS gives up and the auto moves on.
    // A robot pinned on a wall or another robot would otherwise sit there for the rest of auto
    public static final double FOLLOW_TIMEOUT_IN_PER_SEC = 20;
    public static final long FOLLOW_SLACK_MS = 2000;

    private final Alliance alliance;
    private Shot hoodShot = null; // the hoods hold this shot's positions, null = leave them
    private WaitForHiveTipCommand hiveWatch = null; // the last waitForHiveTip(), for telemetry

    /**
     * Everything for shooting from one spot, found with ShotTuner parked on that spot.
     * turretDeg is ShotTuner's "Turret robot relative": 0 straight ahead, positive to the left. Blue uses
     * the same numbers (its spots are red's turned around, so the hive is in the same place relative to the robot)
     */
    public static final class Shot {
        public final double turretDeg, rpm, pollenHood, nectarHood;

        public Shot(double turretDeg, double rpm, double pollenHood, double nectarHood) {
            this.turretDeg = turretDeg;
            this.rpm = rpm;
            this.pollenHood = pollenHood;
            this.nectarHood = nectarHood;
        }
    }

    protected PathAuto(Alliance alliance) {
        this.alliance = alliance;
    }

    /**
     * Where the robot starts, as drawn (red). Use pose()
     */
    protected abstract Pose startingPose();

    /**
     * The whole auto, in order. Use follow(), shoot(), intakeOn(), intakeOff(), waitMs()
     */
    protected abstract Command routine();

    @Override
    protected Pose startPose() {
        return startingPose();
    }

    @Override
    protected Alliance alliance() {
        return alliance;
    }

    @Override
    protected void setup() {
        PoseStorage.pickAlliance(alliance); // teleop picks up the pipeline and field centric from this
        robot.limelight.setAlliance(alliance);
        robot.shooter.setBrakeWhenStopped(true); // stopped means stopped, not still spinning as we drive off
        robot.intake.setFeedSpeed(FEED_SPEED);
        robot.turret.setShootTolerance(AIM_TOLERANCE_DEG);

        // no camera aiming: the turret holds whatever angle the last aimTurret()/shoot() gave it.
        // Hoods hold the last shot's positions
        robot.hood.setDefaultCommand(new RunCommand(() -> {
            if (hoodShot != null) robot.hood.setPositions(hoodShot.pollenHood, hoodShot.nectarHood);
        }, robot.hood));
    }

    @Override
    public void preRun() {
        schedule(routine());
    }

    private long lastTelemetryNanos = 0;

    @Override
    public void run() {
        super.run();
        // same readout as teleop, a few times a second (it's long, every loop would slow the loop down).
        // "Tag distance ... shot uses" vs a tape measure says whether short shots are the distance or the table
        long now = System.nanoTime();
        if ((now - lastTelemetryNanos) / 1e9 >= 0.2) {
            lastTelemetryNanos = now;
            if (hiveWatch != null) telemetry.addData("Hive", hiveWatch.getStatus());
            robot.telemetrize(telemetry);
            telemetry.update();
        }
    }

    @Override
    protected void initTelemetry() {
        telemetry.addLine("Auto for " + alliance + ", start at " + describe(startingPose()));
    }

    // ---- building blocks for routine() ----

    protected boolean isBlue() {
        return alliance == Alliance.BLUE;
    }

    /**
     * A pose as drawn for red (inches, degrees), turned around for blue
     */
    protected Pose pose(double x, double y, double headingDeg) {
        double[] m = mirror(x, y, headingDeg);
        return new Pose(m[0], m[1], Math.toRadians(m[2]));
    }

    /**
     * A heading as drawn for red, in radians, turned around for blue
     */
    protected double heading(double deg) {
        return Math.toRadians(mirror(0, 0, deg)[2]);
    }

    private double[] mirror(double x, double y, double headingDeg) {
        if (!isBlue()) return new double[]{x, y, headingDeg};
        return new double[]{144 - x, 144 - y, headingDeg + 180};
    }

    protected Command follow(Path path) {
        return follow(path, 1.0);
    }

    /**
     * Follows a path at most this fraction of full speed (0.4 = 40%). For grabbing, lining up, anything
     * that needs to be gentle or exact
     */
    protected Command follow(Path path, double maxSpeed) {
        if (maxSpeed < 1) path = slow(path, maxSpeed);
        // rough length: add up straight hops along the path
        double length = 0;
        Pose last = path.get(0);
        for (int i = 1; i <= 20; i++) {
            Pose p = path.get(i / 20.0);
            length += Math.hypot(p.x() - last.x(), p.y() - last.y());
            last = p;
        }
        long timeoutMs = (long) (length / (FOLLOW_TIMEOUT_IN_PER_SEC * Math.min(1, maxSpeed)) * 1000) + FOLLOW_SLACK_MS;
        return new FollowPathCommand(robot.drive, path, timeoutMs);
    }

    /**
     * The same path at most this fraction of full speed. For one piece of a longer path (Paths.path(...)),
     * e.g. only the last bit into something, so the rest still goes full speed
     */
    protected Path slow(Path path, double maxSpeed) {
        return path.with(((Foresight) robot.drive.follower().algorithm()).config.maxPathSpeed.at(maxSpeed));
    }

    /**
     * A straight line or a Bezier curve from one pose to the next, through any control points
     */
    protected Path path(Pose... points) {
        return points.length == 2 ? Paths.line(points[0], points[1]) : Paths.curve(points);
    }

    /**
     * Turret to this robot relative angle (0 ahead, positive left) and hold it. Do it before getting to a spot
     * so it's already there when the shooting starts
     */
    protected Command aimTurret(double robotRelativeDeg) {
        return new InstantCommand(() -> robot.turret.aimAtRobotRelative(robotRelativeDeg));
    }

    /**
     * Shoots from a spot with its Shot: turret to its angle, hoods to theirs, flywheel to its rpm, then the
     * gate feeds whenever the flywheel's at speed and the turret's on its angle. Ends once this many balls
     * are out, it's empty (Shooter.EMPTY_AFTER_MS with nothing coming out), or timeoutMs
     */
    protected Command shoot(Shot shot, int balls, long timeoutMs) {
        return shoot(shot, balls, timeoutMs, Shooter.EMPTY_AFTER_MS);
    }

    /**
     * emptyAfterMs: how long the gate can sit open with no ball before it calls it empty. Make it longer when
     * balls are still being intaked while shooting, there are gaps between them
     */
    protected Command shoot(Shot shot, int balls, long timeoutMs, long emptyAfterMs) {
        ShootCommand shoot = new ShootCommand(robot.shooter, robot.gate, robot.intake,
                robot.turret::isReadyToShoot, () -> shot.rpm);
        shoot.finishWhen(() -> robot.shooter.getShotsFired() >= balls
                || shoot.isEmpty(emptyAfterMs)
                || shoot.elapsedMs() >= timeoutMs);
        return new SequentialCommandGroup(
                new InstantCommand(() -> {
                    robot.turret.aimAtRobotRelative(shot.turretDeg);
                    hoodShot = shot;
                }),
                shoot);
    }

    /**
     * Follows a path and does something partway along it: once the robot is within (1 - fraction) of the
     * path's start-to-end distance from its end. 0.5 = halfway there. If the path ends early (stuck) it
     * still happens, at the end.
     */
    protected Command followAndAt(Path path, double fraction, Runnable action) {
        Pose end = path.endPose();
        Pose begin = path.get(0);
        double triggerIn = (1 - fraction) * Math.hypot(end.x() - begin.x(), end.y() - begin.y());
        return followWithin(path, triggerIn, action);
    }

    /**
     * Follows a path and does something once the robot is inches away from where the path starts (moved out
     * that far). If the path ends first, it happens at the end
     */
    protected Command followAfter(Path path, double inches, Runnable action) {
        Pose begin = path.get(0);
        return followWhen(path, () -> {
            Pose now = robot.drive.pose();
            return Math.hypot(begin.x() - now.x(), begin.y() - now.y()) >= inches;
        }, action);
    }

    /**
     * Waits (doing nothing, nothing spinning) until the camera sees our Hive tip and settle, or timeoutMs.
     * Never aims: point the turret at the Hive first (aimTurret) and it just watches. See WaitForHiveTipCommand
     */
    protected Command waitForHiveTip(long timeoutMs) {
        WaitForHiveTipCommand watch = new WaitForHiveTipCommand(robot.limelight, timeoutMs);
        return new SequentialCommandGroup(new InstantCommand(() -> hiveWatch = watch), watch);
    }

    /**
     * Follows a path and does something once the robot is within inches of its end. Exactly once: if the
     * path ends before it got that close (stuck), it happens at the end instead
     */
    protected Command followWithin(Path path, double inches, Runnable action) {
        Pose end = path.endPose();
        return followWhen(path, () -> {
            Pose now = robot.drive.pose();
            return Math.hypot(end.x() - now.x(), end.y() - now.y()) <= inches;
        }, action);
    }

    /**
     * Follows a path and does something the first time when() is true, or at the end if it never was
     */
    protected Command followWhen(Path path, java.util.function.BooleanSupplier when, Runnable action) {
        boolean[] done = {false};
        Runnable once = () -> {
            if (!done[0]) {
                done[0] = true;
                action.run();
            }
        };
        return new SequentialCommandGroup(
                new InstantCommand(() -> done[0] = false),
                new ParallelDeadlineGroup(follow(path), new SequentialCommandGroup(
                        new WaitUntilCommand(when),
                        new InstantCommand(once))),
                new InstantCommand(once));
    }

    protected Command intakeOn() {
        return new InstantCommand(() -> robot.intake.setIntaking(true));
    }

    protected Command intakeOff() {
        return new InstantCommand(() -> robot.intake.setIntaking(false));
    }

    protected Command waitMs(long ms) {
        return new WaitCommand(ms);
    }

    protected Command sequence(Command... steps) {
        return new SequentialCommandGroup(steps);
    }

    private static String describe(Pose p) {
        return String.format("(%.0f, %.0f) %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}
