package org.firstinspires.ftc.teamcode.Commands;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.RobotConstants.Turret;
import org.firstinspires.ftc.teamcode.Subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.TurretSubsystem;

import java.util.function.BooleanSupplier;

/**
 * Points the turret at the tag. Each new camera frame updates where the tag is on the field, and every
 * loop the turret points there using the gyro, so it keeps on it while the robot turns, even with the tag
 * out of view (that's also how it knows when to swing around past the stops, see TurretSubsystem).
 * Never seen a tag: it holds still. Auto aim off: does nothing.
 */
public class AimCommand extends CommandBase {

    private final TurretSubsystem turretSubsystem;
    private final LimelightSubsystem limelightSubsystem;
    private final BooleanSupplier autoAimEnabled;
    private final BooleanSupplier searchAllowed;
    private long lastSeenNanos = 0; // last time we saw it, or had a good reason not to be looking yet

    /**
     * @param searchAllowed false while sweeping would be a bad idea (gate open: no spraying balls around)
     */
    public AimCommand(TurretSubsystem turretSubsystem, LimelightSubsystem limelightSubsystem,
                      BooleanSupplier autoAimEnabled, BooleanSupplier searchAllowed) {
        this.turretSubsystem = turretSubsystem;
        this.limelightSubsystem = limelightSubsystem;
        this.autoAimEnabled = autoAimEnabled;
        this.searchAllowed = searchAllowed;
        addRequirements(turretSubsystem);
    }

    @Override
    public void initialize() {
        lastSeenNanos = System.nanoTime();
    }

    @Override
    public void execute() {
        if (!autoAimEnabled.getAsBoolean()) {
            lastSeenNanos = System.nanoTime(); // don't start searching the moment it's turned back on
            return;
        }
        long now = System.nanoTime();
        // seeing it, or still on the way to where we think it is (a big swing takes a while): not lost yet
        boolean onTheWay = !turretSubsystem.isSearching()
                && Math.abs(turretSubsystem.getTargetAngle() - turretSubsystem.getAngle()) > 10;
        if (limelightSubsystem.hasTarget() || onTheWay || turretSubsystem.isTagInGap()) lastSeenNanos = now;

        // only once per camera frame: reusing an old tx makes the turret overshoot and wobble.
        // Tiny corrections are skipped, they're mostly noise in where the tags' center is
        if (limelightSubsystem.hasTarget() && limelightSubsystem.isNewFrame()
                && (Math.abs(limelightSubsystem.getXOffset()) > Turret.AIM_DEADBAND_DEG
                || !turretSubsystem.knowsWhereTagIs())) {
            turretSubsystem.sawTag(limelightSubsystem.getXOffset(), limelightSubsystem.getLatencyMs(),
                    limelightSubsystem.getDistance());
        }

        double lostSec = (now - lastSeenNanos) / 1e9;
        boolean search = Turret.SEARCH_FOR_TAGS && lostSec > Turret.SEARCH_AFTER_SEC
                && limelightSubsystem.isAlive() && searchAllowed.getAsBoolean();
        if (search) turretSubsystem.search();
        else turretSubsystem.followTag();
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        turretSubsystem.holdCurrentAngle();
    }
}
