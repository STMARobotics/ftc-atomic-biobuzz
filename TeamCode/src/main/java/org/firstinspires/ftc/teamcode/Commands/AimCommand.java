package org.firstinspires.ftc.teamcode.Commands;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.RobotConstants.Turret;
import org.firstinspires.ftc.teamcode.Subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.TurretSubsystem;

import java.util.function.BooleanSupplier;

/**
 * Points the turret at the tag. Each new camera frame updates where the tag is on the field, and every
 * loop the turret points there using the gyro, so it stays on it while the robot turns between frames.
 * Lost the tag for LOST_AFTER_SEC: the turret stops where it is (unless it's mid swing-around, then it
 * finishes the swing). Auto aim off: does nothing. Every OpMode uses this same command.
 */
public class AimCommand extends CommandBase {

    private final TurretSubsystem turret;
    private final LimelightSubsystem limelight;
    private final BooleanSupplier autoAimEnabled;
    private long lastSeenNanos = 0;

    public AimCommand(TurretSubsystem turret, LimelightSubsystem limelight, BooleanSupplier autoAimEnabled) {
        this.turret = turret;
        this.limelight = limelight;
        this.autoAimEnabled = autoAimEnabled;
        addRequirements(turret);
    }

    @Override
    public void initialize() {
        lastSeenNanos = System.nanoTime();
    }

    @Override
    public void execute() {
        if (!autoAimEnabled.getAsBoolean()) return;
        long now = System.nanoTime();

        if (limelight.hasTarget()) {
            lastSeenNanos = now;
            // only once per camera frame: reusing an old tx makes the turret overshoot and wobble.
            // Tiny corrections are skipped, they're mostly noise in where the tags' center is
            if (limelight.isNewFrame() && (Math.abs(limelight.getXOffset()) > Turret.AIM_DEADBAND_DEG
                    || !turret.knowsWhereTagIs())) {
                turret.sawTag(limelight.getXOffset(), limelight.getLatencyMs(), limelight.getDistance());
            }
        }

        if ((now - lastSeenNanos) / 1e9 < Turret.LOST_AFTER_SEC) turret.followTag(); // short dropouts: keep tracking
        else turret.lostTag();
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        turret.stop();
    }
}
