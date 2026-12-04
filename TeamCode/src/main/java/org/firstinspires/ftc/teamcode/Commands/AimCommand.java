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

    public AimCommand(TurretSubsystem turretSubsystem, LimelightSubsystem limelightSubsystem,
                      BooleanSupplier autoAimEnabled) {
        this.turretSubsystem = turretSubsystem;
        this.limelightSubsystem = limelightSubsystem;
        this.autoAimEnabled = autoAimEnabled;
        addRequirements(turretSubsystem);
    }

    @Override
    public void execute() {
        if (!autoAimEnabled.getAsBoolean()) return;

        // only once per camera frame: reusing an old tx makes the turret overshoot and wobble.
        // Tiny corrections are skipped, they're mostly noise in where the tags' center is
        if (limelightSubsystem.hasTarget() && limelightSubsystem.isNewFrame()
                && (Math.abs(limelightSubsystem.getXOffset()) > Turret.AIM_DEADBAND_DEG
                || !turretSubsystem.knowsWhereTagIs())) {
            turretSubsystem.sawTag(limelightSubsystem.getXOffset(), limelightSubsystem.getLatencyMs());
        }
        turretSubsystem.followTag();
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
