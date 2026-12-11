package org.firstinspires.ftc.teamcode.Commands;

import com.pedropathing.paths.Path;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.Subsystems.DrivetrainSubsystem;
import org.firstinspires.ftc.teamcode.util.StallDetector;

/**
 * Follows a Pedro path and ends when the follower is done, or when the robot's stuck (StallDetector: hit a wall
 * or another robot), so the auto moves on. The drivetrain's periodic() updates the follower.
 */
public class FollowPathCommand extends CommandBase {

    private final DrivetrainSubsystem drive;
    private final Path path;
    private final StallDetector stall;
    private final long timeoutMs;
    private long startNanos;

    public FollowPathCommand(DrivetrainSubsystem drive, Path path) {
        this(drive, path, Long.MAX_VALUE);
    }

    /**
     * Gives up after timeoutMs too. The timeout lives in here and not in .withTimeout(): SolversLib's race
     * group doesn't call end() on a command that finished by itself, so a stall wouldn't stop the drive
     */
    public FollowPathCommand(DrivetrainSubsystem drive, Path path, long timeoutMs) {
        this.drive = drive;
        this.path = path;
        this.timeoutMs = timeoutMs;
        this.stall = new StallDetector(drive.follower());
        addRequirements(drive);
    }

    @Override
    public void initialize() {
        drive.followPath(path);
        stall.reset();
        startNanos = System.nanoTime();
    }

    @Override
    public boolean isFinished() {
        return !drive.isBusy() || stall.stalled() || (System.nanoTime() - startNanos) / 1e6 >= timeoutMs;
    }

    @Override
    public void end(boolean interrupted) {
        if (interrupted || drive.isBusy()) drive.stop(); // gave up (stuck or out of time): stop pushing
    }
}
