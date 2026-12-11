package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.RobotConstants.Auto;

/**
 * Notices when a path can't be finished: the robot has been (nearly) stopped for Auto.STALL_SEC while it's
 * supposed to be driving. That means it hit a wall, a field element or another robot, so the auto should give up
 * on this path and move on instead of pushing for the rest of the match.
 * The first Auto.STALL_GRACE_SEC of a path never counts, the robot is still getting going.
 */
public class StallDetector {

    private final Follower follower;
    private long startNanos;
    private long stoppedSinceNanos;

    public StallDetector(Follower follower) {
        this.follower = follower;
    }

    /**
     * Call when the path starts
     */
    public void reset() {
        startNanos = System.nanoTime();
        stoppedSinceNanos = 0;
    }

    /**
     * Call every loop while following. True once it's been stuck long enough to give up
     */
    public boolean stalled() {
        long now = System.nanoTime();
        if ((now - startNanos) / 1e9 < Auto.STALL_GRACE_SEC) return false;
        Velocity v = follower.velocity();
        boolean stopped = Math.hypot(v.vx, v.vy) < Auto.STALL_SPEED_IN_PER_SEC
                && Math.abs(Math.toDegrees(v.omega)) < Auto.STALL_TURN_DEG_PER_SEC;
        if (!stopped) {
            stoppedSinceNanos = 0;
            return false;
        }
        if (stoppedSinceNanos == 0) stoppedSinceNanos = now;
        return (now - stoppedSinceNanos) / 1e9 >= Auto.STALL_SEC;
    }
}
