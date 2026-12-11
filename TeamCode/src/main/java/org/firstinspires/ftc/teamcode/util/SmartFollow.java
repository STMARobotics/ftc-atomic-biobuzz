package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.paths.Path;

/**
 * Drop-in for Ivy's PedroCommands.follow (what visualizer.pedropathing.com's Java export uses) that also gives up
 * on a path when the robot's stuck (see StallDetector). In an exported auto change one import:
 *     import static com.pedropathing.ivy.pedro.PedroCommands.follow;
 * to
 *     import static org.firstinspires.ftc.teamcode.util.SmartFollow.follow;
 */
public final class SmartFollow {

    private SmartFollow() {}

    public static CommandBuilder follow(Follower follower, Path path) {
        StallDetector stall = new StallDetector(follower);
        return new CommandBuilder()
                .setStart(() -> {
                    follower.follow(path);
                    stall.reset();
                })
                .setDone(() -> follower.atParametricEnd() || stall.stalled())
                .setEnd(how -> {
                    // gave up (stuck): stop pushing and hold here until the next path takes over
                    if (!follower.atParametricEnd()) follower.hold(follower.pose());
                });
    }
}
