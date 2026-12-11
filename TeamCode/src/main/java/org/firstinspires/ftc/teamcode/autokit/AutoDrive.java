package org.firstinspires.ftc.teamcode.autokit;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.seattlesolvers.solverslib.command.Command;

/**
 * The three things an auto needs from this year's drivetrain
 */
public interface AutoDrive {

    /**
     * Follow the path, giving up after timeoutMs
     */
    Command follow(Path path, long timeoutMs);

    /**
     * The same path at most this fraction of full speed
     */
    Path atSpeed(Path path, double fraction);

    Pose pose();
}
