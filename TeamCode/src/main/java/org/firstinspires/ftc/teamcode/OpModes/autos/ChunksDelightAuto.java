package org.firstinspires.ftc.teamcode.OpModes.autos;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static org.firstinspires.ftc.teamcode.util.SmartFollow.follow; // gives up on a path when stuck
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.util.Devices;
import com.pedropathing.paths.interpolator.Interpolator;

@Disabled // replaced by the web editor version (assets/auto/autos). Delete this line to get the Java one back
@Autonomous(name = "Chunks Delight", group = "Autonomous")
public class ChunksDelightAuto extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(54.567, 8.2124, 180);
    private final Pose poststartgrab = poseFactory.of(10, 8.3, 180); // kept at 10, 9.39 is in the wall
    private final Pose crossmapsnipe = poseFactory.of(46.6386, 127, 90);
    private final Pose crossmapsnipeControl1 = poseFactory.of(28.3843, 101.6878, 0);
    private final Pose crossmapsnipeSegment1Start = poseFactory.of(46.6386, 127, 180);
    private final Pose crossmapsnipeSegment1End = poseFactory.of(46.6386, 127, 90);
    private final Pose crossmapsnipeSegment3Start = poseFactory.of(46.6386, 127, 69.7581);
    private final Pose crossmapsnipeSegment3End = poseFactory.of(46.6386, 127, 90);
    private final Pose crossmapsnipe20 = poseFactory.of(18.7467, 46.8716, -180);
    private final Pose crossmapsnipe20Segment1Start = poseFactory.of(18.7467, 46.8716, 90);
    private final Pose crossmapsnipe20Segment1End = poseFactory.of(18.7467, 46.8716, -113);
    private final Pose crossmapsnipe20Segment3Start = poseFactory.of(18.7467, 46.8716, -109.1925);
    private final Pose crossmapsnipe20Segment3End = poseFactory.of(18.7467, 46.8716, 180);
    private final Pose epicparkmaneuverStart = poseFactory.of(18.7467, 46.8716, 180);
    private final Pose epicparkmaneuver = poseFactory.of(11.3997, 88.5771, 0);
    private final Pose epicparkmaneuverControl1 = poseFactory.of(21.5794, 69.5303, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, poststartgrab()),
                follow(follower, crossmapsnipe()),
                follow(follower, crossmapsnipe20()),
                follow(follower, epicparkmaneuver())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.createFollower(hardwareMap);
        follower.setPose(start);
        follower.update();

        // intake and flower stowed in init, like every other OpMode
        Servo pivot = Devices.optional(hardwareMap, Servo.class, RobotConstants.HardwareNames.PIVOT_SERVO);
        Servo flower = Devices.optional(hardwareMap, Servo.class, RobotConstants.HardwareNames.FLOWER_SERVO);
        if (pivot != null) pivot.setPosition(RobotConstants.IntakePivot.FULLY_STOWED);
        if (flower != null) flower.setPosition(RobotConstants.Flower.STOWED);

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path poststartgrab() {
        return Paths.line(start, poststartgrab).linear(start, poststartgrab);
    }

    public Path crossmapsnipe() {
        return Paths.curve(poststartgrab, crossmapsnipeControl1, crossmapsnipe).heading(Interpolator.piecewise().until(0.1834, Interpolator.linear(crossmapsnipeSegment1Start, crossmapsnipeSegment1End)).until(0.7532, Interpolator.tangent).until(1, Interpolator.linear(crossmapsnipeSegment3Start, crossmapsnipeSegment3End)));
    }

    public Path crossmapsnipe20() {
        return Paths.line(crossmapsnipe, crossmapsnipe20).heading(Interpolator.piecewise().until(0.2841, Interpolator.linear(crossmapsnipe20Segment1Start, crossmapsnipe20Segment1End)).until(0.7, Interpolator.tangent).until(1, Interpolator.linear(crossmapsnipe20Segment3Start, crossmapsnipe20Segment3End)));
    }

    public Path epicparkmaneuver() {
        return Paths.curve(epicparkmaneuverStart, epicparkmaneuverControl1, epicparkmaneuver).linear(epicparkmaneuverStart, epicparkmaneuver);
    }
}
