package org.firstinspires.ftc.teamcode.OpModes.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.seattlesolvers.solverslib.command.Command;

import org.firstinspires.ftc.teamcode.OpModes.PathAuto;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * Shoot the preloads, grab by the wall, cross the map, shoot 8 off the flower, park.
 * Drawn for red (CrossMapRedAuto runs it as drawn), CrossMapBlueAuto turns it around for blue.
 * No camera aiming: the preloads and the flower each have a fixed Shot, found with ShotTuner on that spot.
 */
public abstract class CrossMapAuto extends PathAuto {

    // TUNE
    static final int PRELOADS = 4;
    static final long PRELOAD_TIMEOUT_MS = 5000;
    static final double GRAB_SPEED = 0.4;        // fraction of full speed driving into the first grab
    static final long GRAB_WAIT_MS = 3000;        // sits at the wall intaking this long
    static final double FLOWER_DOWN_IN = 40;     // flower goes down when the robot is this close to the flower spot
    static final double STRAIGHT_IN = 14;        // the last this many inches are dead straight into the flower.
                                                 // Smaller = the slide over to line up happens later (higher y)
    static final int FLOWER_SHOTS = 8;           // 4 in the robot + 4 off the flower
    static final long FLOWER_TIMEOUT_MS = 12000;
    static final long FLOWER_EMPTY_MS = 4000;    // balls come off the flower with gaps, wait longer before calling it empty
    // turret (ShotTuner's "Turret robot relative", 0 ahead, + left), rpm, pollen hood, nectar hood.
    // TUNE both with ShotTuner parked on the spot. The turret numbers here are only a guess from the field drawing
    static final Shot PRELOAD_SHOT = new Shot(70.2, 4100, 0.72, 0.00); // right where we start
    static final Shot FLOWER_SHOT = new Shot(17, 4100, 0.73, 0.00);  // average a few auto runs for the turret
    static final double TURRET_CROSSING_DEG = 0; // straight ahead from after the preloads until the flower comes down
    static final double STOW_AT_FRACTION = 0.5;  // how far along the park path the flower and intake come up
    // the spots (red, inches). Other autos shoot from these too, with the same Shots
    static final double START_X = 38.4496, START_Y = 8.7594;      // preloads, heading 180
    static final double GRAB_X = 13, GRAB_Y = 8.7463;              // by the wall, heading 180
    static final double FLOWER_X = 40.5338, FLOWER_Y = 126.5;      // x was 46.5, 6 in toward the wall for the shot. Heading 90

    protected CrossMapAuto(Alliance alliance) {
        super(alliance);
    }

    @Override
    protected Pose startingPose() {
        return pose(START_X, START_Y, 180);
    }

    @Override
    protected Command routine() {
        Pose start = startingPose();
        Pose grab = pose(GRAB_X, GRAB_Y, 180);
        Pose backedOut = pose(28, 8.733, 180);
        Pose runStart = pose(26, 30, 90);
        // the flower approach: up the field, slide over to straight below the flower, then dead straight in
        // facing it (head on, not a sideways swipe). The S-curve's control points sit straight above runEnd and
        // straight below lineUp, so the robot is already driving +y at both ends of it, no jerk at the joints
        double flowerX = FLOWER_X, flowerY = FLOWER_Y;
        double lineUpY = flowerY - STRAIGHT_IN;
        Pose runEnd = pose(26, lineUpY - 18, 90);
        Pose sideStep1 = pose(26, lineUpY - 9, 90);      // control point
        Pose sideStep2 = pose(flowerX, lineUpY - 9, 90); // control point
        Pose lineUp = pose(flowerX, lineUpY, 90);
        Pose flower = pose(flowerX, flowerY, 90);
        Pose park = pose(10, 125, 0);

        Path toGrab = Paths.line(start, grab).linear(start, grab);
        Path toFlower = Paths.path(                                              // one path, no stops
                Paths.curve(grab, backedOut, runStart).linear(grab, runStart),     // backs out turning 180 -> 90
                Paths.line(runStart, runEnd).linear(runStart, runEnd),             // straight up the field
                Paths.curve(runEnd, sideStep1, sideStep2, lineUp).linear(runEnd, lineUp), // slides over, still going up
                Paths.line(lineUp, flower).linear(lineUp, flower));                // straight into the flower
        Path toPark = Paths.line(flower, park).linear(flower, park);

        return sequence(
                // 1. preloads, right where we start
                shoot(PRELOAD_SHOT, PRELOADS, PRELOAD_TIMEOUT_MS),
                aimTurret(TURRET_CROSSING_DEG),

                // 2. intake down and on, drive to the wall, sit there grabbing
                intakeOn(),
                follow(toGrab, GRAB_SPEED),
                waitMs(GRAB_WAIT_MS),
                intakeOff(),

                // 3. across the map. Lining up at the flower: flower comes down and the turret swings to the
                // flower shot's angle, so it's there when we arrive
                followWithin(toFlower, FLOWER_DOWN_IN, () -> {
                    robot.turret.aimAtRobotRelative(FLOWER_SHOT.turretDeg);
                    robot.intake.setFlowerWanted(true);
                }),

                // 4. shoot 8: the 4 we have, intaking the 4 off the flower while shooting
                intakeOn(),
                shoot(FLOWER_SHOT, FLOWER_SHOTS, FLOWER_TIMEOUT_MS, FLOWER_EMPTY_MS),

                // 5. park, flower and intake come up partway there
                aimTurret(TURRET_CROSSING_DEG),
                followAndAt(toPark, STOW_AT_FRACTION, () -> {
                    robot.intake.setFlowerWanted(false);
                    robot.intake.setIntaking(false);
                }));
    }
}
