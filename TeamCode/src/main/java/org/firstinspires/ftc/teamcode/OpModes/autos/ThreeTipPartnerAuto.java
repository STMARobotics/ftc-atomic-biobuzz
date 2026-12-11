package org.firstinspires.ftc.teamcode.OpModes.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.seattlesolvers.solverslib.command.Command;

import org.firstinspires.ftc.teamcode.OpModes.PathAuto;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * "3 Tip Partner" (3 Tip Partner.pp): flower, wait for the Hive to tip, shoot 8. Cross to the alliance flower
 * and intake. Back to Cross Map's start spot, wait for the tip, shoot. Grab by the wall, back, shoot. Park.
 *
 * Shoots from Cross Map's spots with Cross Map's Shots (CrossMapAuto.FLOWER_SHOT / PRELOAD_SHOT), so tuning
 * those tunes this. The camera never aims: the turret goes to the shot's angle and the camera only watches
 * for the Hive tipping (WaitForHiveTipCommand). Drawn for red, ThreeTipPartnerBlueAuto turns it around.
 */
public abstract class ThreeTipPartnerAuto extends PathAuto {

    // TUNE
    // where this auto stops at the first flower, inches in x from Cross Map's flower spot (+ = toward our start).
    // It came in ~6 in past it coming from this side. Cross Map itself is untouched
    static final double FLOWER_X_SHIFT = 6;
    static final double MOVE_OUT_IN = 8;          // flower and intake go down once we're this far off the start
    static final double INTO_FLOWER_SPEED = 0.2;  // fraction of full speed for the last straight into the first flower
    static final double FLOWER_SLIDE_SPEED = 0.5; // fraction of full speed for the sideways slide over to the first
                                                  // flower. Full speed slid a robot width past it in x and came back
    static final long TIP_WAIT_MS = 5000;         // longest it waits for the Hive to tip, then shoots anyway
    static final long OTHER_FLOWER_MS = 2000;     // sits at the alliance flower intaking this long
    static final double LEAVE_FLOWER_IN = 6;      // flower comes up this far into driving away from a flower

    protected ThreeTipPartnerAuto(Alliance alliance) {
        super(alliance);
    }

    @Override
    protected Pose startingPose() {
        return pose(61.822, 131.9496, 90);
    }

    @Override
    protected Command routine() {
        Pose start = startingPose();
        // scoring-side flower: Cross Map's flower spot, the last STRAIGHT_IN dead straight in (head on)
        double lineUpY = CrossMapAuto.FLOWER_Y - CrossMapAuto.STRAIGHT_IN;
        double flowerX = CrossMapAuto.FLOWER_X + FLOWER_X_SHIFT;
        Pose dip = pose(59.6426, 107.6325, 90);                                 // the drawing's control point
        Pose belowLineUp = pose(flowerX, lineUpY - 9, 90);        // control point: arrive going +y
        Pose lineUp = pose(flowerX, lineUpY, 90);
        Pose flower = pose(flowerX, CrossMapAuto.FLOWER_Y, 90);
        // across to the alliance flower
        Pose leave = pose(28.8991, 110.3649, 90);
        Pose turnSpot = pose(29, 46, 180);
        Pose otherFlower = pose(16.4535, 46.0276, 180);
        // Cross Map's start, the grab by the wall, park
        Pose shootSpot = pose(CrossMapAuto.START_X, CrossMapAuto.START_Y, 180);
        Pose grab = pose(CrossMapAuto.GRAB_X, CrossMapAuto.GRAB_Y, 180);
        Pose parkLane = pose(29, 124, 90);
        Pose park = pose(12, 124, 0);

        Path toFlower = Paths.path(
                slow(Paths.curve(start, dip, belowLineUp, lineUp).linear(start, lineUp), FLOWER_SLIDE_SPEED),
                slow(Paths.line(lineUp, flower).linear(lineUp, flower), INTO_FLOWER_SPEED)); // head on, gently
        Path toTurnSpot = Paths.path(
                Paths.line(flower, leave).linear(flower, leave),
                Paths.line(leave, turnSpot).linear(leave, turnSpot)); // turns 90 -> 180 on the way down
        Path toOtherFlower = Paths.line(turnSpot, otherFlower).linear(turnSpot, otherFlower);
        Path toShootSpot = Paths.path(
                Paths.line(otherFlower, turnSpot).linear(otherFlower, turnSpot),
                Paths.line(turnSpot, shootSpot).linear(turnSpot, shootSpot));
        Path toGrab = Paths.line(shootSpot, grab).linear(shootSpot, grab);
        Path backToShoot = Paths.line(grab, shootSpot).linear(grab, shootSpot);
        Path toPark = Paths.path(
                Paths.line(shootSpot, parkLane).linear(shootSpot, parkLane),
                Paths.line(parkLane, park).linear(parkLane, park));

        return sequence(
                // 1. out to the scoring-side flower, flower and intake down once we're off the wall. Turret
                // goes to the flower shot's angle now: that's where the camera watches the Hive from
                aimTurret(CrossMapAuto.FLOWER_SHOT.turretDeg),
                followAfter(toFlower, MOVE_OUT_IN, () -> robot.intake.setFlowerWanted(true)),

                // 2. nothing running until the Hive tips, then shoot 8 (intaking the flower's while shooting)
                waitForHiveTip(TIP_WAIT_MS),
                intakeOn(),
                shoot(CrossMapAuto.FLOWER_SHOT, CrossMapAuto.FLOWER_SHOTS,
                        CrossMapAuto.FLOWER_TIMEOUT_MS, CrossMapAuto.FLOWER_EMPTY_MS),

                // 3. across to the alliance flower: flower and intake up leaving, down and intaking on the way in
                aimTurret(CrossMapAuto.TURRET_CROSSING_DEG),
                followAfter(toTurnSpot, LEAVE_FLOWER_IN, () -> {
                    robot.intake.setFlowerWanted(false);
                    robot.intake.setIntaking(false);
                }),
                intakeOn(),
                followAfter(toOtherFlower, 0, () -> robot.intake.setFlowerWanted(true)),
                waitMs(OTHER_FLOWER_MS),

                // 4. to Cross Map's start: flower up leaving, turret to the preload shot's angle. Wait for the
                // tip, shoot
                aimTurret(CrossMapAuto.PRELOAD_SHOT.turretDeg),
                followAfter(toShootSpot, LEAVE_FLOWER_IN, () -> {
                    robot.intake.setFlowerWanted(false);
                    robot.intake.setIntaking(false);
                }),
                waitForHiveTip(TIP_WAIT_MS),
                shoot(CrossMapAuto.PRELOAD_SHOT, CrossMapAuto.PRELOADS, CrossMapAuto.PRELOAD_TIMEOUT_MS),

                // 5. Cross Map's grab, back, shoot again (no waiting for a tip this time)
                intakeOn(),
                follow(toGrab, CrossMapAuto.GRAB_SPEED),
                waitMs(CrossMapAuto.GRAB_WAIT_MS),
                intakeOff(),
                follow(backToShoot),
                shoot(CrossMapAuto.PRELOAD_SHOT, CrossMapAuto.PRELOADS, CrossMapAuto.PRELOAD_TIMEOUT_MS),

                // 6. park
                aimTurret(CrossMapAuto.TURRET_CROSSING_DEG),
                follow(toPark));
    }
}
