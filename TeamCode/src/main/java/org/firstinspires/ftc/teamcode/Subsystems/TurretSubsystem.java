package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConstants.HardwareNames;
import org.firstinspires.ftc.teamcode.RobotConstants.Limelight;
import org.firstinspires.ftc.teamcode.RobotConstants.Turret;
import org.firstinspires.ftc.teamcode.util.Devices;

import java.util.function.DoubleSupplier;

/**
 * Turret, angle from the analog encoder (0 at the clockwise stop, up counterclockwise).
 *
 * Motion profile: the goal can jump (a new tag, a bumper step, swinging around), but the setpoint the
 * turret actually follows moves toward it at no more than MAX_VEL, speeding up and slowing down at
 * MAX_ACCEL. Power = kV * the setpoint's speed (does most of the work) + kP * how far behind the setpoint
 * we are + kS to get past friction - kD * our speed. Once it's there it rests until it's RESTART_DEG off.
 *
 * Tag tracking: each camera frame tells us where the tag is on the FIELD (odometry + gyro heading + turret
 * + tx, and the camera's distance). We keep pointing there as the robot drives and turns, even with the tag
 * out of view. That also handles the gap between the stops: when the tag's direction goes into the gap it
 * waits at the nearer stop, and swings around to the other one once the tag is closer to that side.
 * Lost the tag: stop() and it just stops where it is, unless it's partway through swinging around to the
 * other stop, then it finishes the swing first (the camera can't see during a swing anyway).
 *
 * Checking it on the robot (ChunkMode telemetry):
 *   1. Set Turret.ENABLED = false, turn the turret by hand. "Turret angle" should read about 0 at the
 *      clockwise stop and about 320 at the counterclockwise stop. If not, re-measure the STOP_VOLTS.
 *   2. Set ENABLED back to true. If the turret runs away from its target and slams a hardstop,
 *      flip MOTOR_REVERSED.
 *   3. Tune with gamepad 2 in ChunkMode (see there).
 */
public class TurretSubsystem extends SubsystemBase {

    private final DcMotorEx turretMotor; // null if missing from the config
    private final AnalogInput yawEncoder; // null if missing from the config
    private final DoubleSupplier headingRad;
    private final DoubleSupplier robotX, robotY; // odometry, inches

    // +1 if a bigger encoder angle means clockwise. tx is positive to the right = clockwise
    private static final double DIR = Turret.ENCODER_CLOCKWISE_POSITIVE ? 1.0 : -1.0;

    private double goalAngle; // where we want to end up
    private double goalVel = 0; // how fast the goal's moving (deg/sec), from the robot turning while following the tag
    private double setpoint; // where the profile says we should be right now
    private double setpointVel = 0; // deg/sec
    private long lastNanos = 0;
    private double power = 0;
    private boolean settled = false; // on the goal and resting, see RESTART_DEG
    private double settledGoal = Double.NaN; // the goal when it settled

    // the tag's direction on the field (deg, same frame as the gyro), NaN until we've seen it
    private double tagFieldDeg = Double.NaN;
    // and where it is on the field (odometry inches), NaN if we didn't get a distance
    private double tagX = Double.NaN, tagY = Double.NaN;

    private boolean stopped = false; // lost the tag: power off, until it sees one again
    private boolean wrapping = false; // swinging around past the stops, finish this even if the tag's lost
    private boolean tagInGap = false; // the tag's direction is between the stops, where we can't point
    // how close to its target counts as aimed (the gate waits for it). Auto tightens it
    private double shootToleranceDeg = Turret.SHOOT_TOLERANCE_DEG;

    // the last half second of turret angles and gyro headings. A camera frame is from the past, so it has to
    // be matched with where the turret and robot were when it was taken. Also used for speed
    private static final int HISTORY = 64;
    private final long[] historyNanos = new long[HISTORY];
    private final double[] historyAngle = new double[HISTORY];
    private final double[] historyHeading = new double[HISTORY];
    private final double[] historyX = new double[HISTORY];
    private final double[] historyY = new double[HISTORY];
    private int historyNext = 0;
    private int historyCount = 0;

    // analog speed is measured over this long instead of one loop, one loop's noise looks like big speeds
    private static final double VELOCITY_WINDOW_SEC = 0.06;
    private double analogVelocity = 0;
    private double motorVelocity = 0;
    private boolean motorEncoderSeen = false; // it's read something, so the cable is plugged in
    private double velocity = 0; // the one D uses
    private double headingRate = 0; // deg/sec, counterclockwise positive

    /**
     * @param headingRad robot heading in radians, counterclockwise positive (drivetrain::heading)
     * @param robotX robot position from odometry, inches
     */
    public TurretSubsystem(HardwareMap hardwareMap, DoubleSupplier headingRad, DoubleSupplier robotX, DoubleSupplier robotY) {
        this.headingRad = headingRad;
        this.robotX = robotX;
        this.robotY = robotY;
        turretMotor = Devices.optional(hardwareMap, DcMotorEx.class, HardwareNames.TURRET_MOTOR);
        yawEncoder = Devices.optional(hardwareMap, AnalogInput.class, HardwareNames.TURRET_ENCODER);
        if (turretMotor != null) {
            turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            turretMotor.setDirection(Turret.MOTOR_REVERSED
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
        goalAngle = clamp(getAngle()); // hold where we start instead of swinging somewhere
        setpoint = goalAngle;
    }

    @Override
    public void periodic() {
        double angle = getAngle();
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0 : Math.min((now - lastNanos) / 1e9, 0.1);
        lastNanos = now;

        measureSpeed(angle, now);
        remember(angle, now);

        if (wrapping && Math.abs(goalAngle - angle) <= Turret.TOLERANCE_DEG) wrapping = false;

        if (!Turret.ENABLED || turretMotor == null || yawEncoder == null || stopped) {
            power = 0;
            setpoint = angle; // so it doesn't jump when it comes back
            setpointVel = 0;
            if (turretMotor != null) turretMotor.setPower(0);
            return;
        }

        // the setpoint got way ahead of the turret (stalled, held by hand): start the profile over from here
        if (Math.abs(setpoint - angle) > Turret.PROFILE_RESET_DEG) {
            setpoint = angle;
            setpointVel = velocity;
        }
        stepProfile(dt);

        double goalError = goalAngle - angle;
        boolean profileDone = setpoint == goalAngle && setpointVel == 0;
        if (!settled && profileDone && Math.abs(goalError) <= Turret.TOLERANCE_DEG) {
            settled = true;
            settledGoal = goalAngle;
        } else if (settled && (Math.abs(goalError) > Turret.RESTART_DEG
                || Math.abs(goalAngle - settledGoal) > Turret.TOLERANCE_DEG)) {
            // drifted off, or the goal itself moved (robot turning): the rest is only for holding still
            settled = false;
        }

        if (settled) {
            power = 0; // close enough, rest until it's properly off again
        } else {
            double error = setpoint - angle;
            double pushDirection = setpointVel != 0 ? Math.signum(setpointVel) : Math.signum(error);
            // D is on how fast the turret's actually turning compared to the plan
            power = Turret.kV * setpointVel
                    + Turret.kP * error
                    - Turret.kD * (velocity - setpointVel)
                    + Turret.kS * pushDirection;
            power = Range.clip(power, -Turret.MAX_POWER, Turret.MAX_POWER);
        }
        turretMotor.setPower(power);
    }

    /**
     * Moves the setpoint toward the goal: no faster than MAX_VEL, and slowing down in time to stop on it
     */
    private void stepProfile(double dt) {
        if (dt <= 0) return;
        double distance = goalAngle - setpoint;
        double maxStep = Turret.MAX_ACCEL * dt;
        // keep up with the goal (robot turning), plus catch up: the fastest we can still stop from in the
        // distance left
        double maxVel = Turret.MAX_VEL;
        double wanted = goalVel + Math.signum(distance)
                * Math.min(maxVel, Math.sqrt(2 * Turret.MAX_ACCEL * Math.abs(distance)));
        setpointVel += Range.clip(wanted - setpointVel, -maxStep, maxStep);
        double next = setpoint + setpointVel * dt;
        // caught up (or would go past): ride along with the goal
        if (Math.abs(distance) < 1e-6 || Math.signum(goalAngle - next) != Math.signum(distance)) {
            setpoint = goalAngle;
            setpointVel = goalVel;
        } else {
            setpoint = next;
        }
    }

    private void measureSpeed(double angle, long now) {
        int old = indexAt(now - (long) (VELOCITY_WINDOW_SEC * 1e9));
        if (old >= 0 && now > historyNanos[old]) {
            double sec = (now - historyNanos[old]) / 1e9;
            analogVelocity = (angle - historyAngle[old]) / sec;
            double turned = headingDeg() - historyHeading[old];
            headingRate = (((turned + 180) % 360 + 360) % 360 - 180) / sec;
        }
        if (turretMotor != null) {
            double ticksPerSec = turretMotor.getVelocity();
            if (Math.abs(ticksPerSec) > 5) motorEncoderSeen = true;
            motorVelocity = ticksPerSec * Turret.DEG_PER_MOTOR_TICK;
        }
        velocity = Turret.D_FROM_MOTOR_ENCODER && motorEncoderSeen ? motorVelocity : analogVelocity;
    }

    private void remember(double angle, long now) {
        historyNanos[historyNext] = now;
        historyAngle[historyNext] = angle;
        historyHeading[historyNext] = headingDeg();
        historyX[historyNext] = robotX.getAsDouble();
        historyY[historyNext] = robotY.getAsDouble();
        historyNext = (historyNext + 1) % HISTORY;
        historyCount = Math.min(historyCount + 1, HISTORY);
    }

    /**
     * Go to an encoder angle, clamped to the stops. Stops following the tag until the next sighting
     */
    public void aimAtAngle(double angleDeg) {
        goalAngle = clamp(angleDeg);
        goalVel = 0;
        tagFieldDeg = Double.NaN;
        tagX = tagY = Double.NaN;
        stopped = false;
        wrapping = false;
    }

    /**
     * A camera frame saw the tag. Call once per NEW frame
     * @param txDeg how far right of the crosshair the tag was
     * @param frameAgeMs how old the frame is, so it's matched with where the turret and robot were then
     * @param distanceIn camera to tag, NaN if unknown (then only its direction is remembered)
     */
    public void sawTag(double txDeg, double frameAgeMs, double distanceIn) {
        stopped = false;
        int i = indexAt(System.nanoTime() - (long) (frameAgeMs * 1e6));
        double angleThen = i >= 0 ? historyAngle[i] : getAngle();
        if (!Turret.FOLLOW_WITH_GYRO) {
            // camera only: where the turret was when the frame was taken + tx
            tagFieldDeg = Double.NaN;
            setGoal(wrapToReachable(angleThen + DIR * txDeg));
            goalVel = 0;
            return;
        }
        double headingThen = i >= 0 ? historyHeading[i] : headingDeg();
        double seenDeg = headingThen + turretBearing(angleThen) - txDeg;
        // small changes are jitter: move only part of the way. Big ones are real, take them
        double change = Double.isNaN(tagFieldDeg) ? Double.NaN
                : Math.IEEEremainder(seenDeg - tagFieldDeg, 360);
        boolean smooth = !Double.isNaN(change) && Math.abs(change) < Turret.AIM_SMOOTH_WITHIN_DEG;
        double blend = smooth ? Turret.AIM_SMOOTHING : 1;
        tagFieldDeg = smooth ? tagFieldDeg + change * blend : seenDeg;

        if (Turret.REMEMBER_TAG_POSITION && !Double.isNaN(distanceIn) && i >= 0) {
            // camera position then: the robot plus the camera's offset out along the turret
            double turretDir = Math.toRadians(headingThen + turretBearing(angleThen));
            double camX = historyX[i] + Limelight.CAMERA_FORWARD_IN * Math.cos(turretDir);
            double camY = historyY[i] + Limelight.CAMERA_FORWARD_IN * Math.sin(turretDir);
            double toTag = Math.toRadians(seenDeg);
            double seenX = camX + distanceIn * Math.cos(toTag);
            double seenY = camY + distanceIn * Math.sin(toTag);
            boolean had = !Double.isNaN(tagX);
            tagX = had ? tagX + (seenX - tagX) * blend : seenX;
            tagY = had ? tagY + (seenY - tagY) * blend : seenY;
        } else {
            tagX = tagY = Double.NaN;
        }
    }

    /**
     * The tag's somewhere the turret can't point (between the stops), so it's parked at a stop. Searching
     * won't help, the robot has to turn
     */
    public boolean isTagInGap() {
        return tagInGap && knowsWhereTagIs();
    }

    /**
     * Robot heading in degrees, counterclockwise positive (flipped if GYRO_REVERSED)
     */
    private double headingDeg() {
        double deg = Math.toDegrees(headingRad.getAsDouble());
        return Turret.GYRO_REVERSED ? -deg : deg;
    }

    /**
     * Points at where the tag is on the field, using the gyro for how the robot's turned since. Call every
     * loop. Does nothing until the tag's been seen
     */
    public void followTag() {
        if (!Turret.FOLLOW_WITH_GYRO || Double.isNaN(tagFieldDeg)) return;
        stopped = false;
        double fieldDir = tagFieldDeg;
        if (!Double.isNaN(tagX)) {
            // we know where it is: point at it from where we are now (accounts for driving, not just turning)
            double turretDir = Math.toRadians(headingDeg() + turretBearing(getAngle()));
            double camX = robotX.getAsDouble() + Limelight.CAMERA_FORWARD_IN * Math.cos(turretDir);
            double camY = robotY.getAsDouble() + Limelight.CAMERA_FORWARD_IN * Math.sin(turretDir);
            fieldDir = Math.toDegrees(Math.atan2(tagY - camY, tagX - camX));
        }
        double bearing = fieldDir - headingDeg(); // relative to the robot
        setGoal(wrapToReachable(Turret.FORWARD_ANGLE_DEG + toAngleChange(bearing)));
        // the robot turning moves the goal the other way. Parked at a stop it isn't moving
        boolean atStop = goalAngle <= Turret.MIN_ANGLE_DEG || goalAngle >= Turret.MAX_ANGLE_DEG;
        goalVel = atStop ? 0 : toAngleChange(-headingRate);
    }

    public boolean knowsWhereTagIs() {
        return !Double.isNaN(tagFieldDeg);
    }

    /**
     * Which way the turret points relative to the robot's front, counterclockwise positive
     */
    private static double turretBearing(double angleDeg) {
        return -DIR * (angleDeg - Turret.FORWARD_ANGLE_DEG);
    }

    /**
     * A counterclockwise bearing change as an encoder angle change
     */
    private static double toAngleChange(double bearingDeg) {
        return -DIR * bearingDeg;
    }

    /**
     * The same direction as angleDeg (give or take 360) inside the stops. If it's in the gap between the
     * stops, the nearer stop, with some stickiness so a tag sitting in the gap doesn't swing it back and forth
     */
    private double wrapToReachable(double angleDeg) {
        double min = Turret.MIN_ANGLE_DEG, max = Turret.MAX_ANGLE_DEG;
        double a = min + (((angleDeg - min) % 360) + 360) % 360; // now in [min, min + 360)
        tagInGap = a > max;
        if (a <= max) return a;
        double pastMax = a - max;
        double beforeMin = min + 360 - a;
        boolean atMaxSide = goalAngle > (min + max) / 2;
        if (atMaxSide) return beforeMin + Turret.WRAP_HYSTERESIS_DEG < pastMax ? min : max;
        return pastMax + Turret.WRAP_HYSTERESIS_DEG < beforeMin ? max : min;
    }

    /**
     * The newest history sample at or before this time, the oldest one if they're all newer, -1 if empty
     */
    private int indexAt(long nanos) {
        if (historyCount == 0) return -1;
        int newest = (historyNext - 1 + HISTORY) % HISTORY;
        for (int n = 0; n < historyCount; n++) {
            int i = (newest - n + HISTORY) % HISTORY;
            if (historyNanos[i] <= nanos) return i;
        }
        return (historyNext - historyCount + HISTORY) % HISTORY;
    }

    /**
     * Moves the goal clockwise (negative is counterclockwise)
     */
    public void nudgeClockwise(double deltaDeg) {
        aimAtAngle(goalAngle + DIR * deltaDeg);
    }

    public void aimForward() {
        aimAtAngle(Turret.FORWARD_ANGLE_DEG);
    }

    /**
     * Which way the turret points relative to the robot: 0 straight ahead, positive to the left
     * (counterclockwise), negative to the right. What ShotTuner shows and the autos' setpoints use
     */
    public double getRobotRelativeDeg() {
        return turretBearing(getAngle());
    }

    /**
     * Go to a robot relative angle (0 straight ahead, positive left) and hold it there
     */
    public void aimAtRobotRelative(double deg) {
        aimAtAngle(Turret.FORWARD_ANGLE_DEG + toAngleChange(deg));
    }

    public void holdCurrentAngle() {
        aimAtAngle(getAngle());
    }

    private static double clamp(double angleDeg) {
        return Range.clip(angleDeg, Turret.MIN_ANGLE_DEG, Turret.MAX_ANGLE_DEG);
    }

    public boolean isAtTarget() {
        return Math.abs(goalAngle - getAngle()) <= Turret.TOLERANCE_DEG;
    }

    public boolean isReadyToShoot() {
        return Math.abs(goalAngle - getAngle()) <= shootToleranceDeg;
    }

    /**
     * Null when fine, otherwise why the turret can't run
     */
    public String getFault() {
        if (!Turret.ENABLED) return null;
        if (turretMotor == null || yawEncoder == null) return "missing from config";
        return null;
    }

    public double getAngle() {
        if (yawEncoder == null) return Turret.FORWARD_ANGLE_DEG;
        // 0 at the clockwise stop, ENCODER_RANGE_DEG at the counterclockwise stop
        return (yawEncoder.getVoltage() - Turret.CW_STOP_VOLTS)
                / (Turret.CCW_STOP_VOLTS - Turret.CW_STOP_VOLTS) * Turret.ENCODER_RANGE_DEG;
    }

    public double getTargetAngle() {
        return goalAngle;
    }

    /**
     * Lost the tag: stop where it is (power off). Mid swing-around it finishes the swing first, then stops
     */
    public void lostTag() {
        if (!wrapping) stopped = true;
    }

    /**
     * Within this of its target counts as aimed (default Turret.SHOOT_TOLERANCE_DEG)
     */
    public void setShootTolerance(double deg) {
        shootToleranceDeg = deg;
    }

    /**
     * Stopped because it lost the tag
     */
    public boolean isStopped() {
        return stopped;
    }

    private void setGoal(double angleDeg) {
        // a jump of more than half a turn is a swing around past the stops
        if (Math.abs(angleDeg - goalAngle) > 180) wrapping = true;
        goalAngle = angleDeg;
    }

    public void stop() {
        if (turretMotor != null) turretMotor.setPower(0);
    }

    public void telemetrize(Telemetry telemetry) {
        if (yawEncoder != null) telemetry.addData("Turret encoder (V)", "%.3f", yawEncoder.getVoltage());
        telemetry.addData("Turret robot relative (deg)", "%.1f  (0 ahead, + left)", getRobotRelativeDeg());
        telemetry.addData("Turret angle (deg)", "%.1f", getAngle());
        telemetry.addData("Turret goal / setpoint (deg)", "%.1f / %.1f", goalAngle, setpoint);
        telemetry.addData("Turret power", "%.2f%s", power, settled ? "  (settled)" : "");
        telemetry.addData("Turret speed (deg/s)", "plan %.0f, motor %.0f, analog %.0f%s", setpointVel,
                motorVelocity, analogVelocity,
                !Turret.D_FROM_MOTOR_ENCODER ? "  (D uses analog)"
                        : motorEncoderSeen ? "  (D uses motor)" : "  (motor encoder not seen yet, D uses analog)");
        telemetry.addData("Turret tracking", stopped ? "LOST, stopped" : wrapping ? "swinging around"
                : !Turret.FOLLOW_WITH_GYRO ? "camera only"
                : !knowsWhereTagIs() ? "camera + gyro (no tag seen yet)"
                : !Double.isNaN(tagX) ? String.format("camera + gyro + odometry (tag at %.0f, %.0f)", tagX, tagY)
                : "camera + gyro");
        telemetry.addData("Robot heading (deg)", "%.1f  (turn left, it should go UP)", headingDeg());
        if (!Turret.ENABLED) telemetry.addData("Turret", "DISABLED in RobotConstants");
        if (getFault() != null) telemetry.addData("TURRET OFF", getFault());
    }
}
