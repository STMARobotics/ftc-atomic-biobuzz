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
 * Tag tracking: each camera frame tells us which way the tag is on the FIELD (gyro heading + turret +
 * tx). We keep pointing that way using the gyro as the robot turns, even with the tag out of view. That
 * also handles the gap between the stops: when the tag's direction goes into the gap it waits at the nearer
 * stop, and swings around to the other one once the tag is closer to that side.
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

    // +1 if a bigger encoder angle means clockwise. tx is positive to the right = clockwise
    private static final double DIR = Turret.ENCODER_CLOCKWISE_POSITIVE ? 1.0 : -1.0;

    private double goalAngle; // where we want to end up
    private double setpoint; // where the profile says we should be right now
    private double setpointVel = 0; // deg/sec
    private long lastNanos = 0;
    private double power = 0;
    private boolean settled = false; // on the goal and resting, see RESTART_DEG

    // the tag's direction on the field (deg, same frame as the gyro), NaN until we've seen it
    private double tagFieldDeg = Double.NaN;

    // the last half second of turret angles and gyro headings. A camera frame is from the past, so it has to
    // be matched with where the turret and robot were when it was taken. Also used for speed
    private static final int HISTORY = 64;
    private final long[] historyNanos = new long[HISTORY];
    private final double[] historyAngle = new double[HISTORY];
    private final double[] historyHeading = new double[HISTORY];
    private int historyNext = 0;
    private int historyCount = 0;

    // analog speed is measured over this long instead of one loop, one loop's noise looks like big speeds
    private static final double VELOCITY_WINDOW_SEC = 0.06;
    private double analogVelocity = 0;
    private double motorVelocity = 0;
    private boolean motorEncoderSeen = false; // it's read something, so the cable is plugged in
    private double velocity = 0; // the one D uses

    /**
     * @param headingRad robot heading in radians, counterclockwise positive (drivetrain::heading)
     */
    public TurretSubsystem(HardwareMap hardwareMap, DoubleSupplier headingRad) {
        this.headingRad = headingRad;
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

        if (!Turret.ENABLED || turretMotor == null || yawEncoder == null) {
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
        if (profileDone && Math.abs(goalError) <= Turret.TOLERANCE_DEG) settled = true;
        else if (Math.abs(goalError) > Turret.RESTART_DEG) settled = false;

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
        // fastest speed we can still stop from in the distance left
        double wanted = Math.signum(distance)
                * Math.min(Turret.MAX_VEL, Math.sqrt(2 * Turret.MAX_ACCEL * Math.abs(distance)));
        setpointVel += Range.clip(wanted - setpointVel, -maxStep, maxStep);
        double next = setpoint + setpointVel * dt;
        // got there (or would go past): stop on it
        if (Math.abs(distance) < 1e-6 || Math.signum(goalAngle - next) != Math.signum(distance)) {
            setpoint = goalAngle;
            setpointVel = 0;
        } else {
            setpoint = next;
        }
    }

    private void measureSpeed(double angle, long now) {
        int old = indexAt(now - (long) (VELOCITY_WINDOW_SEC * 1e9));
        if (old >= 0 && now > historyNanos[old]) {
            analogVelocity = (angle - historyAngle[old]) / ((now - historyNanos[old]) / 1e9);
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
        historyHeading[historyNext] = Math.toDegrees(headingRad.getAsDouble());
        historyNext = (historyNext + 1) % HISTORY;
        historyCount = Math.min(historyCount + 1, HISTORY);
    }

    /**
     * Go to an encoder angle, clamped to the stops. Stops following the tag until the next sighting
     */
    public void aimAtAngle(double angleDeg) {
        goalAngle = clamp(angleDeg);
        tagFieldDeg = Double.NaN;
    }

    /**
     * A camera frame saw the tag. Call once per NEW frame
     * @param txDeg how far right of the crosshair the tag was
     * @param frameAgeMs how old the frame is, so it's matched with where the turret and robot were then
     */
    public void sawTag(double txDeg, double frameAgeMs) {
        int i = indexAt(System.nanoTime() - (long) (frameAgeMs * 1e6));
        double angleThen = i >= 0 ? historyAngle[i] : getAngle();
        double headingThen = i >= 0 ? historyHeading[i] : Math.toDegrees(headingRad.getAsDouble());
        tagFieldDeg = headingThen + turretBearing(angleThen) - txDeg;
    }

    /**
     * Points at where the tag is on the field, using the gyro for how the robot's turned since. Call every
     * loop. Does nothing until the tag's been seen
     */
    public void followTag() {
        if (Double.isNaN(tagFieldDeg)) return;
        double bearing = tagFieldDeg - Math.toDegrees(headingRad.getAsDouble()); // relative to the robot
        goalAngle = wrapToReachable(Turret.FORWARD_ANGLE_DEG + toAngleChange(bearing));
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
        return Math.abs(goalAngle - getAngle()) <= Turret.SHOOT_TOLERANCE_DEG;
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

    public void telemetrize(Telemetry telemetry) {
        if (yawEncoder != null) telemetry.addData("Turret encoder (V)", "%.3f", yawEncoder.getVoltage());
        telemetry.addData("Turret angle (deg)", "%.1f", getAngle());
        telemetry.addData("Turret goal / setpoint (deg)", "%.1f / %.1f", goalAngle, setpoint);
        telemetry.addData("Turret power", "%.2f%s", power, settled ? "  (settled)" : "");
        telemetry.addData("Turret speed (deg/s)", "plan %.0f, motor %.0f, analog %.0f%s", setpointVel,
                motorVelocity, analogVelocity,
                !Turret.D_FROM_MOTOR_ENCODER ? "  (D uses analog)"
                        : motorEncoderSeen ? "  (D uses motor)" : "  (motor encoder not seen yet, D uses analog)");
        telemetry.addData("Turret following tag", knowsWhereTagIs());
        if (!Turret.ENABLED) telemetry.addData("Turret", "DISABLED in RobotConstants");
        if (getFault() != null) telemetry.addData("TURRET OFF", getFault());
    }
}
