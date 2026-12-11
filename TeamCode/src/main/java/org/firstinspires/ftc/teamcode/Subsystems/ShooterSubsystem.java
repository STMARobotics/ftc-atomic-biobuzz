package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConstants.Battery;
import org.firstinspires.ftc.teamcode.RobotConstants.HardwareNames;
import org.firstinspires.ftc.teamcode.RobotConstants.Shooter;
import org.firstinspires.ftc.teamcode.util.Devices;

import java.util.function.DoubleSupplier;

/**
 * The flywheel (its motor's encoder is the rpm) and the turret's feeder (full power whenever the flywheel's on).
 * We do the velocity control ourselves:
 *   power = (kS + (kV + learned) * target) * (12V / battery) + kP * error
 * The feedforward holds speed and scales up as the battery drops; "learned" is an integral that fixes kV
 * being off, so it ends up holding right on target. P only trims. More than BOOST_BELOW_RPM low (spin up,
 * a ball just went through) it's simply full power until it's back. Everything goes by real time, so a slow
 * loop (auto) acts like a fast one (teleop). A big kP with no kV is bang-bang, and that's what made it dip,
 * rocket back up and flicker the gate in auto.
 *
 * Voltage compensation can only take power away on a full battery, it can't add power the motor doesn't have.
 * The most it can reach is about (battery / 12V - kS) / kV rpm: keep the shot table's rpm well under that at a
 * tired battery, or shots come out slow and different from what was tuned on a fresh one.
 *
 * It also counts shots: each ball pulls the rpm down and it recovers after.
 */
public class ShooterSubsystem extends SubsystemBase {

    private final DcMotorEx flywheelMotor;
    // the turret's feeder: full speed any time the flywheel is on, off when it isn't
    private final DcMotorEx feederMotor;
    private double writtenFeeder = Double.NaN;
    private final DoubleSupplier batteryVolts;

    private double targetRPM = 0;
    private double rpm = 0;
    private double power = 0;
    private double writtenPower = Double.NaN;
    private double volts = 12;

    // start from the constants, ShotTuner changes them live
    private double kS = Shooter.kS;
    private double kV = Shooter.kV;
    private double kP = Shooter.kP;
    // learned on top of kV: whatever extra (or less) power per rpm it really takes to hold speed. Static, so
    // what auto learned carries into teleop and the next run starts from it
    private static double kvTrim = 0;
    private long lastNanos = 0;

    // shot counting
    private boolean countingShots = false;
    private boolean dipping = false;
    private double peakRPM = 0;
    private double troughRPM = 0;
    private int shotsFired = 0;

    // auto brakes the flywheel when it stops so it isn't still spinning when we drive off. Teleop coasts:
    // the next volley starts from whatever speed is left, which saves battery
    private boolean brakeWhenStopped = false;
    private boolean braking = false;

    public ShooterSubsystem(HardwareMap hardwareMap, DoubleSupplier batteryVolts) {
        this.batteryVolts = batteryVolts;
        // either can be missing (see Devices). Without the encoder motor there's no rpm, so it can't shoot
        flywheelMotor = Devices.optional(hardwareMap, DcMotorEx.class, HardwareNames.FLYWHEEL_MOTOR);
        feederMotor = Devices.optional(hardwareMap, DcMotorEx.class, HardwareNames.FEEDER_MOTOR);

        // we only need the encoder for reading, the power is ours
        if (flywheelMotor != null) {
            flywheelMotor.setDirection(DcMotorSimple.Direction.FORWARD);
            flywheelMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            flywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        if (feederMotor != null) {
            feederMotor.setDirection(Shooter.FEEDER_REVERSED ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
            feederMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            feederMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
    }

    @Override
    public void periodic() {
        rpm = flywheelMotor == null ? 0 : flywheelMotor.getVelocity() / Shooter.TICKS_PER_REV * 60.0;

        // real time since the last loop: auto's loop is slower than teleop's (it's following a path too), and
        // the control has to act the same either way
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0 : Math.min(0.1, (now - lastNanos) / 1e9);
        lastNanos = now;

        if (targetRPM <= 0) {
            power = 0;
        } else {
            volts = batteryVolts.getAsDouble();
            double voltageScale = volts > 6 ? Battery.NOMINAL_VOLTS / volts : 1.0; // ignore junk readings
            double error = targetRPM - rpm;
            boolean boost = Shooter.BOOST_BELOW_RPM > 0 && canMeasureRpm()
                    && rpm < targetRPM - Shooter.BOOST_BELOW_RPM;
            double feedforward = (kS + (kV + kvTrim) * targetRPM) * voltageScale;
            if (!boost && canMeasureRpm()) {
                // learn the holding power: off target for a while = the feedforward is wrong, fix it slowly.
                // Not while it's pinned at full or zero power pushing the same way (that would just wind up)
                double unclipped = feedforward + kP * error;
                boolean pinned = (error > 0 && unclipped >= 1) || (error < 0 && unclipped <= 0);
                if (!pinned) {
                    kvTrim += Shooter.kI * error * dt / targetRPM / voltageScale;
                    kvTrim = Range.clip(kvTrim, -kV, 0.001); // never a negative kV
                    feedforward = (kS + (kV + kvTrim) * targetRPM) * voltageScale;
                }
            }
            power = boost ? 1 : Range.clip(feedforward + kP * error, 0, 1);
        }

        if (power != writtenPower) {
            writtenPower = power;
            if (flywheelMotor != null) flywheelMotor.setPower(power);
        }
        boolean brake = brakeWhenStopped && targetRPM <= 0;
        if (brake != braking) {
            braking = brake;
            DcMotor.ZeroPowerBehavior b = brake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT;
            if (flywheelMotor != null) flywheelMotor.setZeroPowerBehavior(b);
            if (feederMotor != null) feederMotor.setZeroPowerBehavior(b);
        }
        double feeder = targetRPM > 0 ? Shooter.FEEDER_POWER : 0;
        if (feeder != writtenFeeder) {
            writtenFeeder = feeder;
            if (feederMotor != null) feederMotor.setPower(feeder);
        }

        countShots();
    }

    // a shot is a dip of SHOT_DIP_RPM below the peak, counted once it climbs SHOT_RECOVER_RPM back up
    private void countShots() {
        if (!countingShots) {
            dipping = false;
            peakRPM = rpm;
            return;
        }
        if (!dipping) {
            peakRPM = Math.max(peakRPM, rpm);
            if (rpm < peakRPM - Shooter.SHOT_DIP_RPM) {
                dipping = true;
                troughRPM = rpm;
            }
        } else {
            troughRPM = Math.min(troughRPM, rpm);
            if (rpm > troughRPM + Shooter.SHOT_RECOVER_RPM) {
                shotsFired++;
                dipping = false;
                peakRPM = rpm;
            }
        }
    }

    /**
     * Sets the flywheel to a desired rpm (motor shaft rpm), takes effect on the next periodic()
     */
    public void setRPM(double RPM) {
        targetRPM = RPM;
    }

    /**
     * Cuts power and lets the flywheel coast down
     */
    public void stop() {
        targetRPM = 0;
    }

    /**
     * Only count while balls are actually being fed (gate open), otherwise spin up looks like shots
     */
    public void setCountingShots(boolean on) {
        countingShots = on;
    }

    /**
     * true: the flywheel and feeder brake to a stop when the shooter stops (auto). false: they coast (teleop)
     */
    public void setBrakeWhenStopped(boolean on) {
        brakeWhenStopped = on;
    }

    public void resetShotCount() {
        shotsFired = 0;
    }

    public int getShotsFired() {
        return shotsFired;
    }

    public void setGains(double kS, double kV, double kP) {
        this.kS = kS;
        this.kV = kV;
        this.kP = kP;
    }

    public double getKS() {
        return kS;
    }

    public double getKV() {
        return kV;
    }

    public double getKP() {
        return kP;
    }

    /**
     * kV plus what it's learned: copy this into Shooter.kV once it's settled
     */
    public double getLearnedKV() {
        return kV + kvTrim;
    }

    /**
     * Within SHOOT_DEADBAND_RPM of the target: the only time the gate opens (ShootCommand and ShotTuner)
     */
    public boolean isAtSpeed() {
        return targetRPM > 0 && canMeasureRpm() && Math.abs(rpm - targetRPM) <= Shooter.SHOOT_DEADBAND_RPM;
    }

    public double getRPM() {
        return rpm;
    }

    /**
     * False when the encoder motor is missing, then rpm reads 0 and it never shoots
     */
    public boolean canMeasureRpm() {
        return flywheelMotor != null;
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    /**
     * About the fastest the flywheel can go on the battery right now (where the feedforward hits full power)
     */
    public double maxReachableRPM() {
        double kv = kV + kvTrim;
        if (kv <= 0 || volts <= 6) return Double.NaN;
        return (volts / Battery.NOMINAL_VOLTS - kS) / kv;
    }

    public void telemetrize(Telemetry telemetry) {
        telemetry.addData("Flywheel RPM", "%.0f / %.0f", rpm, targetRPM);
        telemetry.addData("Flywheel power", "%.2f%s", power, power >= 1 ? "  (FULL)" : "");
        double max = maxReachableRPM();
        if (!Double.isNaN(max)) {
            telemetry.addData("Flywheel can reach", "about %.0f rpm at %.1f V%s", max, volts,
                    targetRPM > 0.95 * max ? "  TARGET TOO HIGH for this battery" : "");
        }
        telemetry.addData("Flywheel kV learned", "%.6f  (copy into Shooter.kV once it's steady)", getLearnedKV());
        telemetry.addData("Feeder", targetRPM > 0 ? "on" : "off");
        telemetry.addData("Flywheel in deadband (gate allowed)", isAtSpeed());
        telemetry.addData("Shots fired", shotsFired);
    }
}
