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
 * Two flywheel motors on one shaft. We do the velocity control ourselves off the first motor's
 * encoder and give both motors the exact same power so they never fight:
 *   power = (kS + kV * target) * (12V / battery) + kP * error
 * The feedforward gets it close and scales up as the battery drops, P cleans up the rest. More than
 * BOOST_BELOW_RPM low (spin up, a ball just went through) it's simply full power until it's back.
 *
 * Voltage compensation can only take power away on a full battery, it can't add power the motor doesn't have.
 * The most it can reach is about (battery / 12V - kS) / kV rpm: keep the shot table's rpm well under that at a
 * tired battery, or shots come out slow and different from what was tuned on a fresh one.
 *
 * It also counts shots: each ball pulls the rpm down and it recovers after.
 */
public class ShooterSubsystem extends SubsystemBase {

    private final DcMotorEx flywheelMotor;
    private final DcMotorEx flywheelMotor2;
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

    // shot counting
    private boolean countingShots = false;
    private boolean dipping = false;
    private double peakRPM = 0;
    private double troughRPM = 0;
    private int shotsFired = 0;

    public ShooterSubsystem(HardwareMap hardwareMap, DoubleSupplier batteryVolts) {
        this.batteryVolts = batteryVolts;
        // either can be missing (see Devices). Without the encoder motor there's no rpm, so it can't shoot
        flywheelMotor = Devices.optional(hardwareMap, DcMotorEx.class, HardwareNames.FLYWHEEL_MOTOR);
        flywheelMotor2 = Devices.optional(hardwareMap, DcMotorEx.class, HardwareNames.FLYWHEEL_MOTOR_2);

        // we only need the encoder for reading, the power is ours
        if (flywheelMotor != null) {
            flywheelMotor.setDirection(DcMotorSimple.Direction.FORWARD);
            flywheelMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            flywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        if (flywheelMotor2 != null) {
            flywheelMotor2.setDirection(DcMotor.Direction.REVERSE);
            flywheelMotor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            flywheelMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
    }

    @Override
    public void periodic() {
        rpm = flywheelMotor == null ? 0 : flywheelMotor.getVelocity() / Shooter.TICKS_PER_REV * 60.0;

        if (targetRPM <= 0) {
            power = 0;
        } else {
            volts = batteryVolts.getAsDouble();
            double voltageScale = volts > 6 ? Battery.NOMINAL_VOLTS / volts : 1.0; // ignore junk readings
            double feedforward = (kS + kV * targetRPM) * voltageScale;
            boolean boost = Shooter.BOOST_BELOW_RPM > 0 && canMeasureRpm()
                    && rpm < targetRPM - Shooter.BOOST_BELOW_RPM;
            power = boost ? 1 : Range.clip(feedforward + kP * (targetRPM - rpm), 0, 1);
        }

        if (power != writtenPower) {
            writtenPower = power;
            if (flywheelMotor != null) flywheelMotor.setPower(power);
            if (flywheelMotor2 != null) flywheelMotor2.setPower(power);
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

    public boolean isReady() {
        return targetRPM > 0 && Math.abs(rpm - targetRPM) <= Shooter.READY_TOLERANCE_RPM;
    }

    public double getRPM() {
        return rpm;
    }

    /**
     * False when the encoder motor is missing, then rpm reads 0 and shooting falls back to timing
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
        if (kV <= 0 || volts <= 6) return Double.NaN;
        return (volts / Battery.NOMINAL_VOLTS - kS) / kV;
    }

    public void telemetrize(Telemetry telemetry) {
        telemetry.addData("Flywheel RPM", "%.0f / %.0f", rpm, targetRPM);
        telemetry.addData("Flywheel power", "%.2f%s", power, power >= 1 ? "  (FULL)" : "");
        double max = maxReachableRPM();
        if (!Double.isNaN(max)) {
            telemetry.addData("Flywheel can reach", "about %.0f rpm at %.1f V%s", max, volts,
                    targetRPM > 0.95 * max ? "  TARGET TOO HIGH for this battery" : "");
        }
        telemetry.addData("Flywheel ready", isReady());
        telemetry.addData("Shots fired", shotsFired);
    }
}
