package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.Iterator;
import java.util.Map;

/**
 * Wraps Pedro's drivetrain so path following drives the same on a full battery as on a tired one.
 * Pedro has no voltage compensation of its own: power 0.8 on 14V goes noticeably faster than 0.8 on 12V.
 * This scales path-following power by NOMINAL_VOLTS / battery, so the robot always acts like it's on
 * NOMINAL_VOLTS. Below that it can't add power that isn't there, so it just runs at full.
 *
 * Driver control (manual) isn't scaled, drivers get the full battery.
 * The Foresight tuner uses this too, so re-run it once after turning this on (the speeds it measured
 * before were at whatever the battery happened to be).
 */
public class VoltageCompensatedDrivetrain implements Drivetrain {

    // TUNE: pick a voltage the battery stays above for a whole match, the robot acts like this all the time
    public static final double NOMINAL_VOLTS = 12.0;
    public static final boolean ENABLED = true;

    private static final double READ_INTERVAL_MS = 100;

    private final Drivetrain drivetrain;
    private final VoltageSensor battery;
    private double volts = NOMINAL_VOLTS;
    private long lastReadNanos = 0;

    public VoltageCompensatedDrivetrain(HardwareMap hardwareMap, Drivetrain drivetrain) {
        this.drivetrain = drivetrain;
        Iterator<VoltageSensor> sensors = hardwareMap.voltageSensor.iterator();
        battery = sensors.hasNext() ? sensors.next() : null;
    }

    private double scale() {
        if (!ENABLED || battery == null) return 1.0;
        long now = System.nanoTime();
        if ((now - lastReadNanos) / 1e6 >= READ_INTERVAL_MS) {
            lastReadNanos = now;
            double read = battery.getVoltage();
            if (read > 1) volts += 0.5 * (read - volts); // smooth out the sag spikes a bit
        }
        return Math.min(1.0, NOMINAL_VOLTS / volts);
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {
        if (!manual) {
            double k = scale();
            powers = new DrivePowers(powers.forward() * k, powers.strafe() * k, powers.turn() * k);
        }
        drivetrain.drive(powers, manual);
    }

    @Override
    public double maxScaling(DrivePowers current, DrivePowers delta) {
        return drivetrain.maxScaling(current, delta);
    }

    @Override
    public void stop() {
        drivetrain.stop();
    }

    @Override
    public void stop(boolean brake) {
        drivetrain.stop(brake);
    }

    @Override
    public Map<String, Object> debug() {
        Map<String, Object> map = drivetrain.debug();
        map.put("batteryVolts", volts);
        map.put("voltageScale", scale());
        return map;
    }

    @Override
    public double interpolateAcceleration(double xRadius, double yRadius, double theta) {
        return drivetrain.interpolateAcceleration(xRadius, yRadius, theta);
    }

    @Override
    public double interpolateVelocity(double xRadius, double yRadius, double theta) {
        return drivetrain.interpolateVelocity(xRadius, yRadius, theta);
    }
}
