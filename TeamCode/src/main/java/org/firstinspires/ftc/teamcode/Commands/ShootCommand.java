package org.firstinspires.ftc.teamcode.Commands;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.RobotConstants.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterGateSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterSubsystem;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/**
 * Spins the flywheel up and feeds balls, one rule for the gate:
 *   open only while the flywheel is within Shooter.SHOOT_DEADBAND_RPM of the target, the intake is down,
 *   and the aim is ready (or AIM_WAIT_MS has passed, a camera that can't see shouldn't cost the match).
 * Anything else closes it. So every ball goes out at the right speed: after each ball's dip the gate
 * waits for the flywheel to come back. ShotTuner uses the same rule.
 * Runs until cancelled (teleop: let go of RT). Auto: finishWhen(...).
 */
public class ShootCommand extends CommandBase {

    public enum Status { IDLE, SPINNING_UP, WAITING_FOR_AIM, SHOOTING }

    private final ShooterSubsystem shooter;
    private final ShooterGateSubsystem gate;
    private final IntakeSubsystem intake;
    private final BooleanSupplier aimReady;
    private final DoubleSupplier rpm;

    private long startNanos;
    private boolean everOpened;
    // how long the gate has been open since the last ball went out: open with nothing coming = empty
    private double openMsSinceShot;
    private int lastShots;
    private long lastNanos;
    private Status status = Status.IDLE;
    private BooleanSupplier finishWhen = () -> false;

    /**
     * @param aimReady true when the turret is on target (or we're aiming by hand)
     * @param rpm flywheel rpm from the shot table, NaN keeps the last one
     */
    public ShootCommand(ShooterSubsystem shooter, ShooterGateSubsystem gate, IntakeSubsystem intake,
                        BooleanSupplier aimReady, DoubleSupplier rpm) {
        this.shooter = shooter;
        this.gate = gate;
        this.intake = intake;
        this.aimReady = aimReady;
        this.rpm = rpm;
        // not the intake: it takes requests instead, so you can intake while shooting
        addRequirements(shooter, gate);
    }

    @Override
    public void initialize() {
        double target = rpm.getAsDouble();
        shooter.setRPM(Double.isNaN(target) ? Shooter.SHOOT_RPM : target);
        shooter.resetShotCount();
        gate.close();
        intake.setShooting(true); // intake down, it has to be to feed
        startNanos = System.nanoTime();
        everOpened = false;
        openMsSinceShot = 0;
        lastShots = 0;
        lastNanos = startNanos;
        status = Status.SPINNING_UP;
    }

    @Override
    public void execute() {
        double target = rpm.getAsDouble();
        if (!Double.isNaN(target)) shooter.setRPM(target);

        boolean aimed = aimReady.getAsBoolean()
                || (System.nanoTime() - startNanos) / 1e6 >= Shooter.AIM_WAIT_MS;
        boolean ready = shooter.isAtSpeed() && intake.isPivotThere();
        boolean open = ready && aimed;

        if (open) gate.open();
        else gate.close();
        everOpened |= open;

        long now = System.nanoTime();
        if (shooter.getShotsFired() != lastShots) {
            lastShots = shooter.getShotsFired();
            openMsSinceShot = 0;
        } else if (open) {
            openMsSinceShot += (now - lastNanos) / 1e6;
        }
        lastNanos = now;
        status = open ? Status.SHOOTING : ready ? Status.WAITING_FOR_AIM : Status.SPINNING_UP;

        intake.setFeeding(open);
        // count from the first time it opens: before that it's just spinning up, which isn't a shot
        shooter.setCountingShots(everOpened);
    }

    /**
     * The gate has been open this long with no ball going out, so there's nothing left to shoot.
     * More reliable than counting: two balls back to back can look like one dip
     */
    public boolean isEmpty(long emptyAfterMs) {
        return everOpened && openMsSinceShot >= emptyAfterMs;
    }

    /**
     * The gate has opened at least once this volley (works inside a command group too, unlike getStatus)
     */
    public boolean hasStartedShooting() {
        return everOpened;
    }

    public Status getStatus() {
        return isScheduled() ? status : Status.IDLE;
    }

    /**
     * Auto: ends by itself (and stops the flywheel) once this is true. Teleop never sets it, letting go ends it.
     * Don't use .interruptOn()/.withTimeout() for this: nested SolversLib races skip end(), so the
     * flywheel stayed on
     */
    public ShootCommand finishWhen(BooleanSupplier done) {
        finishWhen = done;
        return this;
    }

    public double elapsedMs() {
        return (System.nanoTime() - startNanos) / 1e6;
    }

    @Override
    public boolean isFinished() {
        return finishWhen.getAsBoolean();
    }

    @Override
    public void end(boolean interrupted) {
        intake.setFeeding(false);
        intake.setShooting(false);
        shooter.setCountingShots(false);
        gate.close();
        shooter.stop();
        status = Status.IDLE;
    }
}
