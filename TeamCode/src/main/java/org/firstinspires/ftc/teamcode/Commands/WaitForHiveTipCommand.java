package org.firstinspires.ftc.teamcode.Commands;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.RobotConstants.HiveTip;
import org.firstinspires.ftc.teamcode.Subsystems.LimelightSubsystem;

/**
 * Waits until the camera sees our Hive tip over and settle. Only watches, never aims or moves anything:
 * point the turret at the Hive first (the shot's turret angle) and keep it still.
 *
 * "Tipped" is our alliance's tags going up or down in the picture (ty): either they were in view and moved
 * at least HiveTip.MOVE_DEG, or they weren't in view at first and showed up (a Hive tipping toward us turns
 * its tags into view). Then "settled" is ty moving slower than HiveTip.SETTLED_DEG_PER_SEC for
 * HiveTip.SETTLED_MS: still wobbling a little is fine, swinging isn't. Gives up after timeoutMs either way.
 */
public class WaitForHiveTipCommand extends CommandBase {

    private final LimelightSubsystem limelight;
    private final long timeoutMs;

    private long startNanos;
    private double baselineTy; // ty when it started looking, NaN if the tags weren't in view
    private boolean baselineDone;
    private boolean moved;
    private double lastTy;
    private long lastFrameNanos;
    private double speed; // deg/sec ty is moving, smoothed
    private long calmSinceNanos;
    private boolean tipped;
    private String status = "not started";

    public WaitForHiveTipCommand(LimelightSubsystem limelight, long timeoutMs) {
        this.limelight = limelight;
        this.timeoutMs = timeoutMs;
        // no requirements: it only reads the camera
    }

    @Override
    public void initialize() {
        startNanos = System.nanoTime();
        baselineTy = Double.NaN;
        baselineDone = false;
        moved = false;
        lastTy = Double.NaN;
        lastFrameNanos = 0;
        speed = Double.POSITIVE_INFINITY;
        calmSinceNanos = 0;
        tipped = false;
        status = "watching the Hive";
    }

    @Override
    public void execute() {
        long now = System.nanoTime();
        double sinceStartMs = (now - startNanos) / 1e6;
        boolean seen = limelight.hasTarget();

        // what the Hive looked like when we got here: the first frame with our tags in the first
        // BASELINE_MS, or "not in view"
        if (!baselineDone) {
            if (seen) {
                baselineTy = limelight.getYOffset();
                baselineDone = true;
            } else if (sinceStartMs >= HiveTip.BASELINE_MS) {
                baselineDone = true; // not in view: the tags showing up later counts as the tip
            }
        }

        if (!seen) {
            lastTy = Double.NaN; // a gap: the next frame doesn't count toward speed
            calmSinceNanos = 0;
            status = moved ? "tipping, lost the tags" : "waiting, tags " + (Double.isNaN(baselineTy) ? "not in view" : "lost");
            return;
        }
        if (!limelight.isNewFrame()) return;

        double ty = limelight.getYOffset();
        if (baselineDone && !moved) {
            moved = Double.isNaN(baselineTy) ? sinceStartMs >= HiveTip.BASELINE_MS
                    : Math.abs(ty - baselineTy) >= HiveTip.MOVE_DEG;
        }

        if (!Double.isNaN(lastTy) && lastFrameNanos != 0) {
            double dt = (now - lastFrameNanos) / 1e9;
            if (dt > 0) {
                double s = Math.abs(ty - lastTy) / dt;
                speed = Double.isInfinite(speed) ? s : speed + (s - speed) * 0.5;
            }
        }
        lastTy = ty;
        lastFrameNanos = now;

        boolean calm = speed <= HiveTip.SETTLED_DEG_PER_SEC;
        if (!calm) calmSinceNanos = 0;
        else if (calmSinceNanos == 0) calmSinceNanos = now;

        if (moved && calm && (now - calmSinceNanos) / 1e6 >= HiveTip.SETTLED_MS) tipped = true;
        status = String.format("%s, ty %.1f (was %s), moving %.1f deg/s",
                tipped ? "TIPPED" : moved ? "tipping, waiting for it to settle" : "waiting for the tip",
                ty, Double.isNaN(baselineTy) ? "not in view" : String.format("%.1f", baselineTy),
                Double.isInfinite(speed) ? 0 : speed);
    }

    @Override
    public boolean isFinished() {
        return tipped || (System.nanoTime() - startNanos) / 1e6 >= timeoutMs;
    }

    @Override
    public void end(boolean interrupted) {
        if (!tipped && !interrupted) status = "GAVE UP after " + timeoutMs + " ms, shooting anyway";
    }

    /**
     * For telemetry
     */
    public String getStatus() {
        return status;
    }
}
