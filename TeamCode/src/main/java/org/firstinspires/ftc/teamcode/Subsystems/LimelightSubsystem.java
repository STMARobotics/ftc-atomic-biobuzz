package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConstants.HardwareNames;
import org.firstinspires.ftc.teamcode.RobotConstants.Limelight;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Devices;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Each alliance has its own pipeline (set up in the Limelight web page to only see that alliance's tags):
 * blue is Limelight.BLUE_PIPELINE, red is Limelight.RED_PIPELINE.
 * The goal has 4 tags in a rectangle. We aim at the middle of that rectangle: halfway between the
 * leftmost and rightmost tag, and halfway between the highest and lowest. tx / ty is how far that
 * middle is from the crosshair.
 */
public class LimelightSubsystem extends SubsystemBase {

    private final Limelight3A limelight; // null when turned off or missing from the config
    private LLResult result;
    private double lastTimestamp = -1;
    private boolean newFrame = false;
    private Alliance alliance = null;
    private int pipeline = Limelight.BLUE_PIPELINE;

    // middle of the tags' rectangle, degrees from the crosshair
    private boolean tagsInView = false;
    private int tagCount = 0;
    private double centerTx = 0, centerTy = 0;
    private String centerFrom = "";

    // where each tag sits relative to the rectangle's middle, learned whenever all of them are in view.
    // In "tag sizes" (offset in degrees / the tag's size in the image) so it holds at any distance.
    // tag id -> {x, y}
    private final Map<Integer, double[]> tagOffsets = new HashMap<>();
    // how much of each full sighting goes into the learned layout, smooths out noise
    private static final double LEARN_RATE = 0.2;

    public LimelightSubsystem(HardwareMap hardwareMap) {
        limelight = Limelight.ENABLED
                ? Devices.optional(hardwareMap, Limelight3A.class, HardwareNames.LIMELIGHT)
                : null;
        if (limelight == null) return;
        limelight.pipelineSwitch(pipeline);
        limelight.start();
    }

    @Override
    public void periodic() {
        if (limelight == null) return;
        result = limelight.getLatestResult();

        double timestamp = result == null ? lastTimestamp : result.getTimestamp();
        newFrame = timestamp != lastTimestamp;
        lastTimestamp = timestamp;
        findCenter();
    }

    /**
     * Middle of the tags' rectangle.
     *   All 4 in view: the middle of them, and we learn where each tag sits relative to that middle.
     *   Only some: each tag we've learned says where the middle is from where it is, we average those.
     *     That way losing a tag doesn't move the middle (the old way it jumped every time one dropped out)
     *   Only some and none learned yet: the middle of the ones we see, rough but it turns the right way
     */
    private void findCenter() {
        tagsInView = false;
        tagCount = 0;
        if (result == null || !result.isValid() || result.getFiducialResults() == null) return;
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        tagCount = tags.size();
        if (tagCount == 0) return;

        int n = tagCount;
        int[] id = new int[n];
        double[] tx = new double[n], ty = new double[n], size = new double[n];
        double minTx = Double.POSITIVE_INFINITY, maxTx = Double.NEGATIVE_INFINITY;
        double minTy = Double.POSITIVE_INFINITY, maxTy = Double.NEGATIVE_INFINITY;
        for (int i = 0; i < n; i++) {
            LLResultTypes.FiducialResult tag = tags.get(i);
            id[i] = tag.getFiducialId();
            tx[i] = tag.getTargetXDegrees();
            ty[i] = tag.getTargetYDegrees();
            // area is % of the image, its square root goes with how big the tag looks
            size[i] = Math.sqrt(Math.max(tag.getTargetArea(), 1e-6));
            minTx = Math.min(minTx, tx[i]);
            maxTx = Math.max(maxTx, tx[i]);
            minTy = Math.min(minTy, ty[i]);
            maxTy = Math.max(maxTy, ty[i]);
        }

        if (n == Limelight.TAGS_IN_RECTANGLE) {
            centerTx = (minTx + maxTx) / 2;
            centerTy = (minTy + maxTy) / 2;
            centerFrom = "all tags";
            for (int i = 0; i < n; i++) {
                double offX = (tx[i] - centerTx) / size[i];
                double offY = (ty[i] - centerTy) / size[i];
                double[] learned = tagOffsets.get(id[i]);
                if (learned == null) {
                    tagOffsets.put(id[i], new double[]{offX, offY});
                } else {
                    learned[0] += (offX - learned[0]) * LEARN_RATE;
                    learned[1] += (offY - learned[1]) * LEARN_RATE;
                }
            }
        } else {
            double sumX = 0, sumY = 0;
            int known = 0;
            for (int i = 0; i < n; i++) {
                double[] learned = tagOffsets.get(id[i]);
                if (learned == null) continue;
                sumX += tx[i] - learned[0] * size[i];
                sumY += ty[i] - learned[1] * size[i];
                known++;
            }
            if (known > 0) {
                centerTx = sumX / known;
                centerTy = sumY / known;
                centerFrom = "estimated from " + known + " learned tag" + (known == 1 ? "" : "s");
            } else {
                centerTx = (minTx + maxTx) / 2;
                centerTy = (minTy + maxTy) / 2;
                centerFrom = "rough, hasn't seen all " + Limelight.TAGS_IN_RECTANGLE + " yet";
            }
        }
        tagsInView = true;
    }

    /**
     * Picks that alliance's pipeline. Null leaves it on whatever it was (blue to start)
     */
    public void setAlliance(Alliance alliance) {
        if (alliance == null || alliance == this.alliance) return;
        this.alliance = alliance;
        pipeline = alliance == Alliance.RED ? Limelight.RED_PIPELINE : Limelight.BLUE_PIPELINE;
        if (limelight != null) limelight.pipelineSwitch(pipeline);
    }

    /**
     * True for only the one loop where the camera gave us a frame we haven't seen yet
     */
    public boolean isNewFrame() {
        return newFrame;
    }

    /**
     * How old the latest frame is in ms, from when the camera took it to now
     */
    public double getLatencyMs() {
        if (result == null) return 0;
        return result.getCaptureLatency() + result.getTargetingLatency() + result.getStaleness();
    }

    /**
     * False when it's turned off or missing from the config
     */
    public boolean isPresent() {
        return limelight != null;
    }

    /**
     * Whether the camera is still sending frames, tag or no tag
     */
    public boolean isAlive() {
        return result != null && result.getStaleness() <= Limelight.ALIVE_STALENESS_MS;
    }

    public boolean hasTarget() {
        return tagsInView
                && result != null
                && result.getStaleness() <= Limelight.MAX_STALENESS_MS;
    }

    /**
     * Degrees to the target, positive is right. 0 if there's no target
     */
    public double getXOffset() {
        return hasTarget() ? centerTx : 0.0;
    }

    public double getYOffset() {
        return hasTarget() ? centerTy : 0.0;
    }

    /**
     * Distance to the goal in inches from the center's ty, or NaN if there's no target.
     * TAG_HEIGHT_IN has to be the height of the rectangle's middle for this to be right
     */
    public double getDistance() {
        if (!hasTarget()) return Double.NaN;
        double tangent = Math.tan(Math.toRadians(Limelight.CAMERA_ANGLE_DEG + centerTy));
        if (tangent <= 0) return Double.NaN;
        return Math.min((Limelight.TAG_HEIGHT_IN - Limelight.CAMERA_HEIGHT_IN) / tangent,
                Limelight.MAX_TARGET_DISTANCE_IN);
    }

    public double getArea() {
        return hasTarget() ? result.getTa() : 0.0;
    }

    public void stop() {
        if (limelight != null) limelight.stop();
    }

    public void telemetrize(Telemetry telemetry) {
        if (limelight == null) {
            telemetry.addData("Limelight", Limelight.ENABLED ? "MISSING from config" : "off in RobotConstants");
            return;
        }
        telemetry.addData("Limelight alive", isAlive());
        telemetry.addData("Limelight pipeline", "%d (%s)%s", pipeline,
                alliance != null ? alliance : "no alliance picked, blue",
                result != null && result.getPipelineIndex() != pipeline ? "  camera says " + result.getPipelineIndex() : "");
        telemetry.addData("Limelight has target", hasTarget());
        telemetry.addData("Tags seen", "%d %s", tagCount, tagIds());
        if (hasTarget()) telemetry.addData("Tag center", centerFrom);
        telemetry.addData("Tags learned", tagOffsets.size());
        telemetry.addData("Limelight tx (deg)", "%.2f", getXOffset());
        telemetry.addData("Limelight ty (deg)", "%.2f", getYOffset());
        telemetry.addData("Tag distance (in)", "%.1f", getDistance());
    }

    private List<Integer> tagIds() {
        List<Integer> ids = new ArrayList<>();
        if (result == null || result.getFiducialResults() == null) return ids;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) ids.add(tag.getFiducialId());
        return ids;
    }
}
