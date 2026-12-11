package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.RobotConstants.HardwareNames;
import org.firstinspires.ftc.teamcode.RobotConstants.Limelight;
import org.firstinspires.ftc.teamcode.RobotConstants.Shooter;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Devices;

import java.util.ArrayList;
import java.util.List;

/**
 * The Limelight, aiming at the middle of a row of tags.
 *
 * BIOBUZZ tags come in rows of 4 under each Cell, 3.25 in tags at -6.5, -2.75, 2.75 and 6.5 in along the row
 * (FTC SDK AprilTagGameDatabase.getBioBuzzTagLibrary). Row IDs: 30-33, 34-37, 38-41, 42-45. The Cell opening is
 * straight up and out from the middle of the row, so aiming the turret at the row's middle aims at the Cell.
 *
 * Aim comes from the tags' 2D angles (tx), since we know where each tag sits in its row the middle can be
 * read off from any of them, so tags dropping in and out don't move the aim. The 3D boxes are only used for
 * distance, median filtered: small tags seen head on flip their 3D box front to back now and then
 * (AprilTag pose ambiguity) and that mustn't move the aim or the shot.
 *
 * Each alliance has its own pipeline: blue Limelight.BLUE_PIPELINE, red Limelight.RED_PIPELINE.
 */
public class LimelightSubsystem extends SubsystemBase {

    // where each tag sits along its row, inches from the middle, by (ID - 30) % 4
    private static final double[] ROW_OFFSET_IN = {-6.5, -2.75, 2.75, 6.5};
    private static final int FIRST_ID = 30, LAST_ID = 45;

    private final Limelight3A limelight; // null when turned off or missing from the config
    private LLResult result;
    private double lastTimestamp = -1;
    private boolean newFrame = false;
    private Alliance alliance = null;
    private int pipeline = Limelight.BLUE_PIPELINE;

    // the aim, worked out each frame
    private boolean hasTarget = false;
    private int row = -1; // first ID of the row we're aiming at, -1 for none
    private int tagsUsed = 0;
    private double centerTx = 0, centerTy = 0;
    private double distance = Double.NaN;
    private String centerFrom = "";
    // how many degrees the row spans per inch, times the distance: carries which way the IDs run and how
    // angled we see the row, so one tag alone can be shifted to the middle. Learned whenever 2+ tags are in view.
    // Starts as square on with higher IDs to the right
    private double rowDegTimesDistance = Math.toDegrees(1);
    // the last few frames' distances: the median throws out a frame where a tag's 3D flipped
    private static final int DISTANCE_FRAMES = 5;
    private static final double DISTANCE_MAX_AGE_SEC = 0.5;
    private final double[] recentDistance = new double[DISTANCE_FRAMES];
    private final long[] recentDistanceNanos = new long[DISTANCE_FRAMES];
    private int recentNext = 0;

    // the distance the shot table is looked up with: smoothed, and held for a moment when the tag drops out
    private double shotDistance = Double.NaN;
    private long shotDistanceAtNanos = 0;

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

        double d = getDistance();
        if (newFrame && !Double.isNaN(d)) {
            shotDistance = Double.isNaN(shotDistance) ? d : shotDistance + (d - shotDistance) * Shooter.DISTANCE_SMOOTHING;
            shotDistanceAtNanos = System.nanoTime();
        }
    }

    /**
     * What to look the shot table up with, inches: the camera's distance, smoothed, and held for
     * Shooter.DISTANCE_HOLD_SEC after the tag drops out. Then Shooter.FIXED_DISTANCE_IN.
     * ShotTuner prints its table lines with this same number, so tuned points land where they're used
     */
    public double getShotDistance() {
        boolean fresh = !Double.isNaN(shotDistance)
                && (System.nanoTime() - shotDistanceAtNanos) / 1e9 <= Shooter.DISTANCE_HOLD_SEC;
        return fresh ? shotDistance : Shooter.FIXED_DISTANCE_IN;
    }

    /**
     * Whether getShotDistance() is from the camera (true) or the fixed fallback (false)
     */
    public boolean isShotDistanceFromCamera() {
        return !Double.isNaN(shotDistance)
                && (System.nanoTime() - shotDistanceAtNanos) / 1e9 <= Shooter.DISTANCE_HOLD_SEC;
    }

    private void findCenter() {
        hasTarget = false;
        tagsUsed = 0;
        distance = Double.NaN;
        if (result == null || !result.isValid() || result.getFiducialResults() == null) return;

        // our tags, then the row. The first row in the list wins once 2 of its tags are in view. Otherwise stay on
        // the one we had while it's in view, so a single tag flickering can't flip the aim back and forth
        List<LLResultTypes.FiducialResult> ours = new ArrayList<>();
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            if (preference(tag.getFiducialId()) >= 0) ours.add(tag);
        }
        if (ours.isEmpty()) return;
        int best = -1;
        for (LLResultTypes.FiducialResult tag : ours) {
            int id = tag.getFiducialId();
            if (best < 0 || preference(id) < preference(best)) best = id;
        }
        int bestCount = 0, currentCount = 0;
        for (LLResultTypes.FiducialResult tag : ours) {
            if (rowOf(tag.getFiducialId()) == rowOf(best)) bestCount++;
            if (rowOf(tag.getFiducialId()) == row) currentCount++;
        }
        if (currentCount == 0 || (row != rowOf(best) && bestCount >= 2)) row = rowOf(best);

        List<LLResultTypes.FiducialResult> tags = new ArrayList<>();
        for (LLResultTypes.FiducialResult tag : ours) if (rowOf(tag.getFiducialId()) == row) tags.add(tag);
        int n = tags.size();
        tagsUsed = n;

        double[] tx = new double[n], off = new double[n];
        double tySum = 0;
        List<Double> tagDistances = new ArrayList<>();
        double tilt = Math.toRadians(Limelight.CAMERA_ANGLE_DEG);
        for (int i = 0; i < n; i++) {
            LLResultTypes.FiducialResult tag = tags.get(i);
            // tx is an angle in the tilted camera's picture. The turret turns about a vertical axis, so turn it
            // into a bearing along the floor: with the camera tilted up and the tags above the crosshair the
            // picture angle is ~20% smaller than the real turn, and the turret would undershoot every correction
            double tanX = Math.tan(Math.toRadians(tag.getTargetXDegrees()));
            double tanY = Math.tan(Math.toRadians(tag.getTargetYDegrees()));
            tx[i] = Math.toDegrees(Math.atan2(tanX, Math.cos(tilt) - tanY * Math.sin(tilt)));
            off[i] = ROW_OFFSET_IN[(tag.getFiducialId() - FIRST_ID) % 4];
            tySum += tag.getTargetYDegrees();
            // 3D only for distance. Limelight camera space is x right, y down, z out of the lens; the tilt is
            // taken out so it's along the floor. All zeros means the pipeline isn't doing 3D
            Pose3D pose = tag.getTargetPoseCameraSpace();
            Position p = pose == null ? null : pose.getPosition().toUnit(DistanceUnit.INCH);
            if (p != null && Math.abs(p.x) + Math.abs(p.y) + Math.abs(p.z) > 1e-6) {
                double ahead = p.z * Math.cos(tilt) + p.y * Math.sin(tilt);
                tagDistances.add(Math.hypot(p.x, ahead));
            }
        }
        centerTy = tySum / n;
        hasTarget = true;

        // distance: the median tag this frame (one tag's 3D flipping front to back can't drag it), then the
        // median of the last few frames (a whole frame flipping can't either)
        if (!tagDistances.isEmpty()) {
            distance = median(tagDistances);
            if (newFrame) {
                recentDistance[recentNext] = distance;
                recentDistanceNanos[recentNext] = System.nanoTime();
                recentNext = (recentNext + 1) % DISTANCE_FRAMES;
            }
            distance = recentMedianDistance(distance);
        }

        // aim: from the tags' 2D angles only. Where a tag is in the picture doesn't flip like its 3D box does.
        // Two or more tags teach how many degrees the row spans (and which way the IDs run); each tag is then
        // shifted by its place in the row to the middle
        int a = -1, b = -1;
        for (int i = 0; i < n; i++) {
            for (int j = 0; j < n; j++) {
                if (off[j] - off[i] > 3 && (a < 0 || off[j] - off[i] > off[b] - off[a])) {
                    a = i;
                    b = j;
                }
            }
        }
        double d = !Double.isNaN(distance) ? distance
                : !Double.isNaN(shotDistance) ? shotDistance : Shooter.FIXED_DISTANCE_IN;
        if (a >= 0) {
            double mo = 0, mt = 0;
            for (int i = 0; i < n; i++) {
                mo += off[i] / n;
                mt += tx[i] / n;
            }
            double sxy = 0, sxx = 0;
            for (int i = 0; i < n; i++) {
                sxy += (off[i] - mo) * (tx[i] - mt);
                sxx += (off[i] - mo) * (off[i] - mo);
            }
            double slope = sxy / sxx; // deg per inch along the row
            // learn it slowly: one frame's slope from two neighbouring tags is noisy, and extrapolating a noisy
            // line out to the middle is what made the aim (and the turret) shake
            rowDegTimesDistance += (slope * d - rowDegTimesDistance) * 0.2;
        }
        // every tag shifted to the middle by the learned row slope, averaged. Seeing all 4 that's just their
        // average (noise halves), and which ones are in view doesn't matter
        double sum = 0;
        for (int i = 0; i < n; i++) sum += tx[i] - off[i] * rowDegTimesDistance / d;
        centerTx = sum / n;
        centerFrom = "2D from " + n + " tag" + (n == 1 ? "" : "s");
        if (tagDistances.isEmpty()) centerFrom += ", NO 3D distance (turn on full 3D in the pipeline)";
    }

    private double recentMedianDistance(double fallback) {
        List<Double> recent = new ArrayList<>();
        long now = System.nanoTime();
        for (int i = 0; i < DISTANCE_FRAMES; i++) {
            if (recentDistanceNanos[i] != 0 && (now - recentDistanceNanos[i]) / 1e9 <= DISTANCE_MAX_AGE_SEC) {
                recent.add(recentDistance[i]);
            }
        }
        return recent.isEmpty() ? fallback : median(recent);
    }

    private static double median(List<Double> values) {
        List<Double> sorted = new ArrayList<>(values);
        java.util.Collections.sort(sorted);
        int m = sorted.size() / 2;
        return sorted.size() % 2 == 1 ? sorted.get(m) : (sorted.get(m - 1) + sorted.get(m)) / 2;
    }

    /**
     * Where this ID is in our alliance's list (lower = preferred), -1 if it isn't one of ours.
     * No alliance picked: either list, blue's first (the pipeline's on blue then anyway)
     */
    private int preference(int id) {
        if (id < FIRST_ID || id > LAST_ID) return -1;
        if (alliance == null) {
            int blue = indexIn(Limelight.BLUE_TARGET_IDS, id);
            if (blue >= 0) return blue;
            int red = indexIn(Limelight.RED_TARGET_IDS, id);
            return red < 0 ? -1 : Limelight.BLUE_TARGET_IDS.length + red;
        }
        return indexIn(alliance == Alliance.RED ? Limelight.RED_TARGET_IDS : Limelight.BLUE_TARGET_IDS, id);
    }

    private static int indexIn(int[] ids, int id) {
        for (int i = 0; i < ids.length; i++) if (ids[i] == id) return i;
        return -1;
    }

    private static int rowOf(int id) {
        return FIRST_ID + (id - FIRST_ID) / 4 * 4;
    }

    /**
     * Picks that alliance's pipeline and tags. Null leaves it on whatever it was (blue to start)
     */
    public void setAlliance(Alliance alliance) {
        if (alliance == null || alliance == this.alliance) return;
        this.alliance = alliance;
        pipeline = alliance == Alliance.RED ? Limelight.RED_PIPELINE : Limelight.BLUE_PIPELINE;
        row = -1;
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
        return hasTarget && result != null && result.getStaleness() <= Limelight.MAX_STALENESS_MS;
    }

    /**
     * Degrees to the middle of the row along the floor (what the turret has to turn), positive is right.
     * 0 if there's no target
     */
    public double getXOffset() {
        return hasTarget() ? centerTx : 0.0;
    }

    public double getYOffset() {
        return hasTarget() ? centerTy : 0.0;
    }

    /**
     * Camera to the middle of the row in inches along the floor, NaN with no target or no 3D
     */
    public double getDistance() {
        if (!hasTarget() || Double.isNaN(distance)) return Double.NaN;
        return Math.min(distance, Limelight.MAX_TARGET_DISTANCE_IN);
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
        telemetry.addData("Tags seen", "%s, aiming at row %s with %d", tagIds(),
                row < 0 ? "none" : row + "-" + (row + 3), tagsUsed);
        if (hasTarget()) telemetry.addData("Tag center", centerFrom);
        telemetry.addData("Limelight tx (deg)", "%.2f", getXOffset());
        telemetry.addData("Limelight ty (deg)", "%.2f", getYOffset());
        telemetry.addData("Tag distance (in)", "%.1f this frame, shot uses %.1f%s", getDistance(), getShotDistance(),
                isShotDistanceFromCamera() ? "" : " (fixed, no tag)");
    }

    private List<Integer> tagIds() {
        List<Integer> ids = new ArrayList<>();
        if (result == null || result.getFiducialResults() == null) return ids;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) ids.add(tag.getFiducialId());
        return ids;
    }
}
