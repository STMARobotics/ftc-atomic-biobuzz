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
 * The Limelight gives each tag's 3D position (turn full 3D on in both pipelines). Since we know where each tag
 * sits in its row, any one tag in view is enough to find the middle: no averaging of whatever happens to be
 * visible, so tags dropping in and out don't move the aim.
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
    // +1 or -1: whether higher IDs in a row are to the camera's right. Found from any two tags far enough apart
    private double rowSign = 1;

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

        // 3D positions in inches: x right of the camera, ahead along the floor (the camera's tilt taken out).
        // Limelight camera space is x right, y down, z out of the lens
        double tilt = Math.toRadians(Limelight.CAMERA_ANGLE_DEG);
        double[] x = new double[n], ahead = new double[n], off = new double[n];
        double tySum = 0, txSum = 0;
        boolean has3d = true;
        for (int i = 0; i < n; i++) {
            LLResultTypes.FiducialResult tag = tags.get(i);
            off[i] = ROW_OFFSET_IN[(tag.getFiducialId() - FIRST_ID) % 4];
            tySum += tag.getTargetYDegrees();
            txSum += tag.getTargetXDegrees();
            Pose3D pose = tag.getTargetPoseCameraSpace();
            Position p = pose == null ? null : pose.getPosition().toUnit(DistanceUnit.INCH);
            if (p == null || Math.abs(p.x) + Math.abs(p.y) + Math.abs(p.z) < 1e-6) {
                has3d = false; // all zeros: the pipeline isn't doing 3D
                continue;
            }
            x[i] = p.x;
            ahead[i] = p.z * Math.cos(tilt) + p.y * Math.sin(tilt);
        }
        centerTy = tySum / n;
        hasTarget = true;

        if (!has3d) {
            centerTx = txSum / n;
            centerFrom = "NO 3D (turn on full 3D in the pipeline), middle of what's in view";
            return;
        }

        // which way the row runs, as a unit vector (x, ahead). Exact from the two tags furthest apart
        int a = -1, b = -1;
        for (int i = 0; i < n; i++) {
            for (int j = 0; j < n; j++) {
                if (off[j] - off[i] > 4 && (a < 0 || off[j] - off[i] > off[b] - off[a])) {
                    a = i;
                    b = j;
                }
            }
        }
        double mx = 0, mf = 0;
        for (int i = 0; i < n; i++) {
            mx += x[i] / n;
            mf += ahead[i] / n;
        }
        // square on to where we're looking, pointing right
        double faceLen = Math.hypot(mx, mf);
        double faceX = mf / faceLen, faceF = -mx / faceLen;
        double ex, ef;
        if (a >= 0) {
            ex = (x[b] - x[a]) / (off[b] - off[a]);
            ef = (ahead[b] - ahead[a]) / (off[b] - off[a]);
            double len = Math.hypot(ex, ef);
            ex /= len;
            ef /= len;
            rowSign = ex * faceX + ef * faceF >= 0 ? 1 : -1; // remember which way the IDs run
            centerFrom = "3D from " + n + " tag" + (n == 1 ? "" : "s");
        } else {
            // tags too close together to tell how the row is angled: assume it's square on to us.
            // About 1 deg off at 30 deg to the side
            ex = faceX * rowSign;
            ef = faceF * rowSign;
            centerFrom = "3D from " + n + " tag" + (n == 1 ? "" : "s") + " (assuming square on)";
        }

        double cx = 0, cf = 0;
        for (int i = 0; i < n; i++) {
            cx += (x[i] - off[i] * ex) / n;
            cf += (ahead[i] - off[i] * ef) / n;
        }
        centerTx = Math.toDegrees(Math.atan2(cx, cf));
        distance = Math.hypot(cx, cf);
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
     * Degrees to the middle of the row, positive is right. 0 if there's no target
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
