package sim;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.net.InetAddress;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Random;

/**
 * A fake Limelight 3A. The robot's real LimelightSubsystem and AimCommand read it. It reports the
 * tags SimPhysics says this camera can see, at about the real camera's frame rate, as old as a real
 * frame would be and with noise.
 *
 * Like the real one it's messy (all of these are on the settings page, under Camera):
 *   - each pipeline only sees one alliance's tags (0 blue, 1 red, like the robot's)
 *   - tags randomly go missing for a few frames at a time
 *   - tags near the edge of the frame drop out more (they're partly cut off)
 *   - tags blur out while the camera's turning fast
 * Tests start with a clean camera (see clean()) unless they ask for the mess.
 */
final class SimLimelight extends Limelight3A {

    private static final long FRAME_MS = 33;
    private static final double CAPTURE_LATENCY_MS = 15;
    private static final double TARGETING_LATENCY_MS = 12;

    // the settings page changes these. Defaults are a guess at a real camera, TUNE against the robot's telemetry
    static boolean filterByPipeline = true; // false: every tag on the field shows up in every pipeline
    static double noiseDeg = 0.15; // jitter on each tag's tx / ty
    static double dropChance = 0.12; // chance a tag that was showing goes missing this frame
    static double dropStickiness = 0.6; // chance a missing tag is still missing next frame (dropouts come in bursts)
    static double edgeDeg = 4; // tags this close to the edge of the frame drop out half the time
    static double blurDegPerSec = 250; // camera turning faster than this blurs every tag out. 0 = never
    static boolean send3d = true; // the pipeline has full 3D on, each tag comes with its position
    static double depthNoise = 0.015; // 3D distance jitter, fraction of the range

    /**
     * Perfect camera: every tag in view, tiny noise, no pipelines. What the older tests were written against
     */
    static void clean() {
        filterByPipeline = false;
        noiseDeg = 0.04;
        dropChance = 0;
        dropStickiness = 0;
        edgeDeg = 0;
        blurDegPerSec = 0;
        send3d = true;
        depthNoise = 0.005;
    }

    private int pipeline = 0;
    private final Map<Integer, Boolean> missing = new HashMap<>();
    private double lastAimDeg = Double.NaN;
    private long lastAimAt = 0;

    private final SimPhysics physics;
    private final Random noise = new Random(1);
    private final ArrayDeque<Object[]> inFlight = new ArrayDeque<>();
    private LLResult latest;
    private long lastCaptureAt = 0;

    SimLimelight(SimPhysics physics) {
        super(null, "limelight", InetAddress.getLoopbackAddress());
        this.physics = physics;
    }

    private static final class Frame extends LLResult {
        private final double timestamp;

        Frame(JSONObject json, double timestamp) throws JSONException {
            super(json);
            this.timestamp = timestamp;
        }

        @Override
        public double getTimestamp() {
            return timestamp;
        }
    }

    @Override
    public synchronized LLResult getLatestResult() {
        long now = System.currentTimeMillis();
        if (physics.cameraDead) return latest;
        if (now - lastCaptureAt >= FRAME_MS) {
            lastCaptureAt = now;
            inFlight.addLast(new Object[]{now, messUp(physics.limelightTags(), now)});
        }
        // a frame turns up once it's been through the camera
        while (!inFlight.isEmpty() && now - (long) inFlight.peekFirst()[0] >= CAPTURE_LATENCY_MS + TARGETING_LATENCY_MS) {
            @SuppressWarnings("unchecked")
            List<double[]> tags = (List<double[]>) inFlight.pollFirst()[1];
            latest = build(tags, now);
        }
        return latest;
    }

    /**
     * What the real camera would actually report out of the tags that are in view
     */
    private List<double[]> messUp(List<double[]> tags, long now) {
        // how fast the camera's turning, robot and turret together
        double aim = physics.cameraAimDeg();
        double turnRate = 0;
        if (!Double.isNaN(lastAimDeg) && now > lastAimAt) {
            double change = ((aim - lastAimDeg) % 360 + 540) % 360 - 180;
            turnRate = Math.abs(change) / ((now - lastAimAt) / 1000.0);
        }
        lastAimDeg = aim;
        lastAimAt = now;
        boolean blurred = blurDegPerSec > 0 && turnRate > blurDegPerSec;

        List<double[]> seen = new ArrayList<>();
        for (double[] tag : tags) {
            int id = (int) tag[0];
            boolean red = id < 38; // red is 30-37, blue 38-45 (Alliance)
            if (filterByPipeline && red != (pipeline == 1)) continue;
            if (blurred) continue;

            boolean wasMissing = missing.getOrDefault(id, false);
            boolean isMissing = wasMissing ? noise.nextDouble() < dropStickiness : noise.nextDouble() < dropChance;
            missing.put(id, isMissing);
            if (isMissing) continue;

            boolean nearEdge = edgeDeg > 0 && (Math.abs(tag[1]) > SimPhysics.CAMERA_HALF_FOV_X - edgeDeg
                    || Math.abs(tag[2]) > SimPhysics.CAMERA_HALF_FOV_Y - edgeDeg);
            if (nearEdge && noise.nextBoolean()) continue;
            seen.add(tag);
        }
        return seen;
    }

    private LLResult build(List<double[]> tags, long now) {
        try {
            JSONObject json = new JSONObject();
            json.put("v", tags.isEmpty() ? 0 : 1);
            json.put("cl", CAPTURE_LATENCY_MS);
            json.put("tl", TARGETING_LATENCY_MS);
            json.put("pID", pipeline);
            JSONArray fiducials = new JSONArray();
            for (double[] tag : tags) {
                JSONObject f = new JSONObject();
                f.put("fID", (int) tag[0]);
                f.put("tx", tag[1] + noise.nextGaussian() * noiseDeg);
                f.put("ty", tag[2] + noise.nextGaussian() * noiseDeg);
                f.put("ta", tag[3]);
                if (tag.length >= 7 && send3d) {
                    // real 3D gets noisier with range, mostly in depth
                    double range = Math.sqrt(tag[4] * tag[4] + tag[5] * tag[5] + tag[6] * tag[6]);
                    double side = range * Math.toRadians(noiseDeg);
                    JSONArray pose = new JSONArray();
                    pose.put(tag[4] + noise.nextGaussian() * side);
                    pose.put(tag[5] + noise.nextGaussian() * side);
                    pose.put(tag[6] + noise.nextGaussian() * range * depthNoise);
                    pose.put(0).put(0).put(0);
                    f.put("t6t_cs", pose);
                }
                fiducials.put(f);
            }
            json.put("Fiducial", fiducials);
            if (!tags.isEmpty()) { // the top level ones are just the biggest tag, like the real thing
                json.put("tx", tags.get(0)[1]);
                json.put("ty", tags.get(0)[2]);
                json.put("ta", tags.get(0)[3]);
            }
            return new Frame(json, now);
        } catch (JSONException e) {
            throw new IllegalStateException(e);
        }
    }

    @Override
    public synchronized void start() {}

    @Override
    public synchronized void pause() {}

    @Override
    public synchronized void stop() {}

    @Override
    public boolean isRunning() {
        return true;
    }

    @Override
    public boolean isConnected() {
        return true;
    }

    @Override
    public synchronized boolean pipelineSwitch(int index) {
        pipeline = index;
        return true;
    }
}
