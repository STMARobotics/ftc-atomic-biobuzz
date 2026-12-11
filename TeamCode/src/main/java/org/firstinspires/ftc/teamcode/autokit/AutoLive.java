package org.firstinspires.ftc.teamcode.autokit;

import com.pedropathing.math.Pose;

import org.json.JSONException;
import org.json.JSONObject;

/**
 * What the running OpMode is doing right now, so the web editor can draw the robot where it really is
 */
public final class AutoLive {

    private static Pose pose;
    private static String opMode = "";
    private static String autoName = "";
    private static boolean flipped;
    private static int step = -1;
    private static long updatedNanos;

    private AutoLive() {}

    /**
     * Call every loop from any OpMode
     */
    public static synchronized void pose(String runningOpMode, Pose newPose) {
        if (!runningOpMode.equals(opMode)) {
            autoName = "";
            flipped = false;
            step = -1;
            opMode = runningOpMode;
        }
        pose = newPose;
        updatedNanos = System.nanoTime();
    }

    public static synchronized void auto(String runningOpMode, String name, boolean isFlipped, int currentStep) {
        opMode = runningOpMode;
        autoName = name;
        flipped = isFlipped;
        step = currentStep;
    }

    static synchronized JSONObject json() throws JSONException {
        JSONObject o = new JSONObject();
        // stale: no OpMode has said anything for a second
        if (pose == null || (System.nanoTime() - updatedNanos) / 1e9 > 1) return o.put("running", false);
        return o.put("running", true)
                .put("opMode", opMode)
                .put("auto", autoName)
                .put("flipped", flipped)
                .put("step", step)
                .put("x", pose.x())
                .put("y", pose.y())
                .put("headingDeg", Math.toDegrees(pose.heading()));
    }
}
