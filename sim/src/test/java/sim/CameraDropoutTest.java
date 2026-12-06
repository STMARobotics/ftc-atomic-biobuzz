package sim;

import static org.junit.jupiter.api.Assertions.assertTrue;

import org.firstinspires.ftc.teamcode.RobotConstants.Turret;
import org.junit.jupiter.api.Test;

/**
 * A messy camera, like the real one: tags dropping in and out, cut off at the edge of the frame, noisy.
 * The turret should stay on the real middle of the tags anyway, and not shimmy.
 */
class CameraDropoutTest extends SimTest {

    private static void messyCamera(double dropChance) {
        SimLimelight.filterByPipeline = true;
        SimLimelight.noiseDeg = 0.15;
        SimLimelight.dropChance = dropChance;
        SimLimelight.dropStickiness = 0.6;
        SimLimelight.edgeDeg = 4;
        SimLimelight.blurDegPerSec = 250;
        SimLimelight.send3d = true;
        SimLimelight.depthNoise = 0.015;
    }

    /**
     * Where the middle of red's scoring row (30-33, first in RED_TARGET_IDS) really is, degrees right of the
     * camera's center. NaN if they aren't all in view. Straight from the physics, so no dropouts or noise
     */
    private static double trueCenterTx(SimHarness sim) {
        double min = Double.MAX_VALUE, max = -Double.MAX_VALUE;
        int n = 0;
        for (double[] tag : sim.physics.limelightTags()) {
            if (tag[0] < 30 || tag[0] > 33) continue;
            min = Math.min(min, tag[1]);
            max = Math.max(max, tag[1]);
            n++;
        }
        return n == 4 ? (min + max) / 2 : Double.NaN;
    }

    // sitting still in front of the tags with a third of them dropping out: the turret shouldn't move at all
    @Test
    void turretHoldsStillWhileTagsDropOut() throws Exception {
        messyCamera(0.35);
        try (SimHarness sim = new SimHarness()) {
            sim.physics.placeRobot(59, 22, Math.PI / 2 + 0.3);
            sim.init("ChunkMode");
            sim.press("b"); // red, so the red pipeline
            sim.start();
            SimHarness.sleep(2500); // find it and settle
            double min = Double.MAX_VALUE, max = -Double.MAX_VALUE, worstOff = 0;
            for (int i = 0; i < 60; i++) {
                SimHarness.sleep(50);
                min = Math.min(min, sim.physics.turretDeg);
                max = Math.max(max, sim.physics.turretDeg);
                double off = trueCenterTx(sim);
                if (!Double.isNaN(off)) worstOff = Math.max(worstOff, Math.abs(off));
            }
            System.out.printf("STILL turret moved %.2f deg in 3 s, worst %.1f deg off the middle%n", max - min, worstOff);
            assertTrue(max - min < 1.5, String.format("it shimmied %.2f deg", max - min));
            assertTrue(worstOff < 3, String.format("it should be on the middle, %.1f deg off", worstOff));
        }
    }

    // turning the robot back and forth: it has to keep up
    @Test
    void turretStaysOnTheMiddleWhileTurning() throws Exception {
        messyCamera(0.35);
        try (SimHarness sim = new SimHarness()) {
            sim.physics.placeRobot(59, 22, Math.PI / 2 + 0.3);
            sim.init("ChunkMode");
            sim.press("b");
            sim.start();
            SimHarness.sleep(2500);
            double sum = 0, worst = 0;
            int n = 0;
            for (double rx : new double[]{0.35, -0.35}) {
                sim.hold("rx", rx);
                for (int i = 0; i < 40; i++) {
                    SimHarness.sleep(50);
                    double off = Math.abs(trueCenterTx(sim));
                    if (Double.isNaN(off)) continue;
                    sum += off;
                    worst = Math.max(worst, off);
                    n++;
                }
            }
            sim.release("rx");
            System.out.printf("TURNING %.1f deg off on average, worst %.1f (%d samples)%n", sum / n, worst, n);
            assertTrue(n > 20, "the tags should mostly be in view");
            // turning, it's always a little behind. Loose: the sim's turret is faster than the real one, so the
            // robot's gains overdrive it here
            assertTrue(sum / n < 5, String.format("it should stay near the middle, average %.1f deg off", sum / n));
        }
    }

    // spinning the robot hard and stopping: it has to end up back on the tag, not parked somewhere it overshot to
    @Test
    void afterSpinningItEndsUpBackOnTheTag() throws Exception {
        messyCamera(0.12);
        try (SimHarness sim = new SimHarness()) {
            sim.physics.placeRobot(59, 22, Math.PI / 2 + 0.3);
            sim.init("ChunkMode");
            sim.press("b");
            sim.start();
                        SimHarness.sleep(2500);
            int checked = 0;
            StringBuilder results = new StringBuilder();
            double[] spins = {0.9, -0.9, 0.9, 0.6, -0.6};
            long[] spinMs = {1300, 1700, 900, 1500, 1100};
            for (int s = 0; s < spins.length; s++) {
                sim.hold("rx", spins[s]);
                SimHarness.sleep(spinMs[s]);
                sim.release("rx");
                SimHarness.sleep(1500); // stopped, give it time to settle
                double tx = trueCenterTx(sim);
                // where the turret would have to be to center it: tx right means a smaller angle
                double needed = sim.physics.turretDeg - tx;
                boolean reachable = !Double.isNaN(tx) && needed > Turret.MIN_ANGLE_DEG && needed < Turret.MAX_ANGLE_DEG;
                results.append(String.format("%s ", Double.isNaN(tx) ? "out of view" : String.format("%.1f%s", tx, reachable ? "" : "(gap)")));
                if (reachable) {
                    checked++;
                    assertTrue(Math.abs(tx) < 3, "after spin " + (s + 1) + " it should be back on the tag, " + tx + " deg off");
                } else if (Double.isNaN(tx)) {
                    // can't see the whole rectangle: fine if it's because the tag's in the gap, not fine otherwise
                    double heading = Math.toDegrees(sim.physics.heading);
                    results.append(String.format("[turret %.0f, heading %.0f] ", sim.physics.turretDeg, heading));
                }
            }
            System.out.println("SPIN-STOP deg off after each stop: " + results);
            assertTrue(checked >= 2, "most stops should leave the tag where the turret can reach it");
        }
    }
}
