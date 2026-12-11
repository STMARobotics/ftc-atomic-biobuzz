package org.firstinspires.ftc.teamcode.auto;

import android.content.Context;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.RunCommand;

import org.firstinspires.ftc.ftccommon.external.OnCreate;
import org.firstinspires.ftc.ftccommon.external.OnDestroy;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;
import org.firstinspires.ftc.teamcode.Commands.FollowPathCommand;
import org.firstinspires.ftc.teamcode.OpModes.RobotOpMode;
import org.firstinspires.ftc.teamcode.autokit.AutoBuilder;
import org.firstinspires.ftc.teamcode.autokit.AutoCommands;
import org.firstinspires.ftc.teamcode.autokit.AutoDrive;
import org.firstinspires.ftc.teamcode.autokit.AutoLive;
import org.firstinspires.ftc.teamcode.autokit.AutoServer;
import org.firstinspires.ftc.teamcode.autokit.AutoStore;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.PoseStorage;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.List;

/**
 * Runs an auto made in the web editor. There's no class per auto: every file in auto/autos shows up on the
 * Driver Station twice, "Name Red" and "Name Blue". A brand new one needs Restart Robot to appear.
 *
 * The file is read again when you press START, so you can change it in the editor during INIT.
 * Autos are drawn for RED, blue is flipped (shared.json's "field").
 *
 * No camera aiming in auto: every shooting spot has its own Shot (turret angle, rpm, hoods).
 */
public class DataAuto extends RobotOpMode {

    private static final String TAG = "DataAuto";

    private final String autoName;
    private final Alliance alliance;
    private final AutoCommands<RobotCommands.State> commands = RobotCommands.create();

    // the Driver Station reuses this object every run, so these all get set again in init
    private RobotCommands.State state;
    private Loaded loaded;
    private long lastLoadNanos;
    private long lastTelemetryNanos;

    public DataAuto(String autoName, Alliance alliance) {
        this.autoName = autoName;
        this.alliance = alliance;
    }

    /**
     * The OpModes, one per auto per alliance. The SDK calls this when it starts
     */
    @OpModeRegistrar
    public static void register(OpModeManager manager) {
        try {
            for (String name : AutoStore.get().autoNames()) {
                for (Alliance alliance : Alliance.values()) {
                    String color = alliance == Alliance.RED ? "Red" : "Blue";
                    OpModeMeta meta = new OpModeMeta.Builder()
                            .setName(name + " " + color)
                            .setGroup(color)
                            .setFlavor(OpModeMeta.Flavor.AUTONOMOUS)
                            .setTransitionTarget("ChunkMode")
                            .build();
                    manager.register(meta, new DataAuto(name, alliance));
                }
            }
        } catch (Exception e) {
            android.util.Log.e(TAG, "couldn't list the autos", e);
        }
    }

    /**
     * The web editor, running whenever the robot app is
     */
    @OnCreate
    public static void startEditor(Context context) {
        try {
            RobotAutoEditor.start(null);
        } catch (Exception e) {
            // no editor is better than no robot app
            android.util.Log.e(TAG, "the auto editor didn't start", e);
        }
    }

    @OnDestroy
    public static void stopEditor(Context context) {
        AutoServer.stopRunning();
    }

    // ---- the OpMode ----

    @Override
    protected boolean isAuto() {
        return true;
    }

    @Override
    protected String name() {
        return autoName.replace(' ', '_') + "_" + (alliance == Alliance.RED ? "Red" : "Blue");
    }

    @Override
    protected Alliance alliance() {
        return alliance;
    }

    @Override
    protected Pose startPose() {
        loaded = load();
        lastLoadNanos = System.nanoTime();
        return loaded.start;
    }

    @Override
    protected void setup() {
        RobotCommands.State s = new RobotCommands.State(robot);
        state = s;
        PoseStorage.pickAlliance(alliance); // teleop picks up the pipeline and field centric from this
        robot.limelight.setAlliance(alliance);
        robot.shooter.setBrakeWhenStopped(true); // stopped means stopped, not still spinning as we drive off
        // no camera aiming: the turret holds whatever angle the last command gave it, the hoods the last shot's
        robot.hood.setDefaultCommand(new RunCommand(() -> {
            if (s.hoodShot != null) {
                robot.hood.setPositions(s.hoodShot.number("pollenHood"), s.hoodShot.number("nectarHood"));
            }
        }, robot.hood));
        AutoLive.auto(name(), autoName, alliance == Alliance.BLUE, -1);
    }

    @Override
    protected void initTelemetry() {
        // check for edits about once a second
        if ((System.nanoTime() - lastLoadNanos) / 1e9 >= 1) {
            lastLoadNanos = System.nanoTime();
            loaded = load();
        }
        telemetry.addLine(autoName + " for " + alliance + ", start at " + describe(loaded.start));
        for (String note : loaded.notes) telemetry.addLine(note);
    }

    @Override
    public void preRun() {
        loaded = load();
        if (loaded.builder == null) return; // initTelemetry already said why

        robot.drive.setPose(loaded.start);
        robot.intake.setFeedSpeed(commands.settingValue(loaded.shared, "feedSpeed"));
        robot.turret.setShootTolerance(commands.settingValue(loaded.shared, "aimToleranceDeg"));

        schedule(loaded.builder.build(state, drive(),
                step -> AutoLive.auto(name(), autoName, alliance == Alliance.BLUE, step)));
    }

    @Override
    public void run() {
        super.run();
        // same readout as teleop, a few times a second (it's long, every loop would slow the loop down)
        long now = System.nanoTime();
        if ((now - lastTelemetryNanos) / 1e9 >= 0.2) {
            lastTelemetryNanos = now;
            for (String note : loaded.notes) telemetry.addLine(note);
            if (state.hiveWatch != null) telemetry.addData("Hive", state.hiveWatch.getStatus());
            robot.telemetrize(telemetry);
            telemetry.update();
        }
    }

    private AutoDrive drive() {
        return new AutoDrive() {
            @Override
            public Command follow(Path path, long timeoutMs) {
                return new FollowPathCommand(robot.drive, path, timeoutMs);
            }

            @Override
            public Path atSpeed(Path path, double fraction) {
                return path.with(((Foresight) robot.drive.follower().algorithm()).config.maxPathSpeed.at(fraction));
            }

            @Override
            public Pose pose() {
                return robot.drive.pose();
            }
        };
    }

    // ---- loading ----

    private static final class Loaded {
        AutoBuilder<RobotCommands.State> builder; // null if nothing runnable
        JSONObject shared;
        Pose start = Pose.zero();
        final List<String> notes = new ArrayList<>();
    }

    /**
     * The edited version if it's good. If an edit broke it, the code's version, loudly
     */
    private Loaded load() {
        AutoStore store = AutoStore.get();
        Loaded result = new Loaded();
        String broken;
        try {
            String file = AutoStore.file(autoName);
            broken = tryLoad(result, store.read(file), store.read(AutoStore.SHARED));
            if (broken == null) {
                if (store.codeChangedUnderneath(file) || store.codeChangedUnderneath(AutoStore.SHARED)) {
                    result.notes.add("NOTE: using the version tuned on the robot, the code has changed since");
                }
                return result;
            }
            String code = store.readCode(file);
            String codeShared = store.readCode(AutoStore.SHARED);
            if (code != null && codeShared != null && tryLoad(result, code, codeShared) == null) {
                result.notes.add("YOUR EDIT IS BROKEN: " + broken);
                result.notes.add("Running the version from the code instead");
                return result;
            }
        } catch (Exception e) {
            broken = e.getMessage();
        }
        result.builder = null;
        result.notes.add("THIS AUTO WON'T RUN: " + broken);
        return result;
    }

    // fills result and returns null, or returns what's wrong
    private String tryLoad(Loaded result, String auto, String shared) {
        try {
            JSONObject sharedJson = new JSONObject(shared);
            AutoBuilder<RobotCommands.State> builder = new AutoBuilder<>(commands, new JSONObject(auto), sharedJson,
                    alliance == Alliance.BLUE);
            List<String> problems = builder.check();
            if (!problems.isEmpty()) return problems.get(0);
            result.start = builder.startPose();
            result.shared = sharedJson;
            result.builder = builder;
            return null;
        } catch (Exception e) {
            return e.getMessage();
        }
    }

    private static String describe(Pose p) {
        return String.format("(%.0f, %.0f) %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}
