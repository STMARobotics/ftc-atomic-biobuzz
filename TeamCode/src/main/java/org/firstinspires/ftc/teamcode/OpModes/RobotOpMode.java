package org.firstinspires.ftc.teamcode.OpModes;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.autokit.AutoLive;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.MatchLog;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

import java.util.List;

/**
 * Base for every match OpMode. Builds the robot, turns on bulk reads (one hardware read per hub
 * per loop instead of one per sensor), times the loop, writes the match log, and shows faults
 * during INIT so problems get caught before the match instead of during it.
 * Autos also save the pose every loop so teleop can pick it up (PoseStorage).
 *
 * The scheduler doesn't run until START. The only thing that moves during init is the intake and flower
 * stowing (every OpMode), plus anything an auto does on purpose in setup().
 */
public abstract class RobotOpMode extends CommandOpMode {

    private static final double LOG_EVERY_SEC = 0.1;

    protected Robot robot;
    protected double loopMs = 0;
    private long lastLoopNanos = 0;
    private long lastLogNanos = 0;
    private MatchLog log;

    @Override
    public final void initialize() {
        // the scheduler clears the cache at the end of every loop for us
        CommandScheduler.getInstance().setBulkReading(hardwareMap, LynxModule.BulkCachingMode.MANUAL);
        robot = new Robot(hardwareMap, startPose());
        register(robot.subsystems());
        robot.intake.stowNow(); // every OpMode starts with the intake and flower stowed
        log = new MatchLog(name(), Robot.LOG_COLUMNS);
        lastLoopNanos = 0;
        lastLogNanos = 0;
        setup();
    }

    /**
     * Autos save their pose for teleop
     */
    protected boolean isAuto() {
        return getClass().isAnnotationPresent(Autonomous.class);
    }

    /**
     * For the match log's file name
     */
    protected String name() {
        return getClass().getSimpleName();
    }

    /**
     * Where the robot starts, autos override this
     */
    protected Pose startPose() {
        return Pose.zero();
    }

    /**
     * Which alliance this OpMode is for, null if it works for both. Autos should say
     */
    protected Alliance alliance() {
        return null;
    }

    /**
     * Default commands, button bindings, auto routine. Called once during init
     */
    protected abstract void setup();

    /**
     * Extra lines for the INIT screen, teleop uses it to say where its pose came from
     */
    protected void initTelemetry() {}

    @Override
    public void initialize_loop() {
        robot.intake.stowNow(); // keep sending it, in case the servo wasn't listening the first time
        List<String> faults = robot.faults();
        telemetry.addLine(faults.isEmpty() ? "READY, only the intake stows until START" : "CHECK THE ROBOT:");
        for (String fault : faults) telemetry.addLine("  " + fault);
        initTelemetry();
        robot.intake.telemetrize(telemetry); // "Intake pivot ... (servo 1.00)" says the stow went out
        telemetry.update();
        sleep(50);
    }

    @Override
    public void run() {
        super.run();
        long now = System.nanoTime();
        if (lastLoopNanos != 0) loopMs = (now - lastLoopNanos) / 1e6;
        lastLoopNanos = now;

        if (isAuto()) PoseStorage.save(robot.drive.pose(), alliance());
        AutoLive.pose(name(), robot.drive.pose()); // the web editor draws the robot there
        if ((now - lastLogNanos) / 1e9 >= LOG_EVERY_SEC) {
            lastLogNanos = now;
            log.row(robot.logRow(loopMs));
        }
    }

    @Override
    public void end() {
        if (log != null) log.close(); // null if init blew up before the log existed
    }
}
