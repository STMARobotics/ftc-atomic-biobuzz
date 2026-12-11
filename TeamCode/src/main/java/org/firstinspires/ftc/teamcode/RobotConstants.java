package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.util.ShotLookupTable;

// angles in degrees, TUNE = needs to be measured on the robot
// Anything here that isn't final can be changed live on the sim's settings page
public final class RobotConstants {

    private RobotConstants() {}

    public static final class HardwareNames {
        public static final String FLYWHEEL_MOTOR = "flywheelMotor"; // the flywheel, and its encoder is the rpm we read
        // the feeder on the turret (6000 rpm motor), still called flywheelMotor2 in the config
        public static final String FEEDER_MOTOR = "flywheelMotor2";
        public static final String TURRET_MOTOR = "turretMotor";
        public static final String TURRET_ENCODER = "yawEncoder";
        public static final String PIVOT_SERVO = "pivotServo";
        public static final String GATE_SERVO = "gateServo";
        public static final String FLOWER_SERVO = "flowerServo";
        public static final String POLLEN_HOOD_SERVO = "pollenHoodServo";
        public static final String NECTAR_HOOD_SERVO = "nectarHoodServo";
        public static final String INTAKE_MOTOR_RIGHT = "intakeMotorRight"; // the left one isn't plugged in
        public static final String LIMELIGHT = "limelight";

        private HardwareNames() {}
    }

    public static final class Debug {
        // extra telemetry that costs loop time (intake current is a separate hardware read)
        public static final boolean EXTRA_TELEMETRY = false;

        private Debug() {}
    }

    public static final class Battery {
        // the shooter feedforward is tuned at this voltage and scaled up as the battery drops
        public static final double NOMINAL_VOLTS = 12.0;
        // reading the battery is its own hardware call, so don't do it every loop
        public static final double READ_INTERVAL_MS = 250;

        // brownout guard: below START the drive slows down linearly, down to MIN_DRIVE_SCALE at
        // FLOOR. The hubs reset around 7V, losing a few inches/sec beats losing the robot. TUNE
        public static final double BROWNOUT_START_VOLTS = 9.0;
        public static final double BROWNOUT_FLOOR_VOLTS = 7.5;
        public static final double BROWNOUT_MIN_DRIVE_SCALE = 0.5;

        private Battery() {}
    }

    /**
     * Autos that wait for the Hive to tip before shooting (WaitForHiveTipCommand). Watches our tags' ty
     */
    public static final class HiveTip {
        // tags in view when we got there: they have to move up/down this much in the picture to count. TUNE
        public static final double MOVE_DEG = 4;
        // then it's settled once ty moves slower than this... TUNE: higher starts shooting sooner, mid-wobble
        public static final double SETTLED_DEG_PER_SEC = 5;
        // ...for this long. TUNE
        public static final double SETTLED_MS = 300;
        // how long after arriving it decides whether the tags were in view to begin with
        public static final double BASELINE_MS = 500;

        private HiveTip() {}
    }

    public static final class Limelight {
        public static final boolean ENABLED = true; // missing from the config just turns auto aim off
        // each pipeline only sees its own alliance's tags (set up in the Limelight web page).
        // Picked from the alliance chosen in INIT (B red, X blue), blue if none was picked
        public static final int BLUE_PIPELINE = 0;
        public static final int RED_PIPELINE = 1;
        // which tags to aim with, in order of preference. BIOBUZZ tags come in rows of 4 under each Cell (FTC SDK
        // AprilTagGameDatabase): 30-33 red scoring, 34-37 red audience, 38-41 blue audience, 42-45 blue scoring.
        // We aim at one row at a time: the first row in this list that's in view, and we stay on it while any of
        // its tags are in view
        public static final int[] RED_TARGET_IDS = {30, 31, 32, 33, 34, 35, 36, 37};
        public static final int[] BLUE_TARGET_IDS = {42, 43, 44, 45, 38, 39, 40, 41};
        public static final double MAX_STALENESS_MS = 100;
        public static final double ALIVE_STALENESS_MS = 500;

        // how far the camera tilts up. Only used to turn the Limelight's 3D positions into distance along the floor
        public static final double CAMERA_ANGLE_DEG = 25.0; // TUNE, measure it
        // distances stop here, past the end of the shot table anyway
        public static final double MAX_TARGET_DISTANCE_IN = 100;
        // how far the camera is out in front of the turret's axis, from the CAD
        public static final double CAMERA_FORWARD_IN = 6.2;

        // the tag is hidden when the seesaw is tipped toward us (can't score then).
        // it has to be seen this long in a row before we trust that we can score
        public static final double SEESAW_CONFIRM_MS = 300; // TUNE

        private Limelight() {}
    }

    public static final class Shooter {
        public static final double TICKS_PER_REV = 28;
        // the gate only opens while the flywheel is within this of the target, and closes the moment it isn't.
        // Smaller = more consistent shots but a slower fire rate (it waits out each ball's dip). TUNE
        public static final double SHOOT_DEADBAND_RPM = 100;

        // the turret's feeder runs at this whenever the flywheel's on. Flip REVERSED if it pushes balls back down
        public static final double FEEDER_POWER = 1.0;
        public static final boolean FEEDER_REVERSED = true; // TUNE, was the old second flywheel motor's direction

        // flywheel control, power = (kS + kV * target) * (12V / battery) + kP * error
        // TUNE in ShotTuner: kV first with kP at 0, bump it until the flywheel settles right on target
        public static final double kS = 0.0; // TUNE, power it takes just to get past the friction
        // a starting guess, the controller learns the rest ("Flywheel kV learned", copy it here once it's steady)
        public static final double kV = 0.000225; // TUNE, power per rpm at 12V: holding 4000 rpm takes about 0.9
        public static final double kP = 0.002; // TUNE, 100 rpm off = 0.2 power. Was 0.05 = bang-bang
        // how fast it learns the holding power: power per rpm off per second. Higher = locks on faster but can
        // wobble. TUNE
        public static final double kI = 0.004;
        // further below the target than this (spinning up, a ball just went through): full power until it's back.
        // Fastest possible recovery at any battery voltage. 0 = off
        public static final double BOOST_BELOW_RPM = 0; // TUNE

        // motor rpm, not wheel rpm. has to be below what it can actually reach (~4000) or there's
        // no power left to recover after each ball. TUNE, and retune the hoods if you change it
        public static final double SHOOT_RPM = 4000;
        // waiting for the turret to be on a tag, then shoot anyway: a camera that can't see tags shouldn't cost
        // the match. The turret doesn't search, so no point waiting long. A dead camera doesn't wait
        public static double AIM_WAIT_MS = 1000; // TUNE

        // shot counting: a ball going through pulls the flywheel down this far, then it recovers.
        // TUNE by watching "Shots fired" while feeding in ShotTuner
        public static final double SHOT_DIP_RPM = 250;
        public static final double SHOT_RECOVER_RPM = 100;
        // auto: a volley ends once the gate has been open this long with no ball going out (empty). TUNE:
        // shorter wastes less time, too short and a slow ball gets left behind
        public static final long EMPTY_AFTER_MS = 1200; // auto only. Feeding at half speed spaces balls out more


        // distance from the camera to the tag (in) -> flywheel rpm, pollen hood, nectar hood, flight time (sec)
        // From the sim's physics (gradlew -p sim shotTable), so it's only as true as the sim's guesses.
        // TUNE: replace these with real shots in ShotTuner. Past either end it uses the end point
        public static final ShotLookupTable SHOT_TABLE = new ShotLookupTable()
                .add(44.9, 4000, 0.8, 0.00, 0.80)
                .add(49.4, 4000, 0.8, 0.00, 0.80)
                .add(52, 4000, 0.76, 0.00, 0.80)
                .add(53, 4000, 0.78, 0.00, 0.80)
                .add(53.5, 4000, 0.80, 0.00, 0.80)
                .add(55.3, 4000, 0.76, 0.00, 0.80)
                .add(57, 4100, 0.68, 0.40, 0.80)
                .add(58, 4000, 0.80, 0.00, 0.68) // from here on only some angles go in
                .add(62, 4000, 0.74, 0.00, 0.76)
                .add(66, 4000, 0.72, 0.00, 0.76)
                .add(69, 4100, .74, .52, 0.80)
                .add(72, 4000, 0.72, 0.00, 0.80);

        // no tag in view: every shot uses the table at this distance. The camera can't see the tag from
        // up close, so close is the likely reason
        public static final double FIXED_DISTANCE_IN = 58; // TUNE
        // the shot distance (what the table is looked up with, LimelightSubsystem.getShotDistance): each new
        // camera frame moves it this much of the way, so a 1-2 in flicker doesn't twitch the hoods
        public static final double DISTANCE_SMOOTHING = 0.3;
        // tag gone for a moment: keep the last distance this long before falling back to FIXED_DISTANCE_IN
        public static final double DISTANCE_HOLD_SEC = 1.0;

        // shooting on the move (see ShotSolver). Not final so the sim can compare with it off, false just
        // points at the target
        public static boolean LEAD_SHOTS = false;
        // the camera turns with the turret, so too much lead puts the tags out of frame and we'd lose the
        // target. Past this the shot misses instead. Half the 3A's view plus a bit, since a tag past the
        // middle of the sticker is still in frame
        public static double MAX_LEAD_DEG = 28;
        // slower than this counts as standing still, so camera noise doesn't wiggle the aim
        public static double MIN_LEAD_SPEED_IN_PER_SEC = 4; // TUNE
        public static final double MAX_ROBOT_SPEED_IN_PER_SEC = 80; // nothing past this is real
        // gate open to the ball leaving, on top of the table's flight time
        public static final double FEED_DELAY_SEC = 0.05; // TUNE
        // no new frame for this long and we stop trusting the old one
        public static final double AIM_COAST_SEC = 0.3;
        // a frame this far from what we expected means something changed, start tracking over
        public static final double AIM_JUMP_IN = 15;
        // how much of each frame's surprise goes into position and velocity. More is faster and noisier, TUNE
        public static final double AIM_FILTER_POSITION = 0.45;
        public static final double AIM_FILTER_VELOCITY = 0.12;

        private Shooter() {}
    }

    public static final class Turret {
        // false keeps the motor at 0 (angle still shows in telemetry, handy for checking the encoder)
        public static final boolean ENABLED = true;

        // encoder volts measured with the turret pushed all the way against each hardstop.
        // Angle is 0 at the clockwise stop and ENCODER_RANGE_DEG at the counterclockwise stop
        public static final double CW_STOP_VOLTS = 0.533;
        public static final double CCW_STOP_VOLTS = 2.294;
        public static final double ENCODER_RANGE_DEG = 320; // travel between the stops

        // the target never goes past these, a few degrees off the real hardstops. TUNE
        public static final double MIN_ANGLE_DEG = 5;
        public static final double MAX_ANGLE_DEG = 315;

        public static final double FORWARD_ANGLE_DEG = 160; // TUNE, angle when it points straight ahead

        // the angle goes up counterclockwise (follows from the stop volts above, don't change)
        public static final boolean ENCODER_CLOCKWISE_POSITIVE = false;
        // flip if the turret runs AWAY from its target
        public static final boolean MOTOR_REVERSED = false;

        // motion profile: the setpoint moves toward the goal at most MAX_VEL, speeding up / slowing down at
        // MAX_ACCEL. power = kV * planned speed + kP * deg behind the plan + kS - kD * (speed - planned speed)
        // Not final: gamepad 2 tunes these live in ChunkMode, copy the numbers from telemetry back here
        public static double MAX_VEL = 960; // TUNE, deg/sec. Keep under about MAX_POWER / kV or it can't keep up
        public static double MAX_ACCEL = 2000; // TUNE, deg/sec^2. Lower = gentler starts and stops
        public static double kV = 0.0; // TUNE, power per deg/sec of planned speed
        public static double kP = 0.045; // TUNE, with the profile this only fixes small errors
        public static double kD = 0.003; // TUNE, power per deg/sec off the plan
        // D needs a clean speed. The analog encoder's is laggy and noisy, the motor's own encoder is much
        // better. Its cable has to be plugged into the hub (same port number as the motor)
        public static final boolean D_FROM_MOTOR_ENCODER = true;
        // turret degrees per motor encoder tick: goBILDA 312 rpm (537.7 ticks/rev) at 4:1. TUNE, the two
        // speeds in telemetry should match when it's moving
        public static final double DEG_PER_MOTOR_TICK = 360.0 / (537.7 * 4);
        public static double kS = 0.06; // TUNE, raise if it stops a few degrees short
        public static final double MAX_POWER = 0.6;
        // once it's within TOLERANCE_DEG it stops, and doesn't push again until it's RESTART_DEG off.
        // The gap is what stops it twitching back and forth over the target
        public static double TOLERANCE_DEG = 1.5; // TUNE
        public static double RESTART_DEG = 3.0; // TUNE, raise if it still twitches when on target
        // the plan got this far ahead of the turret (stuck, held by hand): start the plan over from where it is
        public static final double PROFILE_RESET_DEG = 30;
        // between camera frames (and with the tag out of view) keep pointing the same way on the field using
        // the gyro. false = camera only, like before (no swinging around past the stops while the tag's hidden).
        // Gamepad 2 B toggles it
        public static boolean FOLLOW_WITH_GYRO = true;
        // CHECK: turn the robot left (counterclockwise from above), "Robot heading" in the turret telemetry
        // should go UP. If it goes down, set this true (and the odometry needs fixing, field centric uses it too)
        public static final boolean GYRO_REVERSED = false;
        // also remember WHERE the tag is (camera distance + odometry), so it keeps pointing right while driving.
        // false = only which way it was, which goes wrong once the robot drives somewhere else
        public static boolean REMEMBER_TAG_POSITION = true;

        // lost the tag for this long: the turret stops where it is (power off). Short dropouts are normal, it
        // keeps tracking through those. Mid swing-around past the stops it finishes the swing first. TUNE
        public static double LOST_AFTER_SEC = 0.25;

        // the turret can't point into the gap between the stops. When the tag is in there it waits at
        // the nearer stop, and once the tag is this much closer to the other stop it swings around to it
        public static double WRAP_HYSTERESIS_DEG = 3; // small: too much and it parks at the stop that can't see the tag

        // camera says the tags are less than this off center: leave the target alone. TUNE
        public static double AIM_DEADBAND_DEG = 1.0;
        // each camera frame moves where we think the tag is only this fraction of the way, so frame-to-frame
        // jitter doesn't shake the turret. Changes bigger than AIM_SMOOTH_WITHIN_DEG are taken at once (the
        // tag really moved, or we just found it). 1 = off. TUNE: lower is steadier but slower to settle
        public static double AIM_SMOOTHING = 0.4;
        public static double AIM_SMOOTH_WITHIN_DEG = 4;

        // close enough to start shooting. TUNE
        public static double SHOOT_TOLERANCE_DEG = 4;

        // how fast the manual turret buttons move it
        public static final double MANUAL_SPEED_DEG_PER_SEC = 90; // TUNE

        private Turret() {}
    }

    public static final class Auto {
        // a path gives up (the auto moves on) once the robot's been slower than this...
        public static final double STALL_SPEED_IN_PER_SEC = 2; // TUNE
        public static final double STALL_TURN_DEG_PER_SEC = 10; // ...and not turning either (turn-in-place paths)
        public static final double STALL_SEC = 0.6; // ...for this long. TUNE: too short and a slow finish gives up early
        public static final double STALL_GRACE_SEC = 0.5; // the start of every path doesn't count

        private Auto() {}
    }

    public static final class IntakePivot {
        public static final boolean ENABLED = true; // false leaves the servo limp

        // servo positions, TUNE
        public static final double FULLY_STOWED = 1.0; // battle mode, also where it starts
        public static final double DEPLOYED = 0.0;

        // how long the pivot takes to get down, the flower waits this long before it deploys
        public static final double TRAVEL_MS = 400; // TUNE

        private IntakePivot() {}
    }

    public static final class Flower {
        public static final boolean ENABLED = true; // false and A does nothing, the servo holds stowed

        // servo positions, TUNE
        public static final double STOWED = 1.0;
        public static final double DEPLOYED = 0.0;

        private Flower() {}
    }

    public static final class IntakeWheels {
        public static final double TICKS_PER_REV = 537.7; // goBILDA 312 rpm

        // motor powers, TUNE. the intake pulls the battery down ~2V, drop these if the robot browns out
        public static final double INTAKE_POWER = 1.0;
        public static final double FEED_POWER = 1.0; // pushing balls through the gate into the shooter
        public static final double OUTTAKE_POWER = -1.0;

        // power ramps up at this rate instead of jumping, the jump is what sags the battery the most.
        // 4 = 0 to full in a quarter second. stopping is always instant
        public static final double RAMP_PER_SEC = 4.0; // TUNE

        private IntakeWheels() {}
    }

    public static final class ShooterGate {
        // servo positions, TUNE
        public static final double OPEN = 0.0;
        public static final double CLOSED = 1.0;

        private ShooterGate() {}
    }

    public static final class Drive {
        public static final double FULL_SPEED_SCALE = 1.0;
        public static final double SLOW_SPEED_SCALE = 0.5;

        // sticks get raised to this power: 2 = half stick is quarter speed (fine control),
        // 1 = linear (snappier). TUNE with the driver
        public static double STICK_EXPONENT = 2.0;

        // mecanum is fastest square to the way it's going, so when just driving around it eases to the nearest
        // 90 from field centric forward. Not while rotating by hand, intaking or shooting (see DriveCommand)
        public static boolean HEADING_BIAS = true;
        public static double BIAS_MIN_STICK = 0.6; // only when really going somewhere
        public static double BIAS_DELAY_SEC = 0.4; // after letting go of the turn stick
        // from the sim: square from 47 deg in 0.5 s, and past 0.7 turn power it doesn't get across the field any
        // sooner since turning takes speed from driving. TUNE with the driver
        public static double BIAS_kP = 0.05; // turn power per deg off
        public static double BIAS_MAX_TURN = 0.7;
        public static double BIAS_TOLERANCE_DEG = 1;

        private Drive() {}
    }
}
