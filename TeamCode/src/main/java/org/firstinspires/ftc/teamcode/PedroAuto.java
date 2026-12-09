package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Reusable Pedro Pathing helper for autonomous OpModes.
 *
 * Holds the Follower (drivetrain + localizer) and the shooter mechanism so every
 * autonomous can share the same setup and helper methods instead of copying code.
 * All movement uses Pedro Pathing (follower + paths), never direct motor power.
 *
 * ============================================================================
 *  ALL THE METHODS YOU CAN USE
 * ============================================================================
 *
 *  Create it once at the start of runOpMode():
 *      PedroAuto auto = new PedroAuto(hardwareMap, telemetry);
 *
 *  ---- Steps (put these inside sequential(...)) ----
 *
 *  auto.forward(inches)        Drive straight FORWARD this many inches. Keeps the same heading.
 *                              Always goes forward.                 Example: auto.forward(24)
 *
 *  auto.backward(inches)       Drive straight BACKWARD this many inches. Keeps the same heading.
 *                              Always goes backward.                Example: auto.backward(12)
 *
 *  auto.turnTo(heading)        Turn in place to face a FIELD heading in degrees, same numbers as
 *                              the Pedro visualizer: 90 = far wall, -90 = start wall,
 *                              180 = left, 0 = right.               Example: auto.turnTo(180)
 *
 *  auto.goTo(x, y)             Turn to face any field point (inches), then drive forward straight
 *                              to it. Skips if already within 2".   Example: auto.goTo(72, 72)
 *
 *  auto.goToGardenShort()      RED. Call at ~(57.23, 10.48): turn to 180, then drive forward to
 *                              the red garden (9.57, 9.5), about 0.5" off the wall. Intake runs on the drive and for
 *                              2.5 more seconds after arriving.
 *
 *  auto.goToGardenLong()       RED. Call at ~(56.85, 128.91) facing 90: back down to (58.28, 59.08),
 *                              then (57.23, 8.13), turn to 180, drive forward to (11.57, 9).
 *                              Intake runs only on the last drive (orange to green).
 *
 *  auto.goToBlueGardenShort()  BLUE version of goToGardenShort() (red route rotated 180°).
 *                              Call at ~(86.77, 133.52): turn to 0, drive to (134.43, 134.5),
 *                              intake 2.5 more seconds there.
 *
 *  auto.goToBlueGardenLong()   BLUE version of goToGardenLong() (red route rotated 180°).
 *                              Call at ~(87.15, 15.09) facing -90, ends at the blue garden (132.43, 135).
 *
 *  auto.closeShootingPosition()
 *                              From the garden (after goToGardenShort): backward 45.7", turn to
 *                              -90, backward 5", shoot 5 s, forward 4", turn to -60,
 *                              then park at (3, 98).
 *
 *  auto.goToRedParkingShort()  RED. From wherever the robot is: turn to face the red parking
 *                              spot (12, 105), then drive forward straight to it.
 *
 *  auto.shooter(seconds)       Spin up and shoot for this many seconds, then stop. Feeds
 *                              (transfer + intake) only when the shooter is up to speed.
 *                              Uses the RPM for 36" from ShooterRpmTable.
 *                                                                   Example: auto.shooter(7)
 *
 *  auto.shooter(seconds, inches)  Same, but the RPM comes from ShooterRpmTable for that
 *                              distance to the AprilTag.            Example: auto.shooter(7, 48)
 *
 *  auto.intake(seconds)        Run the intake (0.50) for this many seconds, then stop.
 *                                                                   Example: auto.intake(3)
 *
 *  auto.waitSeconds(seconds)   Wait this many seconds, then go to the next step. The robot holds
 *                              its position.                        Example: auto.waitSeconds(1)
 *
 *  ---- Direct methods (call these yourself, NOT inside sequential) ----
 *
 *  new PedroAuto(hardwareMap, telemetry)
 *                              Set up the follower, shooter, transfer and intake (once).
 *  auto.setStartPose(pose)     Tell the robot where it starts (during INIT and after PLAY).
 *  auto.update()               Call once EVERY loop (INIT and main) - this makes everything run.
 *  auto.init(this, start, camera)
 *                              The whole INIT loop in one line: until PLAY is pressed, keeps the
 *                              start pose locked, calls update(), and shows status, AprilTag
 *                              found (true/false) and the pose on the Driver Hub.
 *  auto.stopAll()              Stop EVERYTHING: cancel the rest of the routine, stop driving
 *                              (Pedro), and turn off shooter, transfer, intake.
 *  auto.stopShooter()          Stop shooter, transfer and intake immediately.
 *  auto.stopIntake()           Stop the intake immediately.
 *  auto.showPose()             Add X, Y, heading to telemetry.
 *  auto.getPose()              Where the robot is right now.
 *  auto.getShooterRPM()        Shooter speed right now.
 *  auto.getFollower()          The Pedro Pathing follower (advanced use).
 *
 *  ---- Settings (the constants just below) ----
 *
 *  SHOOTER_POWER, TRANSFER_POWER, INTAKE_POWER, SHOOTER_READY_RPM, INTAKE_ONLY_POWER,
 *  FIELD_SIZE, ALREADY_THERE_INCHES,
 *  GARDEN_LONG_YELLOW_X/Y, GARDEN_LONG_ORANGE_X/Y, GARDEN_LONG_GREEN_X/Y,
 *  GARDEN_LONG_DRIVE_DEG, GARDEN_LONG_END_DEG,
 *  GARDEN_SHORT_START_X/Y, GARDEN_SHORT_END_X/Y, GARDEN_SHORT_END_DEG, GARDEN_SHORT_EXTRA_INTAKE_MS,
 *  PARK_SHORT_START_X/Y, PARK_SHORT_END_X/Y,
 *  TURN_TOLERANCE_DEG, TURN_TIMEOUT_MS
 *
 *  ---- Example OpMode loop ----
 *
 *   PedroAuto auto = new PedroAuto(hardwareMap, telemetry);
 *   while (!isStarted() && !isStopRequested()) { auto.setStartPose(start); auto.update(); }
 *   auto.setStartPose(start);
 *   Scheduler.schedule(sequential(auto.forward(24), auto.shooter(7), auto.intake(3)));
 *   while (opModeIsActive()) { auto.update(); telemetry.update(); }
 *   auto.stopAll();
 * ============================================================================
 */
public class PedroAuto {

    // ---------------- Shooter settings (same as the TeleOp in AprilTagtrackingFTC1) ----------------
    public static final double SHOOTER_POWER = 0.535;   // shooter flywheel power
    public static final double TRANSFER_POWER = 0.51;   // feeds game pieces into the shooter
    public static final double INTAKE_POWER = 0.40;     // pushes game pieces while shooting
    public static final double SHOOTER_READY_RPM = 27;  // feed only once the shooter is above this

    // ---------------- Intake settings (same as the TeleOp left trigger in AprilTagtrackingFTC1) ----------------
    public static final double INTAKE_ONLY_POWER = 0.50; // intake power when just picking up game pieces

    // ---------------- Field locations ----------------
    // Routes below are written for RED. BLUE versions are worked out automatically by
    // rotating 180° around the field center: (x, y, heading) -> (144 - x, 144 - y, heading + 180).
    public static final double FIELD_SIZE = 144;           // field is 144" x 144"
    public static final double ALREADY_THERE_INCHES = 2.0; // closer than this = already at the spot, skip the move

    // goToGardenLong() route (from the Pedro visualizer): start far end -> yellow -> orange -> green
    public static final double GARDEN_LONG_YELLOW_X = 58.28;  // waypoint 1 (middle of the field)
    public static final double GARDEN_LONG_YELLOW_Y = 59.08;
    public static final double GARDEN_LONG_ORANGE_X = 57.23;  // waypoint 2 (turn to 180 here)
    public static final double GARDEN_LONG_ORANGE_Y = 8.13;
    public static final double GARDEN_LONG_GREEN_X = 11.57;   // end: the garden
    public static final double GARDEN_LONG_GREEN_Y = 9;       // was 2.63 (too close to the wall)
    public static final double GARDEN_LONG_DRIVE_DEG = 90;    // heading while backing down the field
    public static final double GARDEN_LONG_END_DEG = 180;     // heading from orange to green (intake first)

    // goToGardenShort() route: call it when the robot is at about (57.23, 10.48)
    public static final double GARDEN_SHORT_START_X = 57.23;  // where the robot should be when called
    public static final double GARDEN_SHORT_START_Y = 10.48;
    public static final double GARDEN_SHORT_END_X = 9.57;     // end: the garden (was 11.57, moved 2" further forward)
    public static final double GARDEN_SHORT_END_Y = 9.5;      // 18"-wide robot facing 180: side touches the wall at Y=9,
                                                              // so 9.5 leaves about a 0.5" gap (lower = closer, 9 = touching)
    public static final double GARDEN_SHORT_END_DEG = 180;    // turn to this, then drive in (intake first)
    public static final double GARDEN_SHORT_EXTRA_INTAKE_MS = 2500; // keep intaking this long after arriving

    // goToRedParkingShort() route: turn to face the spot, then drive forward to it
    public static final double PARK_SHORT_START_X = 55.27;  // where PedroAutoTest's routine ends (reference only)
    public static final double PARK_SHORT_START_Y = 9.5;
    public static final double PARK_SHORT_END_X = 12;       // end: the red parking zone
    public static final double PARK_SHORT_END_Y = 105;

    // ---------------- Turn-in-place settings ----------------
    public static final double TURN_TOLERANCE_DEG = 2.0; // close enough to the target heading
    public static final double TURN_TIMEOUT_MS = 2500;   // give up turning after this long

    private final Follower follower;
    private final Telemetry telemetry;

    private final DcMotorEx shooterMotor;
    private final DcMotor transferMotor;
    private final DcMotor intakeMotor;

    /**
     * Creates the helper, sets up the Pedro Pathing follower and the shooter mechanism.
     *
     * @param hardwareMap the OpMode's hardwareMap
     * @param telemetry   the OpMode's telemetry (for status messages)
     */
    public PedroAuto(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        Scheduler.reset();                           // clear commands from any previous run
        this.follower = Constants.create(hardwareMap);

        // Shooter mechanism (config names match the TeleOp)
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooter_motor");
        transferMotor = hardwareMap.get(DcMotor.class, "transfer_motor");
        intakeMotor = hardwareMap.get(DcMotor.class, "intake_motor");
        shooterMotor.setDirection(DcMotor.Direction.FORWARD);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER); // needed for setVelocity() (RPM control)
        transferMotor.setDirection(DcMotor.Direction.REVERSE);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setDirection(DcMotor.Direction.REVERSE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    // ---------------- Pedro Pathing basics ----------------

    /** Gives direct access to the follower if an OpMode needs it. */
    public Follower getFollower() {
        return follower;
    }

    /** Tells the robot where it is on the field (call during INIT and right after PLAY). */
    public void setStartPose(Pose startPose) {
        follower.setPose(startPose);
    }

    /** Current robot pose (x, y in inches; heading in radians). */
    public Pose getPose() {
        return follower.pose();
    }

    /** Call once every loop: updates the follower and runs scheduled commands. */
    public void update() {
        follower.update();
        Scheduler.execute();
    }

    /**
     * Stops EVERYTHING right now:
     *  - cancels every scheduled step (the rest of the routine will not run)
     *  - stops the drivetrain through Pedro Pathing (follower.stop())
     *  - turns off the shooter, transfer and intake
     *
     * Call it directly in your OpMode (not inside sequential), for example
     * at the end of the OpMode or when something goes wrong:
     *   auto.stopAll();
     */
    public void stopAll() {
        Scheduler.reset();   // cancel all running/scheduled steps
        follower.stop();     // stop driving (Pedro Pathing)
        stopShooter();       // shooter, transfer and intake off
    }

    /**
     * Adds the robot's position and heading to telemetry, plus the intake / transfer / shooter
     * power so you can see when each one is on (call telemetry.update() yourself).
     */
    public void showPose() {
        telemetry.addData("X (in)", "%.2f", follower.pose().x());
        telemetry.addData("Y (in)", "%.2f", follower.pose().y());
        telemetry.addData("Heading (deg)", "%.2f", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Intake power", "%.2f", intakeMotor.getPower());
        telemetry.addData("Transfer power", "%.2f", transferMotor.getPower());
        telemetry.addData("Shooter power", "%.2f", shooterMotor.getPower());
    }

    // ---------------- INIT loop ----------------

    /**
     * The whole INIT loop: runs until PLAY (or STOP) is pressed.
     * Every loop it locks the start pose, calls update(), and shows the status,
     * whether the camera sees an AprilTag, and the robot's pose on the Driver Hub.
     *
     * Call it in runOpMode() right after creating PedroAuto and Camera:
     *     auto.init(this, start, camera);
     *
     * @param opMode the OpMode (pass "this")
     * @param start  where the robot starts on the field
     * @param camera the Limelight camera
     */
    public void init(LinearOpMode opMode, Pose start, Camera camera) {
        while (!opMode.isStarted() && !opMode.isStopRequested()) {
            setStartPose(start);
            update();
            telemetry.addData("Status", "INIT - Locked to Starting Coordinates");
            telemetry.addData("AprilTag found", camera.isAprilTagFound());
            showPose();
            telemetry.update();
        }
    }

    // ---------------- Wait ----------------

    /**
     * Waits the given number of seconds, then moves on to the next step.
     * The robot holds its position (Pedro keeps it at the end of the last path).
     *
     * Example: auto.waitSeconds(1) waits 1 second; auto.waitSeconds(0.5) waits half a second.
     *
     * Returns a Command: put it inside sequential(...) between other steps.
     */
    public Command waitSeconds(double seconds) {
        return waitMs(Math.max(0, seconds) * 1000);   // negative numbers are treated as 0
    }

    // ---------------- Movement (Pedro Pathing) ----------------

    /**
     * Drives the robot straight FORWARD (the way its front is facing) by the given
     * number of inches, using Pedro Pathing. Keeps the same heading the whole way.
     * Always goes forward: a negative number is treated as positive.
     *
     * Example: auto.forward(24) drives 24 inches forward.
     *
     * Returns a Command: put it inside sequential(...) like any other step.
     */
    public Command forward(double inches) {
        double distance = Math.abs(inches);   // forward only, never backward

        return lazy(() -> {
            // Read where the robot is right when this step starts
            Pose start = follower.pose();
            double heading = start.heading();

            // Point that is 'distance' straight ahead of the robot's front
            Pose target = new Pose(
                    start.x() + distance * Math.cos(heading),
                    start.y() + distance * Math.sin(heading),
                    heading
            );

            // Straight Pedro path, heading stays the same
            Path path = Paths.line(start, target).constant(heading);
            return follow(follower, path);
        });
    }

    /**
     * Drives the robot straight BACKWARD (the way its back is facing) by the given
     * number of inches, using Pedro Pathing. Keeps the same heading the whole way,
     * so the robot's front keeps facing the same direction while it backs up.
     * Always goes backward: a negative number is treated as positive.
     *
     * Example: auto.backward(12) drives 12 inches backward.
     *
     * Returns a Command: put it inside sequential(...) like any other step.
     */
    public Command backward(double inches) {
        double distance = Math.abs(inches);   // backward only, never forward

        return lazy(() -> {
            // Read where the robot is right when this step starts
            Pose start = follower.pose();
            double heading = start.heading();

            // Point that is 'distance' straight behind the robot's back
            Pose target = new Pose(
                    start.x() - distance * Math.cos(heading),
                    start.y() - distance * Math.sin(heading),
                    heading
            );

            // Straight Pedro path, heading stays the same (robot backs up without turning)
            Path path = Paths.line(start, target).constant(heading);
            return follow(follower, path);
        });
    }

    /**
     * Long route to the garden, from the far end of the field (start around (56.85, 128.91)
     * facing 90). Uses Pedro Pathing, matching the visualizer path:
     *  1. Backs straight down to yellow (58.28, 59.08), still facing 90.
     *  2. Backs straight down to orange (57.23, 8.13), still facing 90.
     *  3. Turns in place to face 180.
     *  4. Drives forward to green (11.57, 9), facing 180, WITH THE INTAKE RUNNING.
     * The intake only runs on step 4 (orange to green) and stops when it arrives.
     *
     * Example: auto.goToGardenLong()
     *
     * Returns a Command: put it inside sequential(...) like any other step.
     */
    public Command goToGardenLong() {
        return gardenLong(false);
    }

    /**
     * BLUE version of goToGardenLong(): the same route, rotated 180° around the field
     * center (worked out automatically from the red waypoints). Start around (87.15, 15.09)
     * facing -90, back up to (85.72, 84.92) and (86.77, 135.87), turn to 0,
     * then drive forward to the blue garden (132.43, 135) with the intake running.
     *
     * Example: auto.goToBlueGardenLong()
     */
    public Command goToBlueGardenLong() {
        return gardenLong(true);
    }

    /** Builds the long garden route. blue = true rotates every red point to the blue side. */
    private Command gardenLong(boolean blue) {
        return lazy(() -> {
            double drive = fieldHeading(GARDEN_LONG_DRIVE_DEG, blue);
            double end = fieldHeading(GARDEN_LONG_END_DEG, blue);

            Pose start = follower.pose();
            Pose startFacing = new Pose(start.x(), start.y(), drive);
            Pose yellow = fieldPose(GARDEN_LONG_YELLOW_X, GARDEN_LONG_YELLOW_Y, drive, blue);
            Pose orange = fieldPose(GARDEN_LONG_ORANGE_X, GARDEN_LONG_ORANGE_Y, drive, blue);
            Pose orangeTurned = fieldPose(GARDEN_LONG_ORANGE_X, GARDEN_LONG_ORANGE_Y, end, blue);
            Pose green = fieldPose(GARDEN_LONG_GREEN_X, GARDEN_LONG_GREEN_Y, end, blue);

            return sequential(
                    instant(this::stopIntake),                                          // 0. make sure the intake is OFF
                    follow(follower, Paths.line(startFacing, yellow).constant(drive)),  // 1. back to yellow
                    follow(follower, Paths.line(yellow, orange).constant(drive)),       // 2. back to orange
                    instant(this::stopIntake),                                          //    intake still OFF
                    turnInPlace(orangeTurned),                                          // 3. turn (red 180 / blue 0)
                    deadline(                                                           // 4. forward into the garden...
                            follow(follower, Paths.line(orangeTurned, green).constant(end)),
                            infinite(this::runIntake)                                   //    ...with the intake running
                    ),
                    instant(this::stopIntake)   // stop the intake once at the garden
            );
        });
    }

    /**
     * Short route to the garden. Call it when the robot is at about
     * (GARDEN_SHORT_START_X, GARDEN_SHORT_START_Y) = (57.23, 10.48). Uses Pedro Pathing:
     *  1. Turns in place to face 180.
     *  2. Drives forward to the garden (9.57, 9.5), facing 180, WITH THE INTAKE RUNNING.
     *     Y = 9.5 keeps the 18"-wide robot about 0.5" off the start wall (no collision).
     *  3. Keeps the intake running for 2.5 more seconds at the garden (GARDEN_SHORT_EXTRA_INTAKE_MS).
     *  4. Stops the intake.
     * The intake is off during the turn. It does NOT drive to the start point first.
     *
     * Example: auto.goToGardenShort()
     *
     * Returns a Command: put it inside sequential(...) like any other step.
     */
    public Command goToGardenShort() {
        return gardenShort(false);
    }

    /**
     * BLUE version of goToGardenShort(): the same route, rotated 180° around the field
     * center (worked out automatically from the red waypoints). Call it when the robot is
     * at about (86.77, 133.52): turn to 0, then drive forward to the blue garden (134.43, 134.5)
     * with the intake running, then keep intaking 2.5 more seconds there.
     *
     * Example: auto.goToBlueGardenShort()
     */
    public Command goToBlueGardenShort() {
        return gardenShort(true);
    }

    /** Builds the short garden route. blue = true rotates every red point to the blue side. */
    private Command gardenShort(boolean blue) {
        return lazy(() -> {
            double end = fieldHeading(GARDEN_SHORT_END_DEG, blue);

            Pose here = follower.pose();
            Pose turned = new Pose(here.x(), here.y(), end);
            Pose garden = fieldPose(GARDEN_SHORT_END_X, GARDEN_SHORT_END_Y, end, blue);

            return sequential(
                    instant(this::stopIntake),                                 // 0. make sure the intake is OFF for the turn
                    turnInPlace(turned),                                       // 1. turn (red 180 / blue 0)
                    deadline(                                                  // 2. forward into the garden...
                            follow(follower, Paths.line(turned, garden).constant(end)),
                            infinite(this::runIntake)                          //    ...with the intake running
                    ),
                    race(                                                      // 3. at the garden: keep intaking...
                            infinite(this::runIntake),
                            waitMs(GARDEN_SHORT_EXTRA_INTAKE_MS)               //    ...for 2.5 more seconds
                    ),
                    instant(this::stopIntake)   // 4. stop the intake
            );
        });
    }

    // ---------------- Red -> Blue (field is the same, rotated 180° around the center) ----------------

    /**
     * Turns a RED field point into a Pose. If blue is true, rotates it to the BLUE side:
     *   blue x = 144 - x,  blue y = 144 - y  (heading is passed in already converted).
     */
    private Pose fieldPose(double redX, double redY, double headingRad, boolean blue) {
        if (blue) {
            return new Pose(FIELD_SIZE - redX, FIELD_SIZE - redY, headingRad);
        }
        return new Pose(redX, redY, headingRad);
    }

    /**
     * Turns a RED heading (degrees) into radians. If blue is true, adds 180°
     * (e.g. red 180 -> blue 0, red 90 -> blue -90). Result is wrapped to [-180°, 180°].
     */
    private double fieldHeading(double redDegrees, boolean blue) {
        double rad = Math.toRadians(blue ? redDegrees + 180 : redDegrees);
        return Math.atan2(Math.sin(rad), Math.cos(rad));
    }

    /**
     * Goes from the garden back to the close shooting position (Pedro Pathing).
     * Call it right after goToGardenShort() (robot at about (9.57, 9.5) facing 180):
     *  1. Drive backward 45.7" (back along the start wall).
     *  2. Turn in place to -90 (back of the robot / shooter toward the field).
     *  3. Drive backward 5".
     *  4. Shoot for 5 seconds.
     *  5. Drive forward 4" (ends at about (55.27, 9.5), facing -90).
     *  6. Turn to -60.
     *  7. Go to the parking zone (3, 98).
     *
     * Example: auto.closeShootingPosition()
     *
     * Returns a Command: put it inside sequential(...) like any other step.
     */
    public Command closeShootingPosition() {
        return sequential(
                backward(45.7),
                turnTo(-90),
                backward(5),
                shooter(5),
                forward(4),    // ends at about (55.27, 9.5), facing -90
                turnTo(-60),
                goTo(3, 98)    // parking zone
        );
    }

    /**
     * Short route to the RED parking zone (PARK_SHORT_END_X, PARK_SHORT_END_Y) = (12, 105).
     * Works from wherever the robot is; in PedroAutoTest it starts at about (55.27, 9.5) facing -90.
     * Uses Pedro Pathing:
     *  1. Turns in place to face the parking spot (about 114° from (55.27, 9.5)).
     *  2. Drives forward straight to (12, 105) (about 105" from (55.27, 9.5)).
     * It parks facing the direction it drove. Skips the move if already within 2".
     *
     * Example: auto.goToRedParkingShort()
     *
     * Returns a Command: put it inside sequential(...) like any other step.
     */
    public Command goToRedParkingShort() {
        return lazy(() -> {
            List<Command> moves = turnAndDrive(follower.pose(), PARK_SHORT_END_X, PARK_SHORT_END_Y); // turn, then forward
            if (moves.isEmpty()) {
                return instant(() -> telemetry.addData("Parking", "Already there, skipped"));
            }
            return sequential(moves.toArray(new Command[0]));
        });
    }


    /**
     * Drives to any field point (x, y) in inches, using Pedro Pathing:
     *  1. Turns in place to face the point.
     *  2. Drives forward in a straight line to it (front first).
     * Skips the move if already within ALREADY_THERE_INCHES.
     * Works from wherever the robot is when this step starts.
     *
     * Example: auto.goTo(72, 72) drives to the middle of the field.
     *
     * Returns a Command: put it inside sequential(...) like any other step.
     */
    public Command goTo(double x, double y) {
        return lazy(() -> {
            List<Command> moves = turnAndDrive(follower.pose(), x, y);
            if (moves.isEmpty()) {
                return instant(() -> telemetry.addData("goTo", "Already there, skipped"));
            }
            return sequential(moves.toArray(new Command[0]));
        });
    }

    /**
     * Shared Pedro movement used by goTo():
     * returns [turn to face (x, y), drive forward to (x, y)],
     * or an empty list if the robot is already within ALREADY_THERE_INCHES.
     */
    private List<Command> turnAndDrive(Pose start, double x, double y) {
        List<Command> moves = new ArrayList<>();
        double distance = Math.hypot(x - start.x(), y - start.y());
        if (distance < ALREADY_THERE_INCHES) {
            return moves;   // already there
        }

        double facePoint = Math.atan2(y - start.y(), x - start.x());
        Pose turned = new Pose(start.x(), start.y(), facePoint);  // same spot, facing the point
        Pose arrived = new Pose(x, y, facePoint);

        moves.add(turnInPlace(turned));                                                 // turn
        moves.add(follow(follower, Paths.line(turned, arrived).constant(facePoint)));   // forward
        return moves;
    }

    /**
     * Turns the robot in place to face a FIELD heading, using Pedro Pathing.
     * The robot stays on the same X/Y spot while it turns.
     * Headings are the same as the Pedro visualizer:
     *   90 = toward the far wall, -90 = toward the start wall,
     *   180 = left, 0 = right.
     * Turns the shortest way around. Finishes when within TURN_TOLERANCE_DEG,
     * or after TURN_TIMEOUT_MS so it can never get stuck.
     *
     * Example: auto.turnTo(180) turns to face left.
     *
     * Returns a Command: put it inside sequential(...) like any other step.
     */
    public Command turnTo(double headingDegrees) {
        return lazy(() -> {
            Pose here = follower.pose();
            Pose target = new Pose(here.x(), here.y(), Math.toRadians(headingDegrees));
            return turnInPlace(target);
        });
    }

    /**
     * Turns the robot in place to the target pose's heading (holding its X/Y) with Pedro,
     * finishing when the heading is within TURN_TOLERANCE_DEG or after TURN_TIMEOUT_MS.
     */
    private Command turnInPlace(Pose target) {
        return sequential(
                hold(follower, target),
                race(
                        waitUntil(() -> headingErrorDeg(target.heading()) < TURN_TOLERANCE_DEG),
                        waitMs(TURN_TIMEOUT_MS)
                )
        );
    }

    /** Absolute heading error in degrees, using the shortest way around the circle. */
    private double headingErrorDeg(double targetRad) {
        double diff = follower.pose().heading() - targetRad;
        diff = Math.atan2(Math.sin(diff), Math.cos(diff)); // wrap to [-pi, pi]
        return Math.abs(Math.toDegrees(diff));
    }

    // ---------------- Shooter ----------------

    /**
     * Spins up and shoots for the given number of seconds, then stops.
     *
     * Every loop it does the same if-check as the TeleOp right bumper:
     *  - shooter held at the ShooterRpmTable RPM for 36" (velocity control)
     *  - if the shooter has reached that RPM -> transfer + intake feed
     *  - otherwise -> transfer + intake wait
     *
     * Example: auto.shooter(7) shoots for 7 seconds.
     *
     * Returns a Command: put it inside sequential(...) like any other step.
     */
    public Command shooter(double seconds) {
        return shooter(seconds, ShooterRpmTable.DEFAULT_DISTANCE_IN);
    }

    /**
     * Same as shooter(seconds), but the shooter RPM is picked from ShooterRpmTable
     * for the given distance to the AprilTag (inches), using velocity control.
     * Feeds once the shooter reaches ShooterRpmTable.READY_FRACTION of that RPM.
     *
     * Example: auto.shooter(7, 48) shoots for 7 seconds at the RPM for 48".
     *
     * Returns a Command: put it inside sequential(...) like any other step.
     */
    public Command shooter(double seconds, double distanceInches) {
        double targetRPM = ShooterRpmTable.rpmForDistance(distanceInches);
        return sequential(
                race(
                        // runs every loop...
                        infinite(() -> {
                            shooterMotor.setVelocity(ShooterRpmTable.rpmToDegreesPerSecond(targetRPM), AngleUnit.DEGREES);
                            double shooterRPM = getShooterRPM();
                            boolean ready = ShooterRpmTable.isReady(shooterRPM, targetRPM);

                            if (ready) {
                                // Shooter is up to speed: feed game pieces into it
                                transferMotor.setPower(TRANSFER_POWER);
                                intakeMotor.setPower(INTAKE_POWER);
                            } else {
                                // Still spinning up: don't feed yet
                                transferMotor.setPower(0);
                                intakeMotor.setPower(0);
                            }

                            telemetry.addData("Shooter RPM", "%.1f / target %.1f (%.0f in)", shooterRPM, targetRPM, distanceInches);
                            telemetry.addData("Shooter", ready ? "FEEDING" : "Spinning up");
                        }),
                        // ...until the time is up
                        waitMs(seconds * 1000)
                ),
                instant(this::stopShooter)
        );
    }

    /** Stops the shooter, transfer and intake. */
    public void stopShooter() {
        shooterMotor.setPower(0);
        transferMotor.setPower(0);
        intakeMotor.setPower(0);
    }

    /** Shooter speed in RPM, calculated the same way as the TeleOp. */
    public double getShooterRPM() {
        return Math.abs(shooterMotor.getVelocity(AngleUnit.DEGREES) / 6.0);
    }

    // ---------------- Intake ----------------

    /**
     * Runs the intake for the given number of seconds, then stops it.
     *
     * Same as the TeleOp left trigger: intake at 0.50, shooter and transfer off.
     *
     * Example: auto.intake(3) runs the intake for 3 seconds.
     *
     * Returns a Command: put it inside sequential(...) like any other step.
     */
    public Command intake(double seconds) {
        return sequential(
                race(
                        // runs every loop...
                        infinite(this::runIntake),
                        // ...until the time is up
                        waitMs(seconds * 1000)
                ),
                instant(this::stopIntake)
        );
    }

    /** One loop of intake-only mode (same as the TeleOp left trigger). */
    private void runIntake() {
        shooterMotor.setPower(0);
        transferMotor.setPower(0);
        intakeMotor.setPower(INTAKE_ONLY_POWER);
        telemetry.addData("Intake", "RUNNING (%.2f)", INTAKE_ONLY_POWER);
    }

    /** Stops the intake. */
    public void stopIntake() {
        intakeMotor.setPower(0);
    }
}
