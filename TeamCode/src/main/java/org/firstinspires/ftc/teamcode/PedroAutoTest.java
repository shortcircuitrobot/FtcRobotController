package org.firstinspires.ftc.teamcode;

/*
 * ============================================================================
 *  PedroAuto - ALL THE METHODS YOU CAN USE
 * ============================================================================
 *
 *  Create it once at the start of runOpMode():
 *      PedroAuto auto = new PedroAuto(hardwareMap, telemetry);
 *
 *  ---- Steps (put these inside sequential(...)) ----
 *
 *  auto.forward(inches)      Drive straight FORWARD this many inches (Pedro Pathing).
 *                            Keeps the same heading. Always goes forward.
 *                            Example: auto.forward(24)
 *
 *  auto.backward(inches)     Drive straight BACKWARD this many inches (Pedro Pathing).
 *                            Keeps the same heading. Always goes backward.
 *                            Example: auto.backward(12)
 *
 *  auto.turnTo(heading)      Turn in place to face a FIELD heading in degrees (Pedro Pathing),
 *                            same numbers as the Pedro visualizer:
 *                            90 = far wall, -90 = start wall, 180 = left, 0 = right.
 *                            Example: auto.turnTo(180)
 *
 *  auto.goToGardenLong()     Long route to the garden from the far end (start ~(56.85, 128.91),
 *                            facing 90) (Pedro Pathing): back down to (58.28, 59.08), then
 *                            (57.23, 8.13), turn to 180, drive forward to (11.57, 9).
 *                            Intake runs only on the last drive (orange to green).
 *
 *  auto.goToGardenShort()    Short route to the garden. Call it when the robot is at about
 *                            (57.23, 10.48) (Pedro Pathing): turn to 180, then drive forward
 *                            to (9.57, 9.5), about 0.5" off the wall. Intake runs on the drive and for 2.5 more
 *                            seconds after arriving.
 *
 *  auto.goToBlueGardenLong()   BLUE version of goToGardenLong() - same route rotated 180°
 *                              (worked out automatically from the red waypoints).
 *                              Start ~(87.15, 15.09) facing -90, ends at the blue garden (132.43, 135).
 *
 *  auto.goToBlueGardenShort()  BLUE version of goToGardenShort() - same route rotated 180°.
 *                              Call it at ~(86.77, 133.52): turn to 0, drive to (134.43, 134.5),
 *                              intake 2.5 more seconds there.
 *
 *  auto.closeShootingPosition()  From the garden (after goToGardenShort): drive backward 45.7",
 *                              turn to -90, drive backward 5", shoot 5 s, forward 4",
 *                              turn to -60, then park at (3, 98).
 *
 *  auto.goToRedParkingShort()  Short route to the RED parking zone (Pedro Pathing): from wherever
 *                              the robot is, turn to face (12, 105), then drive forward straight to it.
 *
 *  auto.goTo(x, y)           Turn to face any field point (inches), then drive forward
 *                            straight to it (Pedro Pathing). Skips if already within 2".
 *                            Example: auto.goTo(72, 72)
 *
 *  auto.shooter(seconds)     Spin up and shoot for this many seconds, then stop.
 *                            Feeds (transfer + intake) only when the shooter is up to speed.
 *                            Example: auto.shooter(7)
 *
 *  auto.intake(seconds)      Run the intake (0.50) for this many seconds, then stop.
 *                            Example: auto.intake(3)
 *
 *  auto.waitSeconds(seconds) Wait this many seconds, then go to the next step.
 *                            The robot holds its position.
 *                            Example: auto.waitSeconds(1)
 *
 *  ---- Other methods (call directly, not inside sequential) ----
 *
 *  auto.setStartPose(pose)   Tell the robot where it starts (during INIT and after PLAY).
 *  auto.update()             Call once every loop - this is what makes everything run.
 *  auto.init(this, start, camera)
 *                            The whole INIT loop in one line: until PLAY, locks the start
 *                            pose, calls update(), shows AprilTag found + pose.
 *  auto.showPose()           Add X, Y, heading to telemetry.
 *  auto.getPose()            Where the robot is right now.
 *  auto.getShooterRPM()      Shooter speed right now.
 *  auto.stopAll()            Stop EVERYTHING: cancel the rest of the routine, stop
 *                            driving (Pedro), and turn off shooter, transfer, intake.
 *  auto.stopShooter()        Stop shooter, transfer and intake immediately.
 *  auto.stopIntake()         Stop the intake immediately.
 *  auto.getFollower()        The Pedro Pathing follower (advanced use).
 *
 *  ---- Settings (change them at the top of PedroAuto.java) ----
 *
 *  SHOOTER_POWER, TRANSFER_POWER, INTAKE_POWER, SHOOTER_READY_RPM,
 *  INTAKE_ONLY_POWER, FIELD_SIZE, ALREADY_THERE_INCHES,
 *  GARDEN_LONG_YELLOW_X/Y, GARDEN_LONG_ORANGE_X/Y, GARDEN_LONG_GREEN_X/Y,
 *  GARDEN_LONG_DRIVE_DEG, GARDEN_LONG_END_DEG,
 *  GARDEN_SHORT_START_X/Y, GARDEN_SHORT_END_X/Y, GARDEN_SHORT_END_DEG, GARDEN_SHORT_EXTRA_INTAKE_MS,
 *  PARK_SHORT_START_X/Y, PARK_SHORT_END_X/Y,
 *  TURN_TOLERANCE_DEG, TURN_TIMEOUT_MS
 *
 * ============================================================================
 */

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "PedroAutoTest", group = "Autonomous")
public class PedroAutoTest extends LinearOpMode {

    // Start: same spot as AutoRedWait, FRONT facing the starting wall (-90°)
    private final Pose start = PoseFactory.degrees().of(57.481, 8.5268, -90);

    // Saved camera answer: true = AprilTag was found, false = not found.
    // Filled in ONCE right after the first shot, used after the garden.
    private boolean tagFound = false;

    @Override
    public void runOpMode() {
        PedroAuto auto = new PedroAuto(hardwareMap, telemetry);
        Camera camera = new Camera(hardwareMap);   // connects to the Limelight

        // INIT: keep the starting pose locked until PLAY (calls update() every loop)
        auto.init(this, start, camera);

        waitForStart();
        if (isStopRequested()) return;

        auto.setStartPose(start);

        // Test routine
        schedule(sequential(
                auto.backward(5),   // drive away from the wall
                auto.shooter(5),    // shoot for 5 seconds

                // Check the camera ONCE and save the answer (no if here - the robot keeps going)
                instant(() -> tagFound = camera.isAprilTagFound()),

                // The rest of the routine runs either way
                auto.forward(4),        // -> about (57.5, 10.5), the short-route start
                auto.goToGardenShort(), // turn to 180, drive into the garden (intake on that drive)

                // After the garden: look at the saved answer
                lazy(() -> {
                    if (tagFound) {
                        // AprilTag WAS found -> go back, turn to -90, shoot again, then park
                        return auto.closeShootingPosition(); // go back, shoot, then park
                    } else {
                        // AprilTag NOT found -> just go to the parking zone
                        return auto.goTo(3, 98);
                    }
                })
        ));

        while (opModeIsActive()) {
            auto.update();
            telemetry.addData("AprilTag found", camera.isAprilTagFound());
            telemetry.addData("Saved tagFound", tagFound);
            auto.showPose();
            telemetry.update();
        }

        auto.stopAll();   // make sure everything is off when stopped
    }
}
