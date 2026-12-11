package org.firstinspires.ftc.teamcode;

/*
 * Auto4Forward
 *
 * Starts facing 90 (front toward the far wall) and drives forward 5 inches. That's it.
 * The start x, y don't matter for this one (forward() is relative to where the robot is);
 * they are only used for the pose shown on the Driver Hub.
 */

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "Auto4Forward", group = "Autonomous")
public class Auto4Forward extends LinearOpMode {

    // Start: FRONT facing the far wall (90°). x, y don't matter here.
    private final Pose start = PoseFactory.degrees().of(57.481, 8.5268, 90);

    @Override
    public void runOpMode() {
        PedroAuto auto = new PedroAuto(hardwareMap, telemetry);
        Camera camera = new Camera(hardwareMap);   // connects to the Limelight

        // INIT: keep the starting pose locked until PLAY (calls update() every loop)
        auto.init(this, start, camera);

        waitForStart();
        if (isStopRequested()) return;

        auto.setStartPose(start);

        // Routine
        schedule(sequential(
                auto.forward(5)     // drive forward 5 inches
        ));

        while (opModeIsActive()) {
            auto.update();          // makes everything run - keep this
            auto.showPose();
            telemetry.update();
        }

        auto.stopAll();   // make sure everything is off when stopped
    }
}
