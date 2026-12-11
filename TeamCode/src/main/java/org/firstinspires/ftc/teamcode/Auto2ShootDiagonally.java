package org.firstinspires.ftc.teamcode;

/*
 * Auto2ShootDiagonally
 *
 * Starts at (12.23, 36.47), FRONT facing the starting wall (-90°).
 * All the PedroAuto methods you can use are listed at the top of PedroAuto.java
 * (and PedroAutoTest.java). Add your steps inside sequential(...).
 */

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "Auto2ShootDiagonally", group = "Autonomous")
public class Auto2ShootDiagonally extends LinearOpMode {

    // Start: (12.23, 36.47), FRONT facing the starting wall (-90°)
    private final Pose start = PoseFactory.degrees().of(12.23, 36.47, -90);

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
                auto.backward(2),   // drive backward 2 inches
                auto.turnTo(-120),   // turn in place to face -120 (30° to the right of -90)
                auto.shooter(10),
                auto.goTo(20,12),
                auto.goToGardenShort()
        ));

        while (opModeIsActive()) {
            auto.update();          // makes everything run - keep this
            telemetry.addData("AprilTag found", camera.isAprilTagFound());
            auto.showPose();
            telemetry.update();
        }

        auto.stopAll();   // make sure everything is off when stopped
    }
}
