package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;

/**
 * Reusable camera helper for OpModes (like PedroAuto, but for the webcam).
 *
 * Sets up the webcam and AprilTag detection once, with the same settings as the TeleOp
 * in AprilTagtrackingFTC1, so every OpMode can share it instead of copying code.
 *
 * ============================================================================
 *  ALL THE METHODS YOU CAN USE
 * ============================================================================
 *
 *  Create it once at the start of runOpMode():
 *      Camera camera = new Camera(hardwareMap, telemetry);
 *
 *  camera.getTags()           All AprilTags the camera can see right now (with size info).
 *  camera.getTag(id)          The tag with this ID if the camera sees it, otherwise null.
 *                             Example: camera.getTag(20)
 *  camera.seesTag(id)         true if the camera sees the tag with this ID right now.
 *                             Example: if (camera.seesTag(20)) { ... }
 *  camera.showTags()          Add every visible tag (ID, distance, angle) to telemetry
 *                             (call telemetry.update() yourself).
 *  camera.close()             Turn the camera off (call when the OpMode ends).
 *
 *  ---- Settings (the constants just below) ----
 *
 *  WEBCAM_NAME, CAMERA_WIDTH, CAMERA_HEIGHT, TAG_SIZE_INCHES, DECIMATION
 * ============================================================================
 */
public class Camera {

    // ---------------- Settings (same as the TeleOp in AprilTagtrackingFTC1) ----------------
    public static final String WEBCAM_NAME = "Webcam 1";   // name in the robot configuration
    public static final int CAMERA_WIDTH = 640;            // camera resolution
    public static final int CAMERA_HEIGHT = 480;
    public static final double TAG_SIZE_INCHES = 6.75;     // size used for tags 0-19
    public static final int DECIMATION = 3;                // higher = faster but shorter range

    private final Telemetry telemetry;
    private final AprilTagProcessor aprilTag;
    private final VisionPortal visionPortal;

    /**
     * Creates the helper and starts the webcam with AprilTag detection.
     *
     * @param hardwareMap the OpMode's hardwareMap
     * @param telemetry   the OpMode's telemetry (for status messages)
     */
    public Camera(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        // Tag library: the official game tags, plus tags 0-19 at 6.75" (same as the TeleOp)
        AprilTagLibrary.Builder tagLibraryBuilder = new AprilTagLibrary.Builder();
        tagLibraryBuilder.addTags(AprilTagGameDatabase.getCurrentGameTagLibrary());
        for (int id = 0; id < 20; id++) {
            tagLibraryBuilder.addTag(id, "Tag " + id, TAG_SIZE_INCHES, DistanceUnit.INCH);
        }
        AprilTagLibrary tagLibrary = tagLibraryBuilder.build();

        // AprilTag processor: distances in inches, angles in degrees
        aprilTag = new AprilTagProcessor.Builder()
                .setDrawAxes(false)
                .setDrawCubeProjection(false)
                .setDrawTagOutline(true)
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(tagLibrary)
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .build();
        aprilTag.setDecimation(DECIMATION);

        // Start the webcam
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, WEBCAM_NAME))
                .setCameraResolution(new android.util.Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                .addProcessor(aprilTag)
                .build();
    }

    /**
     * All AprilTags the camera can see right now that have size info
     * (so their distance and angle are known).
     */
    public List<AprilTagSingleDetection> getTags() {
        List<AprilTagSingleDetection> tags = new ArrayList<>();
        for (AprilTagDetection detection : aprilTag.getDetections()) {
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection tag = (AprilTagSingleDetection) detection;
                if (tag.metadata != null) {
                    tags.add(tag);
                }
            }
        }
        return tags;
    }

    /** The tag with this ID if the camera sees it right now, otherwise null. */
    public AprilTagSingleDetection getTag(int id) {
        for (AprilTagSingleDetection tag : getTags()) {
            if (tag.id == id) {
                return tag;
            }
        }
        return null;
    }

    /** true if the camera sees the tag with this ID right now. */
    public boolean seesTag(int id) {
        return getTag(id) != null;
    }

    /**
     * Adds every visible tag to telemetry: ID, distance (inches) and angle (degrees).
     * Call telemetry.update() yourself.
     */
    public void showTags() {
        List<AprilTagSingleDetection> tags = getTags();
        telemetry.addData("Tags seen", tags.size());
        for (AprilTagSingleDetection tag : tags) {
            telemetry.addData("Tag " + tag.id, "range %.1f in, bearing %.1f°, yaw %.1f°",
                    tag.ftcPose.range, tag.ftcPose.bearing, tag.ftcPose.yaw);
        }
    }

    /** Turns the camera off. Call it when the OpMode ends. */
    public void close() {
        visionPortal.close();
    }
}
