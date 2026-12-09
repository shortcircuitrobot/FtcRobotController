package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Helper class for the Limelight 3A camera (like PedroAuto, but for the camera).
 *
 * Create it once at the start of runOpMode():
 *     Camera camera = new Camera(hardwareMap);
 *
 * ---- Methods ----
 *
 *  camera.isAprilTagFound()   true if the Limelight sees one of the left-side AprilTags
 *                             (IDs in LEFT_TAG_IDS: 42, 43, 44, 45) RIGHT NOW, false if not.
 *                             Any other tag ID is ignored.
 *                             Checks the newest result every time you call it (live).
 *                             Example: if (camera.isAprilTagFound()) { ... }
 *
 * ---- Settings (the constants just below) ----
 *
 *  LIMELIGHT_NAME, APRILTAG_PIPELINE, POLL_RATE_HZ, MAX_STALENESS_MS, LEFT_TAG_IDS
 */
public class Camera {

    public static final String LIMELIGHT_NAME = "limelight"; // name in the robot configuration
    public static final int APRILTAG_PIPELINE = 0;           // Limelight pipeline set up for AprilTags
    public static final int POLL_RATE_HZ = 100;              // how often to ask the Limelight for new data
    public static final long MAX_STALENESS_MS = 100;         // ignore results older than this (keeps it live)
    public static final int[] LEFT_TAG_IDS = {42, 43, 44, 45}; // the left-side AprilTag ID numbers

    private final Limelight3A limelight;

    /**
     * Connects to the Limelight, switches to the AprilTag pipeline, and starts it.
     *
     * @param hardwareMap the OpMode's hardwareMap
     */
    public Camera(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.setPollRateHz(POLL_RATE_HZ);
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();
    }

    /**
     * Live check: does the Limelight see an AprilTag right now?
     *
     * Returns true only if the newest result is valid, fresh (newer than MAX_STALENESS_MS)
     * and has at least one AprilTag whose ID is in LEFT_TAG_IDS (42, 43, 44, 45).
     * Any other tag ID is ignored.
     * Call it whenever you need to know (for example every loop) - it always uses the newest data.
     */
    public boolean isAprilTagFound() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return false;                                   // no usable data
        }
        if (result.getStaleness() > MAX_STALENESS_MS) {
            return false;                                   // data is too old, not live
        }
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            for (int id : LEFT_TAG_IDS) {
                if (tag.getFiducialId() == id) {
                    return true;                            // this is one of the left-side tags
                }
            }
        }
        return false;                                       // no tags, or only other tag IDs
    }
    public boolean getVelocity() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return false;                                   // no usable data
        }
        if (result.getStaleness() > MAX_STALENESS_MS) {
            return false;                                   // data is too old, not live
        }
        return !result.getFiducialResults().isEmpty();      // true if at least one AprilTag is seen
    }
}
