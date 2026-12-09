package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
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
 *  camera.isAprilTagFound()   true if the Limelight sees an AprilTag RIGHT NOW, false if not.
 *                             Checks the newest result every time you call it (live).
 *                             Example: if (camera.isAprilTagFound()) { ... }
 *
 * ---- Settings (the constants just below) ----
 *
 *  LIMELIGHT_NAME, APRILTAG_PIPELINE, POLL_RATE_HZ, MAX_STALENESS_MS
 */
public class Camera {

    public static final String LIMELIGHT_NAME = "limelight"; // name in the robot configuration
    public static final int APRILTAG_PIPELINE = 0;           // Limelight pipeline set up for AprilTags
    public static final int POLL_RATE_HZ = 100;              // how often to ask the Limelight for new data
    public static final long MAX_STALENESS_MS = 100;         // ignore results older than this (keeps it live)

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
     * and contains at least one AprilTag. Otherwise returns false.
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
        return !result.getFiducialResults().isEmpty();      // true if at least one AprilTag is seen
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
