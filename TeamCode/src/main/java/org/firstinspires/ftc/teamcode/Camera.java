package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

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
 *                             Any other tag ID is ignored. Stays true for HOLD_MS (0.5 s)
 *                             after the last sighting so it does not flicker.
 *
 *  camera.showDebug(telemetry) Adds Limelight details to telemetry (connected, pipeline,
 *                             staleness, which tag IDs it sees) to find out why a tag
 *                             is not being detected.
 *                             Checks the newest result every time you call it (live).
 *                             Example: if (camera.isAprilTagFound()) { ... }
 *
 * ---- Settings (the constants just below) ----
 *
 *  LIMELIGHT_NAME, APRILTAG_PIPELINE, POLL_RATE_HZ, MAX_STALENESS_MS, LEFT_TAG_IDS, HOLD_MS
 */
public class Camera {

    public static final String LIMELIGHT_NAME = "limelight"; // name in the robot configuration
    public static final int APRILTAG_PIPELINE = 0;           // Limelight pipeline set up for AprilTags
    public static final int POLL_RATE_HZ = 100;              // how often to ask the Limelight for new data
    public static final long MAX_STALENESS_MS = 100;         // ignore results older than this (keeps it live)
    public static final int[] LEFT_TAG_IDS = {42, 43, 44, 45}; // the left-side AprilTag ID numbers
    public static final long HOLD_MS = 500;                  // keep saying "found" this long after the last sighting
                                                             // (stops true/false flickering when a frame is missed)

    private final Limelight3A limelight;
    private long lastSeenMs = -1;   // when a left-side tag was last seen (System time), -1 = never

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
     * Once a tag is seen it keeps returning true for HOLD_MS (0.5 s), so one missed
     * camera frame does not make it flicker to false.
     * Call it whenever you need to know (for example every loop) - it always uses the newest data.
     */
    public boolean isAprilTagFound() {
        long now = System.currentTimeMillis();
        if (seesLeftTagNow()) {
            lastSeenMs = now;                               // remember when we last saw it
        }
        return lastSeenMs >= 0 && now - lastSeenMs <= HOLD_MS;
    }

    /** True only if the newest Limelight result (this exact frame) has a tag 42-45 in it. */
    private boolean seesLeftTagNow() {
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

    /**
     * Shows what the Limelight is doing, to find out why a tag is not detected.
     * Call it every loop before telemetry.update().
     */
    public void showDebug(Telemetry telemetry) {
        telemetry.addData("LL connected", limelight.isConnected());
        telemetry.addData("LL running", limelight.isRunning());
        telemetry.addData("LL ms since update", limelight.getTimeSinceLastUpdate());

        LLResult result = limelight.getLatestResult();
        if (result == null) {
            telemetry.addData("LL result", "none (null)");
            return;
        }
        telemetry.addData("LL pipeline", "%d (%s)", result.getPipelineIndex(), result.getPipelineType());
        telemetry.addData("LL valid", result.isValid());
        telemetry.addData("LL staleness ms", "%d (limit %d)", result.getStaleness(), MAX_STALENESS_MS);

        StringBuilder ids = new StringBuilder();
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            if (ids.length() > 0) ids.append(", ");
            ids.append(tag.getFiducialId());
        }
        telemetry.addData("LL tag IDs seen", ids.length() > 0 ? ids.toString() : "none");
    }
}
