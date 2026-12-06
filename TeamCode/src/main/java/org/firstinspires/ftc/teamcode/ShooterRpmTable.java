package org.firstinspires.ftc.teamcode;

/**
 * Shooter RPM lookup table: distance to the AprilTag (inches) -> shooter target RPM.
 *
 * Used by BOTH the TeleOp (AprilTagtrackingFTC1) and the autonomous helper (PedroAuto),
 * so there is only one table to tune.
 *
 * "RPM" here is measured the same way as the rest of the code:
 *     shooterMotor.getVelocity(AngleUnit.DEGREES) / 6.0
 * and the target is sent to the motor the same way (RPM * 6 = degrees per second).
 *
 * ---- How to tune ----
 *  1. Put the robot at a known distance from the tag (read "Tag range" on telemetry).
 *  2. Change the RPM for that distance until the shots go in.
 *  3. Write the distance + RPM into DISTANCES_IN / TARGET_RPM below (keep distances in order).
 *  Between two points the RPM is worked out on a straight line (interpolated).
 *  Closer than the first point uses the first RPM; farther than the last uses the last RPM.
 *
 * ---- Methods ----
 *  ShooterRpmTable.rpmForDistance(inches)   target RPM for that distance
 *  ShooterRpmTable.isReady(currentRpm, targetRpm)   true when close enough to feed
 */
public final class ShooterRpmTable {

    /** Distance used when no tag distance is known (the old fixed shooting spot). */
    public static final double DEFAULT_DISTANCE_IN = 36;

    // Distance from the camera to the AprilTag, in inches. MUST be in increasing order.
    public static final double[] DISTANCES_IN = {24, 36, 48, 60, 72};

    // Shooter RPM for each distance above (same position in the list).
    // 36" -> 25 RPM is the known-good spot. The others are STARTING GUESSES
    // (25 RPM scaled by distance) - test on the field and replace them.
    public static final double[] TARGET_RPM   = {17, 25, 33, 42, 50};

    /** Feed (transfer + intake) once the shooter is at least this fraction of the target RPM. */
    public static final double READY_FRACTION = 0.95;

    private ShooterRpmTable() { }

    /** Target shooter RPM for the given distance to the tag (inches), interpolated from the table. */
    public static double rpmForDistance(double distanceIn) {
        int last = DISTANCES_IN.length - 1;
        if (distanceIn <= DISTANCES_IN[0]) {
            return TARGET_RPM[0];
        }
        if (distanceIn >= DISTANCES_IN[last]) {
            return TARGET_RPM[last];
        }
        for (int i = 0; i < last; i++) {
            double d0 = DISTANCES_IN[i];
            double d1 = DISTANCES_IN[i + 1];
            if (distanceIn <= d1) {
                double t = (distanceIn - d0) / (d1 - d0);
                return TARGET_RPM[i] + t * (TARGET_RPM[i + 1] - TARGET_RPM[i]);
            }
        }
        return TARGET_RPM[last];
    }

    /** True when the shooter is spinning fast enough to start feeding. */
    public static boolean isReady(double currentRpm, double targetRpm) {
        return currentRpm >= targetRpm * READY_FRACTION;
    }

    /** Converts RPM (as used in this code) to the degrees-per-second value for setVelocity(). */
    public static double rpmToDegreesPerSecond(double rpm) {
        return rpm * 6.0;
    }
}
