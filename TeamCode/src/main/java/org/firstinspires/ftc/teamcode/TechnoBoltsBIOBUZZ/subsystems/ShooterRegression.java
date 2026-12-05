
package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems;

/**
 * Physics-based shooter calculations with a temporary motor-speed calibration.
 *
 * Distance: inches
 * Ball velocity: inches per second
 * Motor velocity: encoder ticks per second
 *
 * Launch angle is measured upward from horizontal.
 */
public class ShooterRegression {

    // ==========================================
    // PROJECTILE PHYSICS
    // ==========================================

    // Physical measurements
    public static final double GOAL_HEIGHT = 53.5;
    public static final double SHOOTER_HEIGHT = 15.0;

    // Vertical difference between shooter and goal
    public static final double HEIGHT_DIFFERENCE =
            GOAL_HEIGHT - SHOOTER_HEIGHT;

    // Chosen launch angle
    public static final double LAUNCH_ANGLE_DEGREES = 78.7;

    // Gravity in inches per second squared
    public static final double GRAVITY = 386.09;

    // Minimum valid shooting distance
    public static final double MIN_DISTANCE = 16.0;

    // Maximum distance currently supported
    public static final double MAX_DISTANCE = 100.0;


    // ==========================================
    // TEMPORARY MOTOR CALIBRATION
    // ==========================================

    /*
     * Existing regression coefficients.
     *
     * These are TEMPORARY motor-speed values.
     * They are not used to calculate ball exit velocity.
     *
     * Replace these after running a new shooter tuning test.
     *
     * motorVelocity = A * distance^2 + B * distance + C
     */

    public static final double A = 0.0;
    public static final double B = 1.164885;
    public static final double C = 1025.8549;

    // Original tested range for the old regression
    public static final double LEGACY_MIN_DISTANCE = 16;
    public static final double LEGACY_MAX_DISTANCE = 100.0;


    private ShooterRegression() {
    }


    // ==========================================
    // PHYSICS CALCULATION
    // ==========================================

    /**
     * Calculates the ball's required exit velocity
     * to reach the goal at the selected launch angle.
     *
     * Returns inches per second.
     */
    public static double getRequiredBallVelocity(double distance) {

        double d = Math.max(MIN_DISTANCE,
                Math.min(MAX_DISTANCE, distance));

        double angle = Math.toRadians(LAUNCH_ANGLE_DEGREES);

        double sin = Math.sin(angle);
        double cos = Math.cos(angle);
        double tan = Math.tan(angle);

        /*
         * Projectile equation:
         *
         * y = x*tan(angle)
         *     - (g*x^2)/(2*v^2*cos(angle)^2)
         *
         * Rearranged to solve for velocity:
         *
         * v = sqrt(
         *     (g*x^2) /
         *     (2*cos(angle)^2*(x*tan(angle)-y))
         * )
         */

        double denominator =
                2.0 * cos * cos *
                        (d * tan - HEIGHT_DIFFERENCE);

        if (denominator <= 0) {
            return Double.NaN;
        }

        double numerator = GRAVITY * d * d;

        return Math.sqrt(numerator / denominator);
    }


    // ==========================================
    // MOTOR SPEED CALCULATION
    // ==========================================

    /**
     * Returns motor encoder velocity in ticks per second.
     *
     * TEMPORARY:
     * Uses the existing distance-to-motor-speed regression
     * until new motor calibration data is available.
     */
    public static double getVelocity(double distance) {

        double d = Math.max(LEGACY_MIN_DISTANCE,
                Math.min(LEGACY_MAX_DISTANCE, distance));

        double velocity =
                A * d * d +
                        B * d +
                        C;

        return Math.max(0, velocity);
    }


    // ==========================================
    // HELPER METHODS
    // ==========================================

    /**
     * Returns the vertical height difference.
     */
    public static double getHeightDifference() {
        return HEIGHT_DIFFERENCE;
    }

    /**
     * Returns the selected launch angle.
     */
    public static double getLaunchAngle() {
        return LAUNCH_ANGLE_DEGREES;
    }

    /**
     * Checks whether a distance is valid for the physics model.
     */
    public static boolean isValidDistance(double distance) {
        return distance >= MIN_DISTANCE &&
                distance <= MAX_DISTANCE;
    }
}
