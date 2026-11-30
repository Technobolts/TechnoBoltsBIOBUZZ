package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems;

/*
 * Shooter speed from distance to the goal.
 *
 *   velocity = A * distance^2 + B * distance + C
 *
 * distance is in inches, velocity is in ticks per second.
 * Run "Shooter Tuner" to find A, B and C, then paste them below.
 *
 * Use it from any class:
 *   double v = ShooterRegression.getVelocity(distance);
 */
public class ShooterRegression {

    // ===== THE EQUATION (PLACEHOLDERS - replace with your tuner results) =====
    public static final double A = 0.0;
    public static final double B = 7.533342;
    public static final double C = 761.0128;

    // ===== TESTED RANGE =====
    // The equation is only trusted between these distances.
    // Closer or farther than this uses the nearest value.
    public static final double MIN_DISTANCE = 33.4;
    public static final double MAX_DISTANCE = 100;

    private ShooterRegression() {
    }

    public static double getVelocity(double distance) {

        double d = Math.max(MIN_DISTANCE, Math.min(MAX_DISTANCE, distance));

        double velocity = A * d * d + B * d + C;

        return Math.max(0, velocity);
    }
}