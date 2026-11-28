package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems;

public class ShooterTable {

    // {distance to goal in inches, shooter velocity in ticks/sec}
    // THESE ARE PLACEHOLDERS. Replace them with numbers you test on the field.
    // Keep the distances in order, smallest first.
    private static final double[][] TABLE = {
            {40.0,  750.0},
            {70.0,  850.0},
            {100.0, 950.0},
            {130.0, 1050.0},
            {160.0, 1150.0}
    };

    // Blends smoothly between the table rows.
    // Closer than the first row or farther than the last row uses the end value.
    public static double getVelocity(double distance) {

        int last = TABLE.length - 1;

        if (distance <= TABLE[0][0]) {
            return TABLE[0][1];
        }

        if (distance >= TABLE[last][0]) {
            return TABLE[last][1];
        }

        for (int i = 0; i < last; i++) {

            double d1 = TABLE[i][0];
            double d2 = TABLE[i + 1][0];

            if (distance <= d2) {

                double v1 = TABLE[i][1];
                double v2 = TABLE[i + 1][1];

                double fraction = (distance - d1) / (d2 - d1);

                return v1 + fraction * (v2 - v1);
            }
        }

        return TABLE[last][1];
    }
}