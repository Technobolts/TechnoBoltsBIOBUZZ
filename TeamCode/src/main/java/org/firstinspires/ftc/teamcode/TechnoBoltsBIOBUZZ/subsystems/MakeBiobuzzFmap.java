package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems;

import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;

/**
 * Builds biobuzz.fmap (Limelight AprilTag field map) for the 16 goal tags, IDs 30-45.
 *
 * Run (needs Java 11 or newer, no other setup):
 *     java MakeBiobuzzFmap.java
 * Then upload biobuzz.fmap to Limelight PIPELINE 4  (limelight.local:5801).
 *
 * The map is written in YOUR PEDRO AXES (x right, y up, inches 0-144), shifted so the
 * field center (72,72) is the origin, in meters. So the Limelight's X/Y/heading line up
 * with Pedro/Pinpoint with no rotation: telemetry "Field Turn" should read 0.
 *
 * EDIT THE NUMBERS BELOW IF THEY TURN OUT WRONG.
 */
public class MakeBiobuzzFmap {

    private static final double IN = 0.0254;

    // ---- measured from the field drawing ----------------------------------------
    private static final double TAG_SIZE_MM = 3.25 * 25.4;   // 82.55 mm
    private static final double TAG_CENTER_Z_IN = 53.5;      // floor to the tag center

    // Tag normal points this far BELOW horizontal
    // (0 = vertical tag facing forward, 90 = flat, facing the floor)
    private static final double TILT_DOWN_DEG = 60.0;

    // Lateral position of each tag center from the cluster center, in inches, measured
    // to the viewer's RIGHT when standing in front looking at the tags (low ID on the left)
    private static final double[] OFFSETS_IN = {-6.5, -2.75, 2.75, 6.5};

    // ---- per goal: cluster-center (x, y) in Pedro inches, first tag ID, facing ----
    // facing = direction the tags point (horizontal part), degrees, Pedro axes:
    //   90 = toward +y (top wall)   270 = toward -y (bottom wall)   0 = +x   180 = -x
    // !! FACING IS AN ASSUMPTION: scoring goals face the top, audience goals face the bottom.
    // !! CLUSTER CENTERS are the goal coordinates you gave me; measure the real tag
    // !! cluster center on the field if you can (a few inches of error biases relocalization).
    private static final String[] GOAL_NAMES = {
            "Red scoring", "Red audience", "Blue audience", "Blue scoring"
    };
    private static final double[] GOAL_X = {58, 58, 82, 84};
    private static final double[] GOAL_Y = {84, 58, 58, 82};
    private static final int[] GOAL_FIRST_ID = {30, 34, 38, 42};   // 4 consecutive IDs each
    private static final double[] GOAL_FACING_DEG = {90, 270, 270, 90};

    // ------------------------------------------------------------------------------

    private static double[][] matMul(double[][] a, double[][] b) {
        double[][] r = new double[3][3];
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                for (int k = 0; k < 3; k++) {
                    r[i][j] += a[i][k] * b[k][j];
                }
            }
        }
        return r;
    }

    private static double[][] rotZ(double deg) {
        double c = Math.cos(Math.toRadians(deg));
        double s = Math.sin(Math.toRadians(deg));
        return new double[][]{{c, -s, 0}, {s, c, 0}, {0, 0, 1}};
    }

    // Positive angle tips the tag's +X (its normal) DOWNWARD
    private static double[][] rotY(double deg) {
        double c = Math.cos(Math.toRadians(deg));
        double s = Math.sin(Math.toRadians(deg));
        return new double[][]{{c, 0, s}, {0, 1, 0}, {-s, 0, c}};
    }

    private static String num(double v) {
        double r = Math.round(v * 1e6) / 1e6;
        if (r == 0.0) {
            r = 0.0; // avoid "-0"
        }
        String s = String.format(Locale.US, "%.6f", r);
        s = s.replaceAll("0+$", "").replaceAll("\\.$", "");
        return s.isEmpty() ? "0" : s;
    }

    public static void main(String[] args) throws IOException {

        double fieldMeters = 144 * IN;

        StringBuilder json = new StringBuilder();
        json.append("{\"fiducials\":[");

        StringBuilder table = new StringBuilder();
        table.append("ID  goal            x_in    y_in   (Pedro inches)\n");

        boolean first = true;

        // IDs 30..45 in order (goals are listed in ID order above)
        for (int g = 0; g < GOAL_NAMES.length; g++) {

            double facing = GOAL_FACING_DEG[g];
            double f = Math.toRadians(facing);

            // viewer's right = tag +Y
            double rightX = -Math.sin(f);
            double rightY = Math.cos(f);

            double[][] rot = matMul(rotZ(facing), rotY(TILT_DOWN_DEG));

            for (int i = 0; i < OFFSETS_IN.length; i++) {

                int id = GOAL_FIRST_ID[g] + i;

                double xIn = GOAL_X[g] + OFFSETS_IN[i] * rightX;
                double yIn = GOAL_Y[g] + OFFSETS_IN[i] * rightY;

                double xM = (xIn - 72) * IN;
                double yM = (yIn - 72) * IN;
                double zM = TAG_CENTER_Z_IN * IN;

                double[] t = {
                        rot[0][0], rot[0][1], rot[0][2], xM,
                        rot[1][0], rot[1][1], rot[1][2], yM,
                        rot[2][0], rot[2][1], rot[2][2], zM,
                        0, 0, 0, 1
                };

                if (!first) {
                    json.append(",");
                }
                first = false;

                json.append("{\"transform\":[");
                for (int k = 0; k < t.length; k++) {
                    if (k > 0) {
                        json.append(",");
                    }
                    json.append(num(t[k]));
                }
                json.append("],\"size\":")
                        .append(num(Math.round(TAG_SIZE_MM * 100) / 100.0))
                        .append(",\"id\":").append(id)
                        .append(",\"family\":\"apriltag3_36h11_classic\",\"unique\":1}");

                table.append(String.format(Locale.US, "%d  %-14s %6.2f  %6.2f\n",
                        id, GOAL_NAMES[g], xIn, yIn));
            }
        }

        json.append("],\"type\":\"ftc\",\"fieldlength\":").append(num(fieldMeters))
                .append(",\"fieldwidth\":").append(num(fieldMeters)).append("}");

        try (FileWriter w = new FileWriter("biobuzz.fmap")) {
            w.write(json.toString());
        }

        System.out.print(table);
        System.out.println("\nWrote biobuzz.fmap  (" + (GOAL_NAMES.length * OFFSETS_IN.length) + " tags)");
    }
}