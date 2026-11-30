package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

/*
 * Reads the robot's field position from the Limelight (AprilTags, MegaTag2)
 * and converts it into the same coordinates DFAutoAlign uses (0 to 144 inches).
 *
 * Call setTarget() with the goal the turret is aiming at, then update() every loop,
 * then use hasFix(), getX(), getY().
 */
public class LimelightRelocalizer {

    private Limelight3A limelight;

    // ===== SETTINGS =====

    // Name in the Robot Configuration
    private static final String DEVICE_NAME = "limelight";

    // Which Limelight pipeline looks at which goal's tags
    private static final int TOP_BLUE_PIPELINE = 0;      // tags 42-45, goal (84, 82)
    private static final int TOP_RED_PIPELINE = 1;       // tags 30-33, goal (58, 84)
    private static final int BOTTOM_BLUE_PIPELINE = 2;   // tags 38-41, goal (84, 58)
    private static final int BOTTOM_RED_PIPELINE = 3;    // tags 34-37, goal (58, 58)

    // Ignore readings older than this (milliseconds)
    private static final double MAX_STALENESS_MS = 100;

    // The Limelight's field has (0, 0) in the middle. Ours has (0, 0) in the corner.
    // This number turns the Limelight's field to match ours: 0, 1, 2 or 3.
    // TEST IT: put the robot on its start spot and see which number makes
    // "Limelight X / Y" match "Robot X / Y" on the screen.
    private static final int FIELD_ROTATION_QUARTER_TURNS = 0;

    private static final double FIELD_CENTER_INCHES = 72.0;
    private static final double FIELD_SIZE_INCHES = 144.0;

    // ===== STATE =====

    private int pipeline = TOP_BLUE_PIPELINE;

    // ===== LATEST READING =====

    private boolean hasFix = false;
    private double x;
    private double y;
    private double rawX;
    private double rawY;
    private int tagCount = 0;
    private String status = "Starting";

    public void init(HardwareMap hardwareMap) {

        limelight = hardwareMap.get(Limelight3A.class, DEVICE_NAME);
        limelight.pipelineSwitch(pipeline);
        limelight.setPollRateHz(100);
        limelight.start();
    }

    public void stop() {
        limelight.stop();
    }

    // Picks the pipeline for the goal the turret is aiming at.
    // targetName is DFAutoAlign's getTargetName(): "Top Blue", "Top Red",
    // "Bottom Blue" or "Bottom Red".
    public void setTarget(String targetName) {

        int wanted;

        switch (targetName) {
            case "Top Blue":
                wanted = TOP_BLUE_PIPELINE;
                break;
            case "Top Red":
                wanted = TOP_RED_PIPELINE;
                break;
            case "Bottom Blue":
                wanted = BOTTOM_BLUE_PIPELINE;
                break;
            case "Bottom Red":
                wanted = BOTTOM_RED_PIPELINE;
                break;
            default:
                return;
        }

        if (wanted != pipeline) {
            pipeline = wanted;
            limelight.pipelineSwitch(pipeline);
        }
    }

    // Call every loop. headingDegrees is the robot's current heading from DFAutoAlign.
    public void update(double headingDegrees) {

        // MegaTag2 needs to know which way the robot is facing
        limelight.updateRobotOrientation(toLimelightYaw(headingDegrees));

        hasFix = false;
        tagCount = 0;

        LLResult result = limelight.getLatestResult();

        if (result == null) {
            status = "No data from Limelight (not connected or not started)";
            return;
        }

        // Right after a pipeline switch, old readings can still show up
        if (result.getPipelineIndex() != pipeline) {
            status = "Switching pipeline...";
            return;
        }

        if (!result.isValid()) {
            status = "Limelight sees no tag";
            return;
        }

        tagCount = result.getBotposeTagCount();

        if (tagCount < 1) {
            status = "Tag count is 0 (check the field map and pipeline)";
            return;
        }

        if (result.getStaleness() > MAX_STALENESS_MS) {
            status = "Reading too old: " + result.getStaleness() + " ms";
            return;
        }

        Pose3D pose = result.getBotpose_MT2();

        if (pose == null) {
            status = "No MegaTag2 pose (is the AprilTag pipeline on?)";
            return;
        }

        Position position = pose.getPosition().toUnit(DistanceUnit.INCH);

        rawX = position.x;
        rawY = position.y;

        double[] rotated = rotate(rawX, rawY, FIELD_ROTATION_QUARTER_TURNS);

        double fieldX = rotated[0] + FIELD_CENTER_INCHES;
        double fieldY = rotated[1] + FIELD_CENTER_INCHES;

        // Throw away readings that are outside the field
        if (fieldX < 0 || fieldX > FIELD_SIZE_INCHES
                || fieldY < 0 || fieldY > FIELD_SIZE_INCHES) {
            status = "Outside the field (try another FIELD_ROTATION number)";
            return;
        }

        x = fieldX;
        y = fieldY;
        hasFix = true;
        status = "OK";
    }

    public boolean hasFix() {
        return hasFix;
    }

    public double getX() {
        return x;
    }

    public double getY() {
        return y;
    }

    // The Limelight's own numbers, before we turn them to match our field
    public double getRawX() {
        return rawX;
    }

    public double getRawY() {
        return rawY;
    }

    public int getTagCount() {
        return tagCount;
    }

    public int getPipeline() {
        return pipeline;
    }

    public String getStatus() {
        return status;
    }

    // Our heading -> the Limelight's field heading
    private double toLimelightYaw(double headingDegrees) {

        double yaw = headingDegrees - 90.0 * FIELD_ROTATION_QUARTER_TURNS;

        while (yaw > 180.0) {
            yaw -= 360.0;
        }

        while (yaw < -180.0) {
            yaw += 360.0;
        }

        return yaw;
    }

    // Turns a point around the middle of the field by quarter turns
    private static double[] rotate(double x, double y, int quarterTurns) {

        switch (((quarterTurns % 4) + 4) % 4) {
            case 1:
                return new double[]{-y, x};
            case 2:
                return new double[]{-x, -y};
            case 3:
                return new double[]{y, -x};
            default:
                return new double[]{x, y};
        }
    }
}