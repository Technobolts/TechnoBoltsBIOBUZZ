package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;

public class LimelightRelocalizer {

    private Limelight3A limelight;

    private static final String DEVICE_NAME = "limelight";

    // ONE pipeline for everything: pipeline 4 = AprilTag pipeline with the
    // BIOBUZZ field map and NO tag-ID filter, so the Limelight uses every tag
    // it can see at once (MegaTag botpose). No more switching per goal.
    public static final int ALL_TAGS_PIPELINE = 4;

    private static final int MIN_TAGS = 1;

    // A single far-away tag is a weak fix. Ignore single-tag fixes whose
    // average tag distance is larger than this (2+ tags are always allowed).
    private static final double MAX_SINGLE_TAG_DISTANCE_INCHES = 96.0;
    private static final double METERS_TO_INCHES = 39.3701;

    private static final double MAX_STALENESS_MS = 200.0;

    private static final long SWITCH_SETTLE_MS = 300;

    private static final double HEADING_TOLERANCE_DEGREES = 30.0;

    private static final int FORCE_QUARTER_TURNS = -1;

    private static final double FIELD_CENTER_INCHES = 72.0;
    private static final double FIELD_SIZE_INCHES = 144.0;
    private static final double FIELD_MARGIN_INCHES = 6.0;

    // Pipeline that the Limelight itself reports it is running
    // (read from every result, so we know pipeline 4 really is active).
    private int activePipeline = -1;

    private double avgTagDistanceInches = 0.0;

    private long lastSwitchMs = 0;

    private double lastTimestamp = Double.NaN;

    private boolean hasFix = false;
    private boolean newFrame = false;

    private double latencyMs = 0.0;

    private double x = 0.0;
    private double y = 0.0;

    private double rawX = 0.0;
    private double rawY = 0.0;
    private double rawYaw = 0.0;

    private int quarterTurns = 0;

    private double headingError = 0.0;

    // tagCount    = tags the Limelight actually used to work out the position
    // detectedTagCount / detectedTagIds = every tag the camera can see
    // (a tag can be seen but NOT used if it is missing from the field map)
    private int tagCount = 0;
    private int detectedTagCount = 0;
    private String detectedTagIds = "none";

    private String status = "Not initialized";

    public void init(HardwareMap hardwareMap) {

        limelight = hardwareMap.get(
                Limelight3A.class,
                DEVICE_NAME
        );

        limelight.pipelineSwitch(ALL_TAGS_PIPELINE);

        limelight.setPollRateHz(100);

        limelight.start();

        lastSwitchMs = System.currentTimeMillis();

        status = "Started - waiting for camera";
    }

    public void stop() {

        if (limelight != null) {
            limelight.stop();
        }
    }

    public void update(double robotHeadingDegrees) {

        hasFix = false;
        newFrame = false;
        tagCount = 0;
        detectedTagCount = 0;
        detectedTagIds = "none";

        if (limelight == null) {
            status = "Limelight not initialized";
            return;
        }

        if (System.currentTimeMillis() - lastSwitchMs < SWITCH_SETTLE_MS) {
            status = "Waiting for pipeline";
            return;
        }

        LLResult result = limelight.getLatestResult();

        if (result == null) {
            status = "No Limelight result received";
            return;
        }

        activePipeline = result.getPipelineIndex();

        // Never trust a result from some other pipeline (for example one left
        // over from before the switch, or if pipeline 4 does not exist yet).
        if (activePipeline != ALL_TAGS_PIPELINE) {
            status = "Wrong pipeline: running " + activePipeline
                    + ", need " + ALL_TAGS_PIPELINE;
            return;
        }

        if (!result.isValid()) {
            status = "No valid target";
            return;
        }

        List<LLResultTypes.FiducialResult> seen = result.getFiducialResults();

        detectedTagCount = seen.size();

        if (detectedTagCount > 0) {

            StringBuilder ids = new StringBuilder();

            for (LLResultTypes.FiducialResult tag : seen) {

                if (ids.length() > 0) {
                    ids.append(", ");
                }

                ids.append(tag.getFiducialId());
            }

            detectedTagIds = ids.toString();
        }

        tagCount = result.getBotposeTagCount();

        if (tagCount < MIN_TAGS) {

            if (detectedTagCount > 0) {
                status = "Sees tag(s) " + detectedTagIds
                        + " but none used for position - check field map";
            } else {
                status = "No AprilTag in view";
            }

            return;
        }

        double staleness = result.getStaleness();

        if (staleness > MAX_STALENESS_MS) {
            status = "Stale result: " + staleness + " ms";
            return;
        }

        avgTagDistanceInches = result.getBotposeAvgDist() * METERS_TO_INCHES;

        if (tagCount < 2
                && avgTagDistanceInches > MAX_SINGLE_TAG_DISTANCE_INCHES) {

            status = String.format(
                    "Single tag too far (%.0f in)",
                    avgTagDistanceInches
            );
            return;
        }

        Pose3D pose = result.getBotpose();

        if (pose == null) {
            status = "No botpose - check Limelight field map";
            return;
        }

        Position position = pose.getPosition().toUnit(DistanceUnit.INCH);

        rawX = position.x;
        rawY = position.y;

        rawYaw = pose.getOrientation().getYaw(AngleUnit.DEGREES);

        if (Double.isNaN(rawX)
                || Double.isNaN(rawY)
                || Double.isNaN(rawYaw)) {

            status = "Invalid pose values";
            return;
        }

        if (rawX == 0.0 && rawY == 0.0) {
            status = "Botpose is zero";
            return;
        }

        if (FORCE_QUARTER_TURNS >= 0) {

            quarterTurns = FORCE_QUARTER_TURNS % 4;

            headingError = normalizeAngle(
                    robotHeadingDegrees
                            - rawYaw
                            - 90.0 * quarterTurns
            );

        } else {

            double difference = normalizeAngle(
                    robotHeadingDegrees - rawYaw
            );

            int turns = (int) Math.round(difference / 90.0);

            quarterTurns = Math.floorMod(turns, 4);

            headingError = normalizeAngle(
                    difference - 90.0 * turns
            );
        }

        if (Math.abs(headingError) > HEADING_TOLERANCE_DEGREES) {

            status = String.format(
                    "Heading mismatch: %.1f degrees",
                    headingError
            );

            return;
        }

        double[] rotated = rotate(rawX, rawY, quarterTurns);

        double fieldX = rotated[0] + FIELD_CENTER_INCHES;
        double fieldY = rotated[1] + FIELD_CENTER_INCHES;

        if (fieldX < -FIELD_MARGIN_INCHES
                || fieldX > FIELD_SIZE_INCHES + FIELD_MARGIN_INCHES
                || fieldY < -FIELD_MARGIN_INCHES
                || fieldY > FIELD_SIZE_INCHES + FIELD_MARGIN_INCHES) {

            status = "Pose outside field boundaries";
            return;
        }

        double timestamp = result.getTimestamp();

        if (Double.isNaN(timestamp)) {
            status = "Invalid camera timestamp";
            return;
        }

        newFrame = Double.isNaN(lastTimestamp)
                || timestamp != lastTimestamp;

        lastTimestamp = timestamp;

        latencyMs =
                result.getStaleness()
                        + result.getCaptureLatency()
                        + result.getTargetingLatency();

        x = fieldX;
        y = fieldY;

        hasFix = true;

        status = newFrame ? "OK - new frame" : "OK - same frame";
    }

    private static double normalizeAngle(double angle) {

        while (angle > 180.0) {
            angle -= 360.0;
        }

        while (angle <= -180.0) {
            angle += 360.0;
        }

        return angle;
    }

    private static double[] rotate(double x, double y, int quarterTurns) {

        switch (Math.floorMod(quarterTurns, 4)) {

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

    public boolean hasFix() {
        return hasFix;
    }

    public boolean isNewFrame() {
        return newFrame;
    }

    public double getLatencyMs() {
        return latencyMs;
    }

    public double getX() {
        return x;
    }

    public double getY() {
        return y;
    }

    public double getRawX() {
        return rawX;
    }

    public double getRawY() {
        return rawY;
    }

    public double getRawYaw() {
        return rawYaw;
    }

    public int getQuarterTurns() {
        return quarterTurns;
    }

    public double getHeadingError() {
        return headingError;
    }

    public int getTagCount() {
        return tagCount;
    }

    /** Pipeline the Limelight reports it is running (-1 = no result yet). */
    public int getPipeline() {
        return activePipeline;
    }

    public int getDetectedTagCount() {
        return detectedTagCount;
    }

    public String getDetectedTagIds() {
        return detectedTagIds;
    }

    public double getAvgTagDistanceInches() {
        return avgTagDistanceInches;
    }

    public String getStatus() {
        return status;
    }
}