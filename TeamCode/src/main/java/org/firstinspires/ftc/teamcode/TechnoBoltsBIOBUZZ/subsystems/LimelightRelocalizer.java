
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
    public static final int ALL_TAGS_PIPELINE = 4;

    private static final int MIN_TAGS = 1;
    private static final double MAX_SINGLE_TAG_DISTANCE_INCHES = 96.0;
    private static final double METERS_TO_INCHES = 39.3701;
    private static final double MAX_TAG_DISAGREEMENT_INCHES = 15.0;
    private static final double MAX_STALENESS_MS = 200.0;
    private static final long SWITCH_SETTLE_MS = 300;

    // Compare the camera heading from Limelight with the heading predicted
    // by Pinpoint + turret. This is a validation check, not a coordinate
    // rotation.
    private static final double HEADING_TOLERANCE_DEGREES = 35.0;

    private static final double FIELD_CENTER_INCHES = 72.0;
    private static final double FIELD_SIZE_INCHES = 144.0;
    private static final double FIELD_MARGIN_INCHES = 6.0;

    // Limelight web UI camera transform must remain ALL ZERO.
    // Camera is 5 inches forward of the turret axis.
    // Turret axis is 4 inches behind the robot center.
    // Camera is centered left/right and faces forward at turret center.
    private static final double CAMERA_FORWARD_IN = 5.0;
    private static final double CAMERA_LEFT_IN = 0.0;
    private static final double CAMERA_YAW_DEGREES = 0.0;

    private static final boolean CAMERA_ON_TURRET = true;
    private static final double TURRET_AXIS_FORWARD_IN = -4.0;
    private static final double TURRET_AXIS_LEFT_IN = 0.0;

    // Recalibrate these only after the coordinate conversion is verified.
    // Previous tuner shifts are intentionally disabled because they were
    // calculated while the old quarter-turn conversion was active.
    private static final double MAP_SHIFT_X_IN = 0.0;
    private static final double MAP_SHIFT_Y_IN = 0.0;

    private int activePipeline = -1;
    private double avgTagDistanceInches = 0.0;
    private double tagSpreadInches = 0.0;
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

    private double headingError = 0.0;
    private double cameraOffsetX = 0.0;
    private double cameraOffsetY = 0.0;
    private double cameraFieldX = 0.0;
    private double cameraFieldY = 0.0;

    private int tagCount = 0;
    private int detectedTagCount = 0;
    private String detectedTagIds = "none";
    private String status = "Not initialized";

    public void init(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, DEVICE_NAME);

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
        update(robotHeadingDegrees, 0.0);
    }

    public void update(
            double robotHeadingDegrees,
            double turretAngleDegrees
    ) {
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

        if (activePipeline != ALL_TAGS_PIPELINE) {
            status = "Wrong pipeline: running " + activePipeline
                    + ", need " + ALL_TAGS_PIPELINE;
            return;
        }

        if (!result.isValid()) {
            status = "No valid target";
            return;
        }

        List<LLResultTypes.FiducialResult> seen =
                result.getFiducialResults();

        detectedTagCount = seen.size();

        if (detectedTagCount > 0) {
            StringBuilder ids = new StringBuilder();

            for (LLResultTypes.FiducialResult tag : seen) {
                if (ids.length() > 0) ids.append(", ");
                ids.append(tag.getFiducialId());
            }

            detectedTagIds = ids.toString();
        }

        tagCount = result.getBotposeTagCount();

        if (tagCount < MIN_TAGS) {
            status = detectedTagCount > 0
                    ? "Sees tags " + detectedTagIds
                      + " but none used for pose - check field map"
                    : "No AprilTag in view";
            return;
        }

        double staleness = result.getStaleness();

        if (staleness > MAX_STALENESS_MS) {
            status = "Stale result: " + staleness + " ms";
            return;
        }

        avgTagDistanceInches =
                result.getBotposeAvgDist() * METERS_TO_INCHES;

        if (tagCount == 1
                && avgTagDistanceInches > MAX_SINGLE_TAG_DISTANCE_INCHES) {
            status = String.format(
                    "Single tag too far (%.1f in)",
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

        // Compare the Limelight's camera heading with the expected camera
        // heading. Positive turret angle means the camera points left.
        double expectedCameraYaw =
                robotHeadingDegrees
                        + CAMERA_YAW_DEGREES
                        + (CAMERA_ON_TURRET ? turretAngleDegrees : 0.0);

        headingError = normalizeAngle(rawYaw - expectedCameraYaw);

        if (Math.abs(headingError) > HEADING_TOLERANCE_DEGREES) {
            status = String.format(
                    "Heading mismatch %.1f deg (LL %.1f, expected %.1f)",
                    headingError,
                    rawYaw,
                    expectedCameraYaw
            );
            return;
        }

        // Check whether individual tag pose estimates agree with the
        // combined botpose. Do not rotate their field coordinates.
        tagSpreadInches = 0.0;

        if (tagCount >= 2) {
            double worst = 0.0;

            for (LLResultTypes.FiducialResult tag : seen) {
                Pose3D own = tag.getRobotPoseFieldSpace();

                if (own == null) continue;

                Position ownPosition =
                        own.getPosition().toUnit(DistanceUnit.INCH);

                if (ownPosition.x == 0.0 && ownPosition.y == 0.0) {
                    continue;
                }

                double distance = Math.hypot(
                        ownPosition.x - rawX,
                        ownPosition.y - rawY
                );

                worst = Math.max(worst, distance);
            }

            tagSpreadInches = worst;

            if (tagSpreadInches > MAX_TAG_DISAGREEMENT_INCHES) {
                status = String.format(
                        "Tags disagree by %.1f in - ignored",
                        tagSpreadInches
                );
                return;
            }
        }

        // With the Limelight camera transform at zero, rawX/rawY represent
        // the camera's field position, not the robot center.
        //
        // Use Limelight's measured camera yaw to calculate the camera offset
        // direction. This avoids rotating the field pose itself.
        double robotHeadingFromCamera =
                rawYaw - CAMERA_YAW_DEGREES
                        - (CAMERA_ON_TURRET ? turretAngleDegrees : 0.0);

        double[] offset = cameraOffsetOnField(robotHeadingFromCamera,
                turretAngleDegrees);

        cameraOffsetX = offset[0];
        cameraOffsetY = offset[1];

        // Limelight coordinates are centered around field center in this
        // project, so convert them to the 0..144 inch field coordinates.
        cameraFieldX = rawX + FIELD_CENTER_INCHES;
        cameraFieldY = rawY + FIELD_CENTER_INCHES;

        double fieldX =
                cameraFieldX - cameraOffsetX - MAP_SHIFT_X_IN;

        double fieldY =
                cameraFieldY - cameraOffsetY - MAP_SHIFT_Y_IN;

        if (fieldX < -FIELD_MARGIN_INCHES
                || fieldX > FIELD_SIZE_INCHES + FIELD_MARGIN_INCHES
                || fieldY < -FIELD_MARGIN_INCHES
                || fieldY > FIELD_SIZE_INCHES + FIELD_MARGIN_INCHES) {
            status = String.format(
                    "Pose outside field: %.1f, %.1f",
                    fieldX,
                    fieldY
            );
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

        latencyMs = result.getStaleness()
                + result.getCaptureLatency()
                + result.getTargetingLatency();

        x = fieldX;
        y = fieldY;
        hasFix = true;

        status = newFrame ? "OK - new frame" : "OK - same frame";
    }

    private static double[] cameraOffsetOnField(
            double robotHeadingDegrees,
            double turretAngleDegrees
    ) {
        double forward = CAMERA_FORWARD_IN;
        double left = CAMERA_LEFT_IN;

        if (CAMERA_ON_TURRET) {
            double t = Math.toRadians(turretAngleDegrees);

            double turnedForward =
                    forward * Math.cos(t) - left * Math.sin(t);

            double turnedLeft =
                    forward * Math.sin(t) + left * Math.cos(t);

            forward = TURRET_AXIS_FORWARD_IN + turnedForward;
            left = TURRET_AXIS_LEFT_IN + turnedLeft;
        }

        double h = Math.toRadians(robotHeadingDegrees);

        return new double[]{
                forward * Math.cos(h) - left * Math.sin(h),
                forward * Math.sin(h) + left * Math.cos(h)
        };
    }

    private static double normalizeAngle(double angle) {
        while (angle > 180.0) angle -= 360.0;
        while (angle <= -180.0) angle += 360.0;
        return angle;
    }

    public boolean hasFix() { return hasFix; }
    public boolean isNewFrame() { return newFrame; }
    public double getLatencyMs() { return latencyMs; }
    public double getX() { return x; }
    public double getY() { return y; }
    public double getCameraFieldX() { return cameraFieldX; }
    public double getCameraFieldY() { return cameraFieldY; }
    public double getCameraOffsetX() { return cameraOffsetX; }
    public double getCameraOffsetY() { return cameraOffsetY; }
    public double getCameraForwardIn() { return CAMERA_FORWARD_IN; }
    public double getCameraLeftIn() { return CAMERA_LEFT_IN; }
    public double getMapShiftXIn() { return MAP_SHIFT_X_IN; }
    public double getMapShiftYIn() { return MAP_SHIFT_Y_IN; }
    public double getRawX() { return rawX; }
    public double getRawY() { return rawY; }
    public double getRawYaw() { return rawYaw; }
    public double getQuarterTurns() { return 0.0; }
    public double getHeadingError() { return headingError; }
    public int getTagCount() { return tagCount; }
    public int getPipeline() { return activePipeline; }
    public int getDetectedTagCount() { return detectedTagCount; }
    public String getDetectedTagIds() { return detectedTagIds; }
    public double getTagSpreadInches() { return tagSpreadInches; }
    public double getAvgTagDistanceInches() { return avgTagDistanceInches; }
    public String getStatus() { return status; }
}
