package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.ArrayList;
import java.util.List;

public class PoseFusion {

    private static final double AGREE_INCHES = 1.5;

    private static final double BLEND_MAX_INCHES = 8.0;

    private static final double BLEND_GAIN = 0.25;

    // Seeing 2+ tags at once (all-tags pipeline) is much more accurate than
    // one tag, so a single-tag fix only gets half the correction strength.
    private static final double SINGLE_TAG_GAIN_SCALE = 0.5;

    private static final int CONFIRM_FRAMES = 3;

    private static final double CONFIRM_RADIUS_INCHES = 3.0;

    private static final double MAX_TURN_RATE_DEGREES_PER_SEC = 90.0;

    private static final double HISTORY_MS = 1000.0;

    private static final double MAX_HISTORY_GAP_MS = 100.0;

    private static final double TURN_RATE_WINDOW_MS = 100.0;

    private static class Sample {

        double time;
        double x;
        double y;
        double heading;

        Sample(double time, double x, double y, double heading) {

            this.time = time;
            this.x = x;
            this.y = y;
            this.heading = heading;
        }
    }

    private final DFAutoAlign autoAlign;
    private final LimelightRelocalizer limelight;

    private final List<Sample> history = new ArrayList<>();

    private boolean enabled = true;

    private String status = "Starting";

    private double lastError = 0.0;

    private double lastCheckMs = -1.0;

    private int blendCount = 0;
    private int snapCount = 0;

    // A Limelight check newer than this counts as "live"
    private static final double LIVE_SECONDS = 1.0;

    private int lastCheckTags = 0;

    private String lastAction = "none";
    private double lastCorrectionX = 0.0;
    private double lastCorrectionY = 0.0;
    private double lastCorrectionMs = -1.0;

    private int disagreeFrames = 0;

    private double disagreeX = 0.0;
    private double disagreeY = 0.0;

    public PoseFusion(
            DFAutoAlign autoAlign,
            LimelightRelocalizer limelight
    ) {

        this.autoAlign = autoAlign;
        this.limelight = limelight;
    }

    public void setEnabled(boolean enabled) {

        this.enabled = enabled;

        if (!enabled) {

            disagreeFrames = 0;

            status = "OFF - odometry only";

        } else {

            status = "ON - waiting for Limelight";
        }
    }

    public boolean isEnabled() {
        return enabled;
    }

    public void update() {

        double now = System.nanoTime() / 1e6;

        // Save current Pinpoint position
        history.add(new Sample(
                now,
                autoAlign.getRobotX(),
                autoAlign.getRobotY(),
                autoAlign.getRobotHeading()
        ));

        // Remove old history
        while (history.size() > 1
                && now - history.get(0).time > HISTORY_MS) {

            history.remove(0);
        }

        if (!enabled) {

            status = "OFF - odometry only";

            return;
        }

        if (!limelight.hasFix()) {

            status = "Odometry only (" + limelight.getStatus() + ")";

            disagreeFrames = 0;

            return;
        }

        // Do not process the same camera frame twice
        if (!limelight.isNewFrame()) {
            return;
        }

        double currentTurnRate = turnRate(now);

        if (currentTurnRate > MAX_TURN_RATE_DEGREES_PER_SEC) {

            status = String.format(
                    "Turning fast (%.1f deg/s) - correction skipped",
                    currentTurnRate
            );

            disagreeFrames = 0;

            return;
        }

        double frameTime = now - limelight.getLatencyMs();

        Sample atFrame = closest(frameTime);

        if (atFrame == null
                || Math.abs(atFrame.time - frameTime) > MAX_HISTORY_GAP_MS) {

            status = "No matching odometry history for camera frame";

            disagreeFrames = 0;

            return;
        }

        double llX = limelight.getX();
        double llY = limelight.getY();

        double errorX = llX - atFrame.x;
        double errorY = llY - atFrame.y;

        double error = Math.hypot(errorX, errorY);

        lastError = error;

        lastCheckMs = now;

        lastCheckTags = limelight.getTagCount();

        // Positions agree
        if (error <= AGREE_INCHES) {

            disagreeFrames = 0;

            status = "AGREE";

            return;
        }

        // Medium disagreement: gradually blend
        if (error <= BLEND_MAX_INCHES) {

            disagreeFrames = 0;

            double gain = BLEND_GAIN
                    * (limelight.getTagCount() >= 2 ? 1.0 : SINGLE_TAG_GAIN_SCALE);

            applyCorrection(
                    errorX * gain,
                    errorY * gain
            );

            lastAction = "BLEND";

            blendCount++;

            status = "BLENDING (" + limelight.getTagCount() + " tags)";

            return;
        }

        // Large disagreement: require consistent readings
        if (disagreeFrames > 0
                && Math.hypot(
                llX - disagreeX,
                llY - disagreeY
        ) <= CONFIRM_RADIUS_INCHES) {

            disagreeFrames++;

        } else {

            disagreeFrames = 1;
        }

        disagreeX = llX;
        disagreeY = llY;

        if (disagreeFrames >= CONFIRM_FRAMES) {

            applyCorrection(errorX, errorY);

            lastAction = "SNAP";

            snapCount++;

            disagreeFrames = 0;

            status = "SNAPPED to Limelight (" + limelight.getTagCount() + " tags)";

        } else {

            status = "Checking disagreement ("
                    + disagreeFrames
                    + "/"
                    + CONFIRM_FRAMES
                    + ")";
        }
    }

    private void applyCorrection(double dx, double dy) {

        lastCorrectionX = dx;
        lastCorrectionY = dy;
        lastCorrectionMs = System.nanoTime() / 1e6;

        // Refresh Pinpoint before applying correction
        autoAlign.updateRobotPosition();

        double correctedX = autoAlign.getRobotX() + dx;
        double correctedY = autoAlign.getRobotY() + dy;

        double currentHeading = autoAlign.getRobotHeading();

        autoAlign.resetPosition(
                new Pose2D(
                        DistanceUnit.INCH,
                        correctedX,
                        correctedY,
                        AngleUnit.DEGREES,
                        currentHeading
                )
        );

        // Shift stored history into the corrected coordinate frame
        for (Sample sample : history) {

            sample.x += dx;
            sample.y += dy;
        }
    }

    private Sample closest(double time) {

        Sample best = null;

        for (Sample sample : history) {

            if (best == null
                    || Math.abs(sample.time - time)
                    < Math.abs(best.time - time)) {

                best = sample;
            }
        }

        return best;
    }

    private double turnRate(double now) {

        if (history.size() < 2) {
            return 0.0;
        }

        Sample current = history.get(history.size() - 1);

        for (int i = history.size() - 2; i >= 0; i--) {

            Sample previous = history.get(i);

            if (now - previous.time >= TURN_RATE_WINDOW_MS) {

                double seconds =
                        (current.time - previous.time) / 1000.0;

                if (seconds <= 0.0) {
                    return 0.0;
                }

                double headingChange = normalize(
                        current.heading - previous.heading
                );

                return Math.abs(headingChange) / seconds;
            }
        }

        return 0.0;
    }

    private static double normalize(double angle) {

        while (angle > 180.0) {
            angle -= 360.0;
        }

        while (angle <= -180.0) {
            angle += 360.0;
        }

        return angle;
    }

    /** True if the Limelight compared itself to odometry in the last second. */
    public boolean isLive() {

        double since = getSecondsSinceCheck();

        return enabled && since >= 0.0 && since <= LIVE_SECONDS;
    }

    /** One line that says whether relocalization is working right now. */
    public String getHeadline() {

        if (!enabled) {
            return "OFF - odometry only (press Y to turn on)";
        }

        if (isLive()) {
            return String.format(
                    "LIVE - Limelight checking odo (%d tags, %.1f in apart)",
                    lastCheckTags,
                    lastError
            );
        }

        return "ODO ONLY - " + limelight.getStatus();
    }

    /** What the last correction was and how long ago it happened. */
    public String getLastCorrectionText() {

        if (lastCorrectionMs < 0.0) {
            return "none yet";
        }

        double secondsAgo =
                (System.nanoTime() / 1e6 - lastCorrectionMs) / 1000.0;

        return String.format(
                "%s moved odo %.1f, %.1f in (%.1f s ago)",
                lastAction,
                lastCorrectionX,
                lastCorrectionY,
                secondsAgo
        );
    }

    public String getStatus() {
        return status;
    }

    public double getLastError() {
        return lastError;
    }

    public int getBlendCount() {
        return blendCount;
    }

    public int getSnapCount() {
        return snapCount;
    }

    public double getSecondsSinceCheck() {

        if (lastCheckMs < 0.0) {
            return -1.0;
        }

        return (System.nanoTime() / 1e6 - lastCheckMs) / 1000.0;
    }
}