package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.ArrayList;
import java.util.List;

public class PoseFusion {

    // ----- when to correct (and when to leave odometry alone) -----
    // The camera result is averaged over this many frames before it is trusted.
    private static final int AVERAGE_FRAMES = 8;

    // Start correcting only when the AVERAGED gap is at least this big...
    private static final double TRIGGER_INCHES = 3.0;

    // ...and keep correcting until the averaged gap is down to this, then stop
    // and hold. A gap between SETTLE and TRIGGER is left alone, so noise in the
    // camera can not keep nudging the position (and the turret) around.
    private static final double SETTLE_INCHES = 1.0;

    // If the recent frames disagree with each other by more than this, the camera
    // is too noisy right now: do not correct.
    private static final double MAX_FRAME_SPREAD_INCHES = 3.0;

    private static final double MAX_CORRECTION_GAP_INCHES = 8.0;

    // Small correction strengths. A single tag is deliberately weaker.
    private static final double MULTI_TAG_GAIN = 0.15;
    private static final double SINGLE_TAG_GAIN = 0.05;

    private static final double MAX_SINGLE_TAG_GAP_INCHES = 5.0;
    private static final double MAX_TRUSTED_GAP_INCHES = 8.0;

    private static final double MAX_TURN_RATE_DEGREES_PER_SEC = 90.0;
    private static final double SETTLE_AFTER_TURN_MS = 250.0;

    private static final double HISTORY_MS = 1000.0;
    private static final double MAX_HISTORY_GAP_MS = 100.0;
    private static final double TURN_RATE_WINDOW_MS = 100.0;
    private static final double LIVE_SECONDS = 1.0;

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
    private int lastCheckTags = 0;

    private int blendCount = 0;
    private int snapCount = 0;

    private String lastAction = "none";
    private double lastCorrectionX = 0.0;
    private double lastCorrectionY = 0.0;
    private double lastCorrectionMs = -1.0;

    private double lastFastTurnMs = -1e9;

    // recent camera-minus-odometry gaps: {x, y, tag count}
    private final List<double[]> recent = new ArrayList<>();
    private boolean correcting = false;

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
            status = "OFF - odometry only";
        } else {
            history.clear();
            recent.clear();
            correcting = false;
            lastFastTurnMs = -1e9;
            status = "ON - waiting for Limelight";
        }
    }

    public boolean isEnabled() {
        return enabled;
    }

    public void update() {
        double now = System.nanoTime() / 1e6;

        // Update Pinpoint before recording its current sample.
        autoAlign.updateRobotPosition();

        history.add(new Sample(
                now,
                autoAlign.getRobotX(),
                autoAlign.getRobotY(),
                autoAlign.getRobotHeading()
        ));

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
            return;
        }

        if (!limelight.isNewFrame()) {
            return;
        }

        double currentTurnRate = turnRate(now);

        if (currentTurnRate > MAX_TURN_RATE_DEGREES_PER_SEC) {
            lastFastTurnMs = now;
            status = String.format(
                    "Turning fast (%.1f deg/s) - skipped",
                    currentTurnRate
            );
            return;
        }

        if (now - lastFastTurnMs < SETTLE_AFTER_TURN_MS) {
            status = "Settling after turn - skipped";
            return;
        }

        double frameTime = now - limelight.getLatencyMs();
        Sample atFrame = closest(frameTime);

        if (atFrame == null
                || Math.abs(atFrame.time - frameTime) > MAX_HISTORY_GAP_MS) {
            status = "No matching odometry history for camera frame";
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

        // Reject large disagreement. No automatic snap is allowed.
        if (error > MAX_TRUSTED_GAP_INCHES) {
            recent.clear();
            correcting = false;
            status = String.format(
                    "Limelight %.1f in from Pinpoint - rejected",
                    error
            );
            return;
        }

        int tags = limelight.getTagCount();

        // Collect the last few frames and judge them together
        recent.add(new double[]{errorX, errorY, tags});

        while (recent.size() > AVERAGE_FRAMES) {
            recent.remove(0);
        }

        if (recent.size() < AVERAGE_FRAMES) {
            status = "Collecting Limelight frames "
                    + recent.size() + "/" + AVERAGE_FRAMES;
            return;
        }

        double meanX = 0.0;
        double meanY = 0.0;
        double fewestTags = Double.MAX_VALUE;

        for (double[] r : recent) {
            meanX += r[0];
            meanY += r[1];
            fewestTags = Math.min(fewestTags, r[2]);
        }

        meanX /= recent.size();
        meanY /= recent.size();

        double meanGap = Math.hypot(meanX, meanY);

        double spread = 0.0;

        for (double[] r : recent) {
            spread = Math.max(spread, Math.hypot(r[0] - meanX, r[1] - meanY));
        }

        if (spread > MAX_FRAME_SPREAD_INCHES) {
            status = String.format(
                    "Limelight too noisy (frames differ by %.1f in) - holding",
                    spread
            );
            return;
        }

        if (!correcting) {

            if (meanGap < TRIGGER_INCHES) {
                status = String.format(
                        "HOLD - Limelight agrees (gap %.1f in)",
                        meanGap
                );
                return;
            }

            correcting = true;
        }

        if (meanGap <= SETTLE_INCHES) {
            correcting = false;
            status = String.format(
                    "SETTLED - holding (gap %.1f in)",
                    meanGap
            );
            return;
        }

        // A single distant tag is not strong enough to move odometry much.
        if (fewestTags < 2 && meanGap > MAX_SINGLE_TAG_GAP_INCHES) {
            correcting = false;
            status = String.format(
                    "Single-tag gap %.1f in - rejected",
                    meanGap
            );
            return;
        }

        double gain = fewestTags >= 2
                ? MULTI_TAG_GAIN
                : SINGLE_TAG_GAIN;

        double dx = meanX * gain;
        double dy = meanY * gain;

        applyCorrection(dx, dy);

        // The position moved, so the stored gaps shrink by the same amount
        for (double[] r : recent) {
            r[0] -= dx;
            r[1] -= dy;
        }

        lastAction = "BLEND";
        blendCount++;

        status = String.format(
                "CORRECTING - %d tags, gap %.1f in",
                (int) fewestTags,
                meanGap
        );
    }

    private void applyCorrection(double dx, double dy) {
        lastCorrectionX = dx;
        lastCorrectionY = dy;
        lastCorrectionMs = System.nanoTime() / 1e6;

        // Change only the Pinpoint X/Y position. Do not change heading.
        autoAlign.nudgePosition(dx, dy);

        // Keep history in the same corrected coordinate frame.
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
        if (history.size() < 2) return 0.0;

        Sample current = history.get(history.size() - 1);

        for (int i = history.size() - 2; i >= 0; i--) {
            Sample previous = history.get(i);

            if (now - previous.time >= TURN_RATE_WINDOW_MS) {
                double seconds =
                        (current.time - previous.time) / 1000.0;

                if (seconds <= 0.0) return 0.0;

                double headingChange = normalize(
                        current.heading - previous.heading
                );

                return Math.abs(headingChange) / seconds;
            }
        }

        return 0.0;
    }

    private static double normalize(double angle) {
        while (angle > 180.0) angle -= 360.0;
        while (angle <= -180.0) angle += 360.0;
        return angle;
    }

    public boolean isLive() {
        double since = getSecondsSinceCheck();
        return enabled && since >= 0.0 && since <= LIVE_SECONDS;
    }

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

    public String getLastCorrectionText() {
        if (lastCorrectionMs < 0.0) {
            return "none yet";
        }

        double secondsAgo =
                (System.nanoTime() / 1e6 - lastCorrectionMs) / 1000.0;

        return String.format(
                "%s moved odo %.2f, %.2f in (%.1f s ago)",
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
        if (lastCheckMs < 0.0) return -1.0;

        return (System.nanoTime() / 1e6 - lastCheckMs) / 1000.0;
    }
}