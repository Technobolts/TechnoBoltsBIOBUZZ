package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems;

import com.qualcomm.hardware.andymark.AndyMarkColorSensor;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Tracks balls entering and leaving the robot and handles automatic overflow ejection.
 *
 * revColorIn        = REV Color Sensor V3 at the intake
 * andymarkColorOut  = AndyMark I2C Color and Proximity Sensor at the outtake
 * ballLight        = existing goBILDA RGB Indicator Light
 *
 * This class does not run the intake motor. When more than MAX_BALLS are inside,
 * the TeleOp should use shouldAutoEject() to open the gate and run the shooter.
 *
 * Manual count correction (Gamepad 2):
 *   Y           = +1 ball
 *   D-pad Down  = -1 ball
 * Use these whenever the count drifts from what is physically in the robot.
 */
public class BallCounterSystem {

    // Hardware configuration names. These must match Configure Robot exactly.
    public static final String REV_IN_NAME = "revColorIn";
    public static final String ANDYMARK_OUT_NAME = "andymarkColorOut";


    public static final String LIGHT_NAME = "ballLight";

    public static final int MAX_BALLS = 4;

    // Upper limit for the count so a stuck button or bad reading cannot run away.
    private static final int MAX_COUNT_LIMIT = 9;

    // Change this if the robot starts a match with balls already inside it.
    // Balls already sitting inside the robot cannot be inferred from pass-by sensors.
    public static final int STARTING_BALL_COUNT = 0;

    // Proximity trip and release thresholds. Tune these on the actual robot.
    // The release threshold must be larger than the trip threshold (hysteresis).
    public static final double REV_IN_DETECT_CM = 4.0;
    public static final double REV_IN_CLEAR_CM = 5.5;

    public static final double ANDYMARK_OUT_DETECT_MM = 50.0;
    public static final double ANDYMARK_OUT_CLEAR_MM = 65.0;

    // Debounce times. The debounce is only checked once per loop, so the real
    // minimum is one loop period (typically 10 to 25 ms with two I2C sensors).
    //
    // Intake: balls move slower, so a little filtering rejects noise.
    private static final double INTAKE_DETECT_DEBOUNCE_SECONDS = 0.015;
    private static final double INTAKE_CLEAR_DEBOUNCE_SECONDS = 0.030;

    // Outtake: balls leave fast and can be close together, so count on the
    // first reading and re-arm quickly. Hysteresis still prevents double counts.
    private static final double OUTTAKE_DETECT_DEBOUNCE_SECONDS = 0.0;
    private static final double OUTTAKE_CLEAR_DEBOUNCE_SECONDS = 0.010;

    // goBILDA RGB Indicator Light pulse range.
    private static final double LIGHT_MIN_PULSE_US = 500.0;
    private static final double LIGHT_MAX_PULSE_US = 2500.0;

    // Starting pulse values for the goBILDA color gradient.
    // Verify the actual colors on your light before competition.
    public static final double RED_PULSE_US = 1100.0;
    public static final double YELLOW_PULSE_US = 1300.0;
    public static final double BLUE_PULSE_US = 1700.0;

    private RevColorSensorV3 revColorIn;
    private AndyMarkColorSensor andymarkColorOut;
    private ServoImplEx statusLight;

    private final ProximityEdgeDetector intakeDetector = new ProximityEdgeDetector(
            INTAKE_DETECT_DEBOUNCE_SECONDS,
            INTAKE_CLEAR_DEBOUNCE_SECONDS
    );
    private final ProximityEdgeDetector outtakeDetector = new ProximityEdgeDetector(
            OUTTAKE_DETECT_DEBOUNCE_SECONDS,
            OUTTAKE_CLEAR_DEBOUNCE_SECONDS
    );

    private int ballsInRobot = STARTING_BALL_COUNT;
    private int totalBallsIn = 0;
    private int totalBallsOut = 0;

    private boolean autoEjectEnabled = true;
    private boolean lastOverrideButton = false;
    private boolean lastIncrementButton = false;
    private boolean lastDecrementButton = false;

    private double intakeDistanceCm = Double.NaN;
    private double outtakeDistanceMm = Double.NaN;
    private double lastLightPulseUs = Double.NaN;

    /** Call once from the OpMode's init(). */
    public void init(HardwareMap hardwareMap) {
        revColorIn = hardwareMap.get(RevColorSensorV3.class, REV_IN_NAME);
        andymarkColorOut = hardwareMap.get(AndyMarkColorSensor.class, ANDYMARK_OUT_NAME);

        statusLight = hardwareMap.get(ServoImplEx.class, LIGHT_NAME);
        statusLight.setPwmRange(
                new PwmControl.PwmRange(LIGHT_MIN_PULSE_US, LIGHT_MAX_PULSE_US)
        );

        // Establish each sensor's starting state without counting an object
        // that was already sitting in front of it during INIT.
        intakeDistanceCm = revColorIn.getDistance(DistanceUnit.CM);
        outtakeDistanceMm = andymarkColorOut.getDistance(DistanceUnit.MM);

        intakeDetector.seed(intakeDistanceCm, REV_IN_DETECT_CM);
        outtakeDetector.seed(outtakeDistanceMm, ANDYMARK_OUT_DETECT_MM);

        updateStatusLight();
    }

    /**
     * Call once per TeleOp loop.
     *
     * @param overrideButtonPressed  gamepad2.x         toggles automatic ejection on/off
     * @param incrementButtonPressed gamepad2.y         adds 1 to the ball count
     * @param decrementButtonPressed gamepad2.dpad_down subtracts 1 from the ball count
     *
     * Each button acts once per press (not continuously while held).
     * Ball counting stays active regardless of the auto-eject toggle.
     */
    public void update(
            boolean overrideButtonPressed,
            boolean incrementButtonPressed,
            boolean decrementButtonPressed
    ) {
        if (overrideButtonPressed && !lastOverrideButton) {
            autoEjectEnabled = !autoEjectEnabled;
        }
        lastOverrideButton = overrideButtonPressed;

        // Manual correction. These do not change the In/Out totals.
        if (incrementButtonPressed && !lastIncrementButton) {
            ballsInRobot = Math.min(MAX_COUNT_LIMIT, ballsInRobot + 1);
        }
        lastIncrementButton = incrementButtonPressed;

        if (decrementButtonPressed && !lastDecrementButton) {
            ballsInRobot = Math.max(0, ballsInRobot - 1);
        }
        lastDecrementButton = decrementButtonPressed;

        intakeDistanceCm = revColorIn.getDistance(DistanceUnit.CM);
        outtakeDistanceMm = andymarkColorOut.getDistance(DistanceUnit.MM);

        // A rising detection edge counts one ball entering.
        if (intakeDetector.update(
                intakeDistanceCm,
                REV_IN_DETECT_CM,
                REV_IN_CLEAR_CM
        )) {
            ballsInRobot = Math.min(MAX_COUNT_LIMIT, ballsInRobot + 1);
            totalBallsIn++;
        }

        // A rising detection edge at the outtake counts one ball leaving.
        if (outtakeDetector.update(
                outtakeDistanceMm,
                ANDYMARK_OUT_DETECT_MM,
                ANDYMARK_OUT_CLEAR_MM
        )) {
            totalBallsOut++;
            ballsInRobot = Math.max(0, ballsInRobot - 1);
        }

        updateStatusLight();
    }

    /**
     * Call from the OpMode's start() so buttons held during INIT do not
     * accidentally toggle auto-ejection or change the count when the match begins.
     */
    public void synchronizeButtons(
            boolean overrideButtonPressed,
            boolean incrementButtonPressed,
            boolean decrementButtonPressed
    ) {
        lastOverrideButton = overrideButtonPressed;
        lastIncrementButton = incrementButtonPressed;
        lastDecrementButton = decrementButtonPressed;
    }

    /** True when the count is above four and automatic ejection is enabled. */
    public boolean shouldAutoEject() {
        return autoEjectEnabled && ballsInRobot > MAX_BALLS;
    }

    public boolean isAutoEjectEnabled() {
        return autoEjectEnabled;
    }

    public int getBallCount() {
        return ballsInRobot;
    }

    /** Add these lines before the OpMode calls telemetry.update(). */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("BALL COUNT", "%d / %d", ballsInRobot, MAX_BALLS);
        telemetry.addData("Balls In / Out", "%d / %d", totalBallsIn, totalBallsOut);

        if (ballsInRobot == MAX_BALLS) {
            telemetry.addData("WARNING", "Maximum ball capacity reached (4/4)");
        } else if (ballsInRobot > MAX_BALLS) {
            telemetry.addData(
                    "WARNING",
                    "OVER CAPACITY (%d/%d)",
                    ballsInRobot,
                    MAX_BALLS
            );
        } else {
            telemetry.addData("WARNING", "Below maximum capacity");
        }

        telemetry.addData("Manual Count", "Gamepad 2: Y = +1, D-pad Down = -1");
        telemetry.addData(
                "Auto Ejection",
                autoEjectEnabled ? "ENABLED (Gamepad 2 X toggles)" : "DISABLED (Gamepad 2 X toggles)"
        );
        telemetry.addData("Auto Eject Active", shouldAutoEject() ? "YES" : "NO");
        telemetry.addData("REV Intake Distance", "%.1f cm", intakeDistanceCm);
        telemetry.addData("AndyMark Outtake Distance", "%.1f mm", outtakeDistanceMm);
    }

    private void updateStatusLight() {
        if (statusLight == null) {
            return;
        }

        double pulseUs;
        if (ballsInRobot > MAX_BALLS) {
            pulseUs = RED_PULSE_US;
        } else if (ballsInRobot == MAX_BALLS) {
            pulseUs = BLUE_PULSE_US;
        } else {
            pulseUs = YELLOW_PULSE_US;
        }

        if (pulseUs == lastLightPulseUs) {
            return;
        }

        lastLightPulseUs = pulseUs;
        double position = (pulseUs - LIGHT_MIN_PULSE_US)
                / (LIGHT_MAX_PULSE_US - LIGHT_MIN_PULSE_US);
        statusLight.setPosition(Math.max(0.0, Math.min(1.0, position)));
    }

    /**
     * Converts a proximity reading into one event per object pass.
     * It will not count the same ball repeatedly while it remains in view.
     * Each instance has its own debounce times.
     */
    private static class ProximityEdgeDetector {
        private final ElapsedTime timer = new ElapsedTime();
        private final double detectDebounceSeconds;
        private final double clearDebounceSeconds;

        private boolean objectPresent = false;
        private boolean timingDetection = false;
        private boolean timingClear = false;

        ProximityEdgeDetector(double detectDebounceSeconds, double clearDebounceSeconds) {
            this.detectDebounceSeconds = detectDebounceSeconds;
            this.clearDebounceSeconds = clearDebounceSeconds;
        }

        void seed(double distance, double detectThreshold) {
            objectPresent = Double.isFinite(distance)
                    && distance >= 0.0
                    && distance <= detectThreshold;
            timingDetection = false;
            timingClear = false;
            timer.reset();
        }

        boolean update(
                double distance,
                double detectThreshold,
                double clearThreshold
        ) {
            if (!Double.isFinite(distance) || distance < 0.0) {
                timingDetection = false;
                timingClear = false;
                return false;
            }

            if (!objectPresent) {
                if (distance <= detectThreshold) {
                    if (!timingDetection) {
                        timer.reset();
                        timingDetection = true;
                    }

                    // With a debounce of 0 this counts on the first reading.
                    if (timer.seconds() >= detectDebounceSeconds) {
                        objectPresent = true;
                        timingDetection = false;
                        return true;
                    }
                } else {
                    timingDetection = false;
                }
            } else {
                if (distance >= clearThreshold) {
                    if (!timingClear) {
                        timer.reset();
                        timingClear = true;
                    }

                    if (timer.seconds() >= clearDebounceSeconds) {
                        objectPresent = false;
                        timingClear = false;
                    }
                } else {
                    timingClear = false;
                }
            }

            return false;
        }
    }
}