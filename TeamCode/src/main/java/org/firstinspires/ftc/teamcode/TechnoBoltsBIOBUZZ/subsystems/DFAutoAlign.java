package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class DFAutoAlign {

    private Servo turret;
    private GoBildaPinpointDriver pinpoint;

    // ==========================================
    // PINPOINT CALIBRATION
    // ==========================================

    private static final double X_OFFSET = 4.052313857191191;
    private static final double Y_OFFSET = 6.430513877568282;

    private static final GoBildaPinpointDriver.EncoderDirection X_POD_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;

    private static final GoBildaPinpointDriver.EncoderDirection Y_POD_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.REVERSED;

    public static final double START_X = 59.0;
    public static final double START_Y = 130.0;
    public static final double START_HEADING = 270.0;

    // ==========================================
    // FIELD TARGETS
    // ==========================================

    private static final double RED_X = 58.0;
    private static final double BLUE_X = 84.0;

    private static final double BOTTOM_Y = 58.0;
    private static final double TOP_Y = 82.0;
    private static final double MIDPOINT_Y = 70.75;

    private static final double MIDPOINT_MARGIN_INCHES = 0.0;

    private static final double START_BOTTOM_X_SHIFT = 0.0;
    private static final double START_BOTTOM_Y_SHIFT = 0.0;

    private double bottomXShift = START_BOTTOM_X_SHIFT;
    private double bottomYShift = START_BOTTOM_Y_SHIFT;

    private double allGoalsXShift = 0.0;
    private double allGoalsYShift = 0.0;

    // ==========================================
    // TURRET CALIBRATION
    // ==========================================

    public static final double TURRET_RANGE_DEGREES = 703.125;

    public static final double CENTER_POSITION = 0.5;

    public static final double TURRET_DIRECTION = 1.0;

    private static final double FORWARD_OFFSET_DEGREES = 0.0;

    // Software turret limits.
    private static final double TURRET_MIN_DEGREES = -138.0;
    private static final double TURRET_MAX_DEGREES = 225.0;

    private static final double SERVO_MIN = 0.0;
    private static final double SERVO_MAX = 1.0;

    // ==========================================
    // AUTOMATIC AIMING
    // ==========================================

    private static final double TURRET_STILL_DEADBAND_DEGREES = 0.75;

    private static final double STILL_SPEED_INCHES_PER_SEC = 2.0;
    private static final double STILL_TURN_DEGREES_PER_SEC = 6.0;

    // ==========================================
    // MANUAL TURRET
    // ==========================================

    private static final double MANUAL_MAX_DEGREES_PER_SEC = 90.0;

    private static final double MANUAL_DEADZONE = 0.10;

    private static final double MAX_MANUAL_DT = 0.05;

    // ==========================================
    // AUTONOMOUS START POSITIONS
    // ==========================================

    public enum AutoStart {

        BLUE_A(true, 84.2231, 132.7476, 90.0),
        BLUE_B(true, 81.2709, 8.2226, 270.0),
        RED_A(false, 58.38, 133.8196, 90.0),
        RED_B(false, 58.3881, 8.9647, 270.0);

        public final boolean isBlue;
        public final double x;
        public final double y;
        public final double headingDegrees;

        AutoStart(
                boolean isBlue,
                double x,
                double y,
                double headingDegrees
        ) {

            this.isBlue = isBlue;
            this.x = x;
            this.y = y;
            this.headingDegrees = headingDegrees;
        }
    }

    private static final double AUTO_HEADING_OFFSET_DEGREES = 0.0;

    private AutoStart autoStart = AutoStart.BLUE_A;

    // ==========================================
    // INTERNAL STATE
    // ==========================================

    private long lastMotionNs = 0;

    private double lastMotionX;
    private double lastMotionY;
    private double lastMotionHeading;

    private double speedInchesPerSec = 0.0;
    private double turnDegreesPerSec = 0.0;

    private boolean turretHeld = false;

    private long lastManualNs = 0;

    private double commandedAngle = 0.0;
    private double turretAngle = 0.0;

    private double robotX;
    private double robotY;
    private double robotHeading;

    private int encoderX;
    private int encoderY;

    private boolean aimingAtTop = false;
    private boolean aimSideKnown = false;

    private double targetX;
    private double targetY;
    private double targetDistance;

    private String targetName = "None";

    private double fieldAngle;

    private double requestedServoPosition;
    private double actualServoPosition;

    private boolean servoClamped;
    private boolean turretAtLimit;

    // ==========================================
    // INITIALIZATION
    // ==========================================

    public void initTurret(HardwareMap hardwareMap) {

        turret = hardwareMap.get(
                Servo.class,
                "turret"
        );

        setTurretAngleSafely(0.0);
    }

    public void initPinpoint(
            HardwareMap hardwareMap,
            Pose2D startingPose
    ) {

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class,
                "pinpoint"
        );

        pinpoint.setOffsets(
                X_OFFSET,
                Y_OFFSET,
                DistanceUnit.INCH
        );

        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );

        pinpoint.setEncoderDirections(
                X_POD_DIRECTION,
                Y_POD_DIRECTION
        );

        pinpoint.recalibrateIMU();

        pinpoint.setPosition(startingPose);

        updateRobotPosition();
    }

    // ==========================================
    // AUTONOMOUS
    // ==========================================

    public void startAuto(AutoStart start) {

        autoStart = start;

        aimSideKnown = false;

        lastMotionNs = 0;

        speedInchesPerSec = 0.0;
        turnDegreesPerSec = 0.0;

        updateAutoPose(
                start.x,
                start.y,
                start.headingDegrees
        );

        centerTurret();
    }

    public void updateAutoPose(
            double x,
            double y,
            double headingDegrees
    ) {

        robotX = x;
        robotY = y;

        robotHeading = normalizeAngle(
                headingDegrees + AUTO_HEADING_OFFSET_DEGREES
        );

        updateMotionEstimate();
    }

    public void alignAuto() {

        autoAlign(autoStart.isBlue);
    }

    public AutoStart getAutoStart() {

        return autoStart;
    }

    // ==========================================
    // POSITION RESET
    // ==========================================

    public void resetPosition(Pose2D startingPose) {

        if (pinpoint == null) return;

        aimSideKnown = false;

        pinpoint.setPosition(startingPose);

        lastMotionNs = 0;

        speedInchesPerSec = 0.0;
        turnDegreesPerSec = 0.0;

        updateRobotPosition();
    }

    public void nudgePosition(double dx, double dy) {

        if (pinpoint == null) return;

        updateRobotPosition();

        double newX = robotX + dx;
        double newY = robotY + dy;

        pinpoint.setPosX(newX, DistanceUnit.INCH);
        pinpoint.setPosY(newY, DistanceUnit.INCH);

        robotX = newX;
        robotY = newY;

        lastMotionX = robotX;
        lastMotionY = robotY;
    }

    // ==========================================
    // CENTRAL TURRET SAFETY
    // ==========================================

    private void setTurretAngleSafely(double requestedAngle) {

        double safeAngle = Math.max(
                TURRET_MIN_DEGREES,
                Math.min(TURRET_MAX_DEGREES, requestedAngle)
        );

        commandedAngle = safeAngle;
        turretAngle = safeAngle;

        turretAtLimit =
                Math.abs(safeAngle - TURRET_MIN_DEGREES) < 0.001
                        || Math.abs(safeAngle - TURRET_MAX_DEGREES) < 0.001;

        applyTurretPosition();
    }

    private void applyTurretPosition() {

        // Final angle safety check.
        double safeAngle = Math.max(
                TURRET_MIN_DEGREES,
                Math.min(TURRET_MAX_DEGREES, turretAngle)
        );

        commandedAngle = safeAngle;
        turretAngle = safeAngle;

        requestedServoPosition =
                CENTER_POSITION
                        + (safeAngle / TURRET_RANGE_DEGREES)
                        * TURRET_DIRECTION;

        // Final servo-position safety check.
        actualServoPosition = Math.max(
                SERVO_MIN,
                Math.min(SERVO_MAX, requestedServoPosition)
        );

        servoClamped =
                Math.abs(actualServoPosition - requestedServoPosition)
                        > 0.000001;

        if (turret != null) {
            turret.setPosition(actualServoPosition);
        }
    }

    // ==========================================
    // CENTER TURRET
    // ==========================================

    public void centerTurret() {

        turretHeld = false;

        lastManualNs = 0;

        setTurretAngleSafely(0.0);
    }

    // ==========================================
    // GOAL COORDINATE ADJUSTMENTS
    // ==========================================

    public void adjustBottomShift(
            double xChange,
            double yChange
    ) {

        bottomXShift += xChange;
        bottomYShift += yChange;
    }

    public void resetBottomShift() {

        bottomXShift = START_BOTTOM_X_SHIFT;
        bottomYShift = START_BOTTOM_Y_SHIFT;
    }

    public double getBottomXShift() {
        return bottomXShift;
    }

    public double getBottomYShift() {
        return bottomYShift;
    }

    public void adjustAllGoalCoordinates(
            double xChange,
            double yChange
    ) {

        allGoalsXShift += xChange;
        allGoalsYShift += yChange;
    }

    public void resetAllGoalCoordinates() {

        allGoalsXShift = 0.0;
        allGoalsYShift = 0.0;
    }

    public double getAllGoalsXShift() {
        return allGoalsXShift;
    }

    public double getAllGoalsYShift() {
        return allGoalsYShift;
    }

    // ==========================================
    // PINPOINT POSITION
    // ==========================================

    public void updateRobotPosition() {

        if (pinpoint == null) return;

        pinpoint.update();

        robotX = pinpoint.getPosX(DistanceUnit.INCH);
        robotY = pinpoint.getPosY(DistanceUnit.INCH);

        robotHeading = pinpoint.getHeading(AngleUnit.DEGREES);

        encoderX = pinpoint.getEncoderX();
        encoderY = pinpoint.getEncoderY();

        updateMotionEstimate();
    }

    // ==========================================
    // MOTION ESTIMATION
    // ==========================================

    private void updateMotionEstimate() {

        long nowNs = System.nanoTime();

        if (lastMotionNs == 0) {

            lastMotionNs = nowNs;

            lastMotionX = robotX;
            lastMotionY = robotY;
            lastMotionHeading = robotHeading;

            return;
        }

        double dt = (nowNs - lastMotionNs) / 1e9;

        if (dt < 0.005) return;

        double speed =
                Math.hypot(
                        robotX - lastMotionX,
                        robotY - lastMotionY
                ) / dt;

        double turn =
                Math.abs(
                        normalizeAngle(robotHeading - lastMotionHeading)
                ) / dt;

        speedInchesPerSec =
                0.7 * speedInchesPerSec + 0.3 * speed;

        turnDegreesPerSec =
                0.7 * turnDegreesPerSec + 0.3 * turn;

        lastMotionNs = nowNs;

        lastMotionX = robotX;
        lastMotionY = robotY;
        lastMotionHeading = robotHeading;
    }

    public boolean isRobotStill() {

        return speedInchesPerSec < STILL_SPEED_INCHES_PER_SEC
                && turnDegreesPerSec < STILL_TURN_DEGREES_PER_SEC;
    }

    public boolean isTurretHeld() {

        return turretHeld;
    }

    // ==========================================
    // TARGET SELECTION
    // ==========================================

    public void updateTarget(boolean isBlue) {

        updateRobotPosition();

        // Alliance selection.
        targetX = isBlue ? BLUE_X : RED_X;

        // Select top or bottom target using robot Y.
        if (!aimSideKnown) {

            aimingAtTop = robotY > MIDPOINT_Y;
            aimSideKnown = true;

        } else if (
                aimingAtTop
                        && robotY < MIDPOINT_Y - MIDPOINT_MARGIN_INCHES
        ) {

            aimingAtTop = false;

        } else if (
                !aimingAtTop
                        && robotY > MIDPOINT_Y + MIDPOINT_MARGIN_INCHES
        ) {

            aimingAtTop = true;
        }

        boolean isTop = aimingAtTop;

        targetY = isTop ? TOP_Y : BOTTOM_Y;

        if (!isTop) {

            targetX += bottomXShift;
            targetY += bottomYShift;
        }

        targetX += allGoalsXShift;
        targetY += allGoalsYShift;

        // Name the selected goal.
        if (isBlue && isTop) {

            targetName = "Top Blue";

        } else if (isBlue) {

            targetName = "Bottom Blue";

        } else if (isTop) {

            targetName = "Top Red";

        } else {

            targetName = "Bottom Red";
        }

        double deltaX = targetX - robotX;
        double deltaY = targetY - robotY;

        targetDistance = Math.hypot(deltaX, deltaY);

        fieldAngle = Math.toDegrees(
                Math.atan2(deltaY, deltaX)
        );
    }

    // ==========================================
    // AUTOMATIC TURRET TRACKING
    // ==========================================

    public void autoAlign(boolean isBlue) {

        updateTarget(isBlue);

        double wantedAngle =
                fieldAngle
                        - robotHeading
                        - FORWARD_OFFSET_DEGREES;

        double previousAngle = commandedAngle;

        double newAngle = chooseTurretAngle(wantedAngle);

        // Prevent unnecessary tiny movements while stationary.
        if (
                TURRET_STILL_DEADBAND_DEGREES > 0.0
                        && isRobotStill()
                        && Math.abs(newAngle - previousAngle)
                        < TURRET_STILL_DEADBAND_DEGREES
        ) {

            turretHeld = true;

            setTurretAngleSafely(previousAngle);

        } else {

            turretHeld = false;

            setTurretAngleSafely(newAngle);
        }
    }

    // ==========================================
    // SAFE ANGLE SELECTION
    // ==========================================

    /**
     * Selects the closest equivalent angle that is inside
     * the turret's software limits.
     *
     * Example:
     * A requested angle of 190 degrees can also be represented
     * as -170 degrees. The method checks both representations
     * and chooses the valid one closest to the current angle.
     *
     * No selected angle can exceed the configured limits.
     */
    private double chooseTurretAngle(double wantedAngle) {

        double base = normalizeAngle(wantedAngle);

        double bestAngle = commandedAngle;

        double bestDistance = Double.MAX_VALUE;

        boolean found = false;

        // Check equivalent angles separated by 360 degrees.
        for (int k = -3; k <= 3; k++) {

            double candidate = base + 360.0 * k;

            // Reject angles outside the software limits.
            if (
                    candidate < TURRET_MIN_DEGREES
                            || candidate > TURRET_MAX_DEGREES
            ) {
                continue;
            }

            double distance =
                    Math.abs(candidate - commandedAngle);

            if (!found || distance < bestDistance) {

                bestDistance = distance;
                bestAngle = candidate;
                found = true;
            }
        }

        // If no equivalent angle is valid, hold at the
        // closest safe boundary.
        if (!found) {

            double toMax = Math.abs(
                    normalizeAngle(base - TURRET_MAX_DEGREES)
            );

            double toMin = Math.abs(
                    normalizeAngle(base - TURRET_MIN_DEGREES)
            );

            bestAngle = toMax <= toMin
                    ? TURRET_MAX_DEGREES
                    : TURRET_MIN_DEGREES;
        }

        // Final safety clamp.
        return Math.max(
                TURRET_MIN_DEGREES,
                Math.min(TURRET_MAX_DEGREES, bestAngle)
        );
    }

    // ==========================================
    // MANUAL / EMERGENCY TURRET CONTROL
    // ==========================================

    /**
     * Positive joystick value = LEFT.
     * Negative joystick value = RIGHT.
     *
     * Manual movement is time-based and capped.
     * Every movement passes through the same safety limits.
     */
    public void manualTurret(double joystickX) {

        long nowNs = System.nanoTime();

        double dt = lastManualNs == 0
                ? 0.02
                : (nowNs - lastManualNs) / 1e9;

        lastManualNs = nowNs;

        dt = Math.max(0.0, Math.min(MAX_MANUAL_DT, dt));

        if (turret == null) return;

        if (Math.abs(joystickX) <= MANUAL_DEADZONE) return;

        double scaled =
                Math.signum(joystickX)
                        * joystickX
                        * joystickX;

        double movement =
                scaled * MANUAL_MAX_DEGREES_PER_SEC * dt;

        nudgeTurret(movement);
    }

    // ==========================================
    // NUDGE TURRET
    // ==========================================

    /**
     * Positive degrees = LEFT.
     * Negative degrees = RIGHT.
     */
    public void nudgeTurret(double degrees) {

        if (turret == null) return;

        double requestedAngle = commandedAngle + degrees;

        setTurretAngleSafely(requestedAngle);

        turretHeld = false;
    }

    // ==========================================
    // ANGLE NORMALIZATION
    // ==========================================

    private double normalizeAngle(double angle) {

        while (angle > 180.0) {
            angle -= 360.0;
        }

        while (angle < -180.0) {
            angle += 360.0;
        }

        return angle;
    }

    // ==========================================
    // GETTERS
    // ==========================================

    public double getRobotX() {
        return robotX;
    }

    public double getRobotY() {
        return robotY;
    }

    public double getRobotHeading() {
        return robotHeading;
    }

    public int getEncoderX() {
        return encoderX;
    }

    public int getEncoderY() {
        return encoderY;
    }

    public double getTargetX() {
        return targetX;
    }

    public double getTargetY() {
        return targetY;
    }

    public double getTargetDistance() {
        return targetDistance;
    }

    public String getTargetName() {
        return targetName;
    }

    public double getFieldAngle() {
        return fieldAngle;
    }

    public double getTurretAngle() {
        return turretAngle;
    }

    public double getRequestedServoPosition() {
        return requestedServoPosition;
    }

    public double getActualServoPosition() {
        return actualServoPosition;
    }

    public boolean isServoClamped() {
        return servoClamped;
    }

    public boolean isTurretAtLimit() {
        return turretAtLimit;
    }

    public double getTurretRange() {
        return TURRET_RANGE_DEGREES;
    }

    public double getTurretMinDegrees() {
        return TURRET_MIN_DEGREES;
    }

    public double getTurretMaxDegrees() {
        return TURRET_MAX_DEGREES;
    }
}