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

    private static final double X_OFFSET = 5.341258612204725;
    private static final double Y_OFFSET = -4.328230610043984;

    private static final GoBildaPinpointDriver.EncoderDirection X_POD_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;

    private static final GoBildaPinpointDriver.EncoderDirection Y_POD_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.REVERSED;

    public static final double START_X = 59.0;
    public static final double START_Y = 130.0;
    public static final double START_HEADING = 270.0;

    private static final double RED_X = 58.0;
    private static final double BLUE_X = 84.0;
    private static final double BOTTOM_Y = 58.0;
    private static final double TOP_Y = 82.0;
    private static final double MIDPOINT_Y = 70.75;

    // How far PAST the midpoint the robot must be before the turret switches
    // between the top and bottom goal.
    //   0.0 = switch exactly at MIDPOINT_Y (the original behavior).
    // If the target name ever flickers back and forth while you drive along the
    // midpoint, try 2.0. Larger values make the switch later.
    private static final double MIDPOINT_MARGIN_INCHES = 0.0;

    private static final double START_BOTTOM_X_SHIFT = 0.0;
    private static final double START_BOTTOM_Y_SHIFT = 0.0;

    private double bottomXShift = START_BOTTOM_X_SHIFT;
    private double bottomYShift = START_BOTTOM_Y_SHIFT;
    private double allGoalsXShift = 0.0;
    private double allGoalsYShift = 0.0;

    // Measured: servo 0.500 = center, 0.628 = 90 degrees left.
    // 90 / (0.628 - 0.500) = 703.125 degrees per servo travel.
    public static final double TURRET_RANGE_DEGREES = 703.125;
    public static final double CENTER_POSITION = 0.5;
    public static final double TURRET_DIRECTION = 1.0;

    private static final double FORWARD_OFFSET_DEGREES = 0.0;
    private static final double TURRET_MIN_DEGREES = -138.0;
    private static final double TURRET_MAX_DEGREES = 225.0;

    // The turret can only turn from TURRET_MIN_DEGREES to TURRET_MAX_DEGREES, so
    // there is one "seam" where the goal is almost directly behind the turret's
    // stop. If the goal's direction crosses that seam, the turret has to unwind
    // almost a full turn (about 350 degrees), and it aims at nothing useful while
    // it does. If the goal's direction is only a little past the stop, the turret
    // now waits at the stop instead (at most this many degrees off the goal) and
    // only unwinds once the goal is clearly past it.
    //   0.0 = off (the old behavior: always unwind immediately).
    private static final double SEAM_HOLD_DEGREES = 20.0;

    // ----- when NOT to move the turret -----
    // While the robot is standing still, odometry/Limelight corrections can shift
    // the aim by a fraction of a degree. Moving the turret for that only makes it
    // twitch, so a change smaller than this is ignored until it grows past it.
    // Set to 0.0 to turn this off.
    private static final double TURRET_STILL_DEADBAND_DEGREES = 0.75;
    private static final double STILL_SPEED_INCHES_PER_SEC = 2.0;
    private static final double STILL_TURN_DEGREES_PER_SEC = 6.0;

    // ----- emergency / manual turret control -----
    private static final double MANUAL_MAX_DEGREES_PER_SEC = 90.0;
    private static final double MANUAL_DEADZONE = 0.10;

    private long lastMotionNs = 0;
    private double lastMotionX;
    private double lastMotionY;
    private double lastMotionHeading;
    private double speedInchesPerSec = 0.0;
    private double turnDegreesPerSec = 0.0;
    private boolean turretHeld = false;
    private long lastManualNs = 0;

    private double commandedAngle = 0.0;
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
    private double turretAngle;

    private double requestedServoPosition;
    private double actualServoPosition;
    private boolean servoClamped;

    public void initTurret(HardwareMap hardwareMap) {
        turret = hardwareMap.get(Servo.class, "turret");
        centerTurret();
    }

    public void initPinpoint(HardwareMap hardwareMap, Pose2D startingPose) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        pinpoint.setOffsets(X_OFFSET, Y_OFFSET, DistanceUnit.INCH);

        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );

        pinpoint.setEncoderDirections(X_POD_DIRECTION, Y_POD_DIRECTION);
        pinpoint.recalibrateIMU();
        pinpoint.setPosition(startingPose);

        updateRobotPosition();
    }

    public void resetPosition(Pose2D startingPose) {
        if (pinpoint == null) return;
        aimSideKnown = false;   // pick the nearest goal again from the new position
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

        // A correction is not the robot moving, so do not count it as speed
        lastMotionX = robotX;
        lastMotionY = robotY;
    }

    public void centerTurret() {
        commandedAngle = 0.0;
        turretAngle = 0.0;
        requestedServoPosition = CENTER_POSITION;
        actualServoPosition = CENTER_POSITION;
        servoClamped = false;

        if (turret != null) {
            turret.setPosition(CENTER_POSITION);
        }
    }

    public void adjustBottomShift(double xChange, double yChange) {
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

    public void adjustAllGoalCoordinates(double xChange, double yChange) {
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

        // This method runs several times per loop; only measure over >= 5 ms
        if (dt < 0.005) {
            return;
        }

        double speed = Math.hypot(robotX - lastMotionX, robotY - lastMotionY) / dt;
        double turn = Math.abs(normalizeAngle(robotHeading - lastMotionHeading)) / dt;

        speedInchesPerSec = 0.7 * speedInchesPerSec + 0.3 * speed;
        turnDegreesPerSec = 0.7 * turnDegreesPerSec + 0.3 * turn;

        lastMotionNs = nowNs;
        lastMotionX = robotX;
        lastMotionY = robotY;
        lastMotionHeading = robotHeading;
    }

    /** True when the robot is standing (almost) still. */
    public boolean isRobotStill() {
        return speedInchesPerSec < STILL_SPEED_INCHES_PER_SEC
                && turnDegreesPerSec < STILL_TURN_DEGREES_PER_SEC;
    }

    /** True while the turret is deliberately NOT following a tiny aim change. */
    public boolean isTurretHeld() {
        return turretHeld;
    }

    public void updateTarget(boolean isBlue) {
        updateRobotPosition();

        targetX = isBlue ? BLUE_X : RED_X;
        if (!aimSideKnown) {
            aimingAtTop = robotY > MIDPOINT_Y;
            aimSideKnown = true;
        } else if (aimingAtTop && robotY < MIDPOINT_Y - MIDPOINT_MARGIN_INCHES) {
            aimingAtTop = false;
        } else if (!aimingAtTop && robotY > MIDPOINT_Y + MIDPOINT_MARGIN_INCHES) {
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

        if (isBlue && isTop) targetName = "Top Blue";
        else if (isBlue) targetName = "Bottom Blue";
        else if (isTop) targetName = "Top Red";
        else targetName = "Bottom Red";

        double deltaX = targetX - robotX;
        double deltaY = targetY - robotY;

        targetDistance = Math.hypot(deltaX, deltaY);
        fieldAngle = Math.toDegrees(Math.atan2(deltaY, deltaX));
    }

    public void autoAlign(boolean isBlue) {
        updateTarget(isBlue);

        double wantedAngle =
                fieldAngle - robotHeading - FORWARD_OFFSET_DEGREES;

        double previousAngle = commandedAngle;

        chooseTurretAngle(wantedAngle);

        // Standing still and the aim only changed a hair: leave the turret alone
        if (TURRET_STILL_DEADBAND_DEGREES > 0.0
                && isRobotStill()
                && Math.abs(commandedAngle - previousAngle)
                < TURRET_STILL_DEADBAND_DEGREES) {

            commandedAngle = previousAngle;
            turretAngle = previousAngle;
            turretHeld = true;

        } else {
            turretHeld = false;
        }

        applyTurretPosition();
    }

    /**
     * Manual / emergency turret control. Pass the stick value: positive turns the
     * turret LEFT (counter-clockwise), negative turns it RIGHT. Speed is based on
     * time (not loop speed), and small stick movements give fine control.
     */
    public void manualTurret(double joystickX) {
        long nowNs = System.nanoTime();

        double dt = lastManualNs == 0
                ? 0.02
                : (nowNs - lastManualNs) / 1e9;

        lastManualNs = nowNs;
        dt = Math.min(dt, 0.1);

        if (turret == null) return;
        if (Math.abs(joystickX) <= MANUAL_DEADZONE) return;

        double scaled = Math.signum(joystickX) * joystickX * joystickX;

        nudgeTurret(scaled * MANUAL_MAX_DEGREES_PER_SEC * dt);
    }

    /** Turn the turret by a number of degrees (positive = left). Stays inside the limits. */
    public void nudgeTurret(double degrees) {
        if (turret == null) return;

        double newAngle = commandedAngle + degrees;

        newAngle = Math.max(
                TURRET_MIN_DEGREES,
                Math.min(TURRET_MAX_DEGREES, newAngle)
        );

        commandedAngle = newAngle;
        turretAngle = newAngle;
        turretHeld = false;
        applyTurretPosition();
    }

    private void applyTurretPosition() {
        requestedServoPosition =
                CENTER_POSITION
                        + (turretAngle / TURRET_RANGE_DEGREES)
                        * TURRET_DIRECTION;

        actualServoPosition = Math.max(
                0.0,
                Math.min(1.0, requestedServoPosition)
        );

        servoClamped = actualServoPosition != requestedServoPosition;

        if (turret != null) {
            turret.setPosition(actualServoPosition);
        }
    }

    private boolean chooseTurretAngle(double wantedAngle) {
        double base = normalizeAngle(wantedAngle);
        double bestAngle = 0.0;
        double bestDistance = Double.MAX_VALUE;
        boolean found = false;

        for (int k = -3; k <= 3; k++) {
            double candidate = base + 360.0 * k;

            if (candidate < TURRET_MIN_DEGREES
                    || candidate > TURRET_MAX_DEGREES) {
                continue;
            }

            double distance = Math.abs(candidate - commandedAngle);

            if (distance < bestDistance) {
                bestDistance = distance;
                bestAngle = candidate;
                found = true;
            }
        }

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

        // Small miss past the stop: wait there instead of a near-full-turn unwind
        if (found
                && SEAM_HOLD_DEGREES > 0.0
                && Math.abs(bestAngle - commandedAngle) > 180.0) {

            double limit = commandedAngle
                    >= (TURRET_MIN_DEGREES + TURRET_MAX_DEGREES) / 2.0
                    ? TURRET_MAX_DEGREES
                    : TURRET_MIN_DEGREES;

            if (Math.abs(normalizeAngle(base - limit)) <= SEAM_HOLD_DEGREES) {
                bestAngle = limit;
            }
        }

        turretAngle = bestAngle;
        commandedAngle = bestAngle;

        return !found;
    }

    private double normalizeAngle(double angle) {
        while (angle > 180.0) angle -= 360.0;
        while (angle < -180.0) angle += 360.0;
        return angle;
    }

    public double getRobotX() { return robotX; }
    public double getRobotY() { return robotY; }
    public double getRobotHeading() { return robotHeading; }
    public int getEncoderX() { return encoderX; }
    public int getEncoderY() { return encoderY; }
    public double getTargetX() { return targetX; }
    public double getTargetY() { return targetY; }
    public double getTargetDistance() { return targetDistance; }
    public String getTargetName() { return targetName; }
    public double getFieldAngle() { return fieldAngle; }
    public double getTurretAngle() { return turretAngle; }
    public double getRequestedServoPosition() { return requestedServoPosition; }
    public double getActualServoPosition() { return actualServoPosition; }
    public boolean isServoClamped() { return servoClamped; }
    public double getTurretRange() { return TURRET_RANGE_DEGREES; }
    public double getTurretMinDegrees() { return TURRET_MIN_DEGREES; }
    public double getTurretMaxDegrees() { return TURRET_MAX_DEGREES; }
}