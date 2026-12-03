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

    private static final double X_OFFSET = 4.052313857191191;
    private static final double Y_OFFSET = 6.430513877568282;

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

    private static final double START_BOTTOM_X_SHIFT = 0.0;
    private static final double START_BOTTOM_Y_SHIFT = 0.0;

    private double bottomXShift = START_BOTTOM_X_SHIFT;
    private double bottomYShift = START_BOTTOM_Y_SHIFT;

    private static final double BIG_GEAR_TEETH = 240.0;
    private static final double SMALL_GEAR_TEETH = 100.0;
    private static final double SERVO_TURNS = 5.0;

    public static final double TURRET_RANGE_DEGREES =
            SERVO_TURNS * 360.0 * SMALL_GEAR_TEETH / BIG_GEAR_TEETH;

    public static final double CENTER_POSITION = 0.5;
    public static final double TURRET_DIRECTION = 1.0;

    private static final double FORWARD_OFFSET_DEGREES = 0.0;

    private static final double TURRET_MIN_DEGREES = -138.0;
    private static final double TURRET_MAX_DEGREES = 225.0;

    private double commandedAngle = 0.0;

    private double robotX;
    private double robotY;
    private double robotHeading;

    private int encoderX;
    private int encoderY;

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

    public void resetPosition(Pose2D startingPose) {

        pinpoint.setPosition(startingPose);

        updateRobotPosition();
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

    public void updateRobotPosition() {

        if (pinpoint == null) {
            return;
        }

        pinpoint.update();

        robotX = pinpoint.getPosX(DistanceUnit.INCH);
        robotY = pinpoint.getPosY(DistanceUnit.INCH);

        robotHeading = pinpoint.getHeading(AngleUnit.DEGREES);

        encoderX = pinpoint.getEncoderX();
        encoderY = pinpoint.getEncoderY();
    }

    public void autoAlign(boolean isBlue) {

        updateRobotPosition();

        targetX = isBlue ? BLUE_X : RED_X;

        boolean isTop = robotY > MIDPOINT_Y;

        targetY = isTop ? TOP_Y : BOTTOM_Y;

        if (!isTop) {

            targetX += bottomXShift;
            targetY += bottomYShift;
        }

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

        double wantedAngle =
                fieldAngle
                        - robotHeading
                        - FORWARD_OFFSET_DEGREES;

        boolean atLimit = chooseTurretAngle(wantedAngle);

        requestedServoPosition =
                CENTER_POSITION
                        + (turretAngle / TURRET_RANGE_DEGREES)
                        * TURRET_DIRECTION;

        actualServoPosition = Math.max(
                0.0,
                Math.min(1.0, requestedServoPosition)
        );

        servoClamped =
                atLimit
                        || Math.abs(actualServoPosition - requestedServoPosition) > 0.0001;

        turret.setPosition(actualServoPosition);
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

        boolean atLimit = false;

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

            atLimit = true;
        }

        turretAngle = bestAngle;
        commandedAngle = bestAngle;

        return atLimit;
    }

    private double normalizeAngle(double angle) {

        while (angle > 180.0) {
            angle -= 360.0;
        }

        while (angle < -180.0) {
            angle += 360.0;
        }

        return angle;
    }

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