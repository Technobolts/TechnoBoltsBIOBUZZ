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

    // Pinpoint offsets (copied from Pedro Constants.java)
    private static final double X_OFFSET = 5.341258612204725;
    private static final double Y_OFFSET = -4.328230610043984;

    // ===== POD DIRECTIONS (copied from Pedro Constants.java) =====
    private static final GoBildaPinpointDriver.EncoderDirection X_POD_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;
    private static final GoBildaPinpointDriver.EncoderDirection Y_POD_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.REVERSED;

    // Starting position
    public static final double START_X = 59.0;
    public static final double START_Y = 130.0;
    public static final double START_HEADING = 270.0;

    // Field targets
    private static final double RED_X = 58.0;
    private static final double BLUE_X = 84.0;

    private static final double BOTTOM_Y = 58.0;
    private static final double TOP_Y = 82.0;

    private static final double MIDPOINT_Y = 70.75;

    // ===== BOTTOM GOAL SHIFT (starting values) =====
    private static final double START_BOTTOM_X_SHIFT = 0.0;
    private static final double START_BOTTOM_Y_SHIFT = 0.0;

    // These change live when you press the D-pad
    private double bottomXShift = START_BOTTOM_X_SHIFT;
    private double bottomYShift = START_BOTTOM_Y_SHIFT;

    // Gear ratio (servo on 100 gear, turret on 240 gear)
    private static final double BIG_GEAR_TEETH = 240.0;
    private static final double SMALL_GEAR_TEETH = 100.0;
    private static final double SERVO_TURNS = 5.0;

    public static final double TURRET_RANGE_DEGREES =
            SERVO_TURNS * 360.0
                    * SMALL_GEAR_TEETH / BIG_GEAR_TEETH;

    // Turret calibration
    private static final double CENTER_POSITION = 0.5;
    private static final double TURRET_DIRECTION = 1.0;
    private static final double FORWARD_OFFSET_DEGREES = 0.0;

    // ===== WRAP POINT =====
    // The turret can point anywhere from (WRAP_POINT - 360) up to WRAP_POINT.
    // When the goal goes past WRAP_POINT, the turret snaps around to the other side.
    // 0 = straight ahead, 90 = left, 180 = behind, -90 = right.
    // 180 means it snaps when the goal is directly behind the robot.
    // Example: 250 lets it keep turning 70 degrees further past "behind" in the + direction.
    // Keep this number between -15 and 375 so the servo can reach every angle.
    private static final double WRAP_POINT_DEGREES = 210.0;

    // Robot position
    private double robotX;
    private double robotY;
    private double robotHeading;

    // Raw pod counts (for debugging)
    private int encoderX;
    private int encoderY;

    // Target position
    private double targetX;
    private double targetY;
    private double targetDistance;
    private String targetName = "None";

    // Calculations
    private double fieldAngle;
    private double turretAngle;

    private double requestedServoPosition;
    private double actualServoPosition;

    private boolean servoClamped;

    public void initTurret(HardwareMap hardwareMap) {

        turret = hardwareMap.get(
                Servo.class,
                "turret"
        );

        turret.setPosition(CENTER_POSITION);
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
    }

    public void resetPosition(Pose2D startingPose) {
        pinpoint.setPosition(startingPose);
    }

    public void centerTurret() {
        turret.setPosition(CENTER_POSITION);
    }

    // ===== Live tuning for the bottom goal =====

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

        pinpoint.update();

        robotX = pinpoint.getPosX(DistanceUnit.INCH);
        robotY = pinpoint.getPosY(DistanceUnit.INCH);
        robotHeading = pinpoint.getHeading(AngleUnit.DEGREES);

        encoderX = pinpoint.getEncoderX();
        encoderY = pinpoint.getEncoderY();
    }

    public void autoAlign(boolean isBlue) {

        // Continuously update Pinpoint
        updateRobotPosition();

        // Select alliance target
        targetX = isBlue ? BLUE_X : RED_X;

        // Select upper or lower goal
        boolean isTop = robotY > MIDPOINT_Y;

        targetY = isTop ? TOP_Y : BOTTOM_Y;

        // Shift the bottom goal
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

        // Calculate target distance
        double deltaX = targetX - robotX;
        double deltaY = targetY - robotY;

        targetDistance = Math.hypot(deltaX, deltaY);

        // Calculate field angle
        fieldAngle = Math.toDegrees(
                Math.atan2(deltaY, deltaX)
        );

        // Calculate robot-relative angle, then wrap it at the wrap point
        turretAngle = wrapAngle(
                fieldAngle - robotHeading - FORWARD_OFFSET_DEGREES
        );

        // Convert angle into servo position
        requestedServoPosition =
                CENTER_POSITION
                        + (turretAngle / TURRET_RANGE_DEGREES)
                        * TURRET_DIRECTION;

        // Clamp servo position
        servoClamped =
                requestedServoPosition < 0.0
                        || requestedServoPosition > 1.0;

        actualServoPosition = Math.max(
                0.0,
                Math.min(1.0, requestedServoPosition)
        );

        // Send new servo command every loop
        turret.setPosition(actualServoPosition);
    }

    // Puts the angle in the range (WRAP_POINT - 360) to WRAP_POINT
    private double wrapAngle(double angle) {

        while (angle > WRAP_POINT_DEGREES) {
            angle -= 360.0;
        }

        while (angle <= WRAP_POINT_DEGREES - 360.0) {
            angle += 360.0;
        }

        return angle;
    }

    // Telemetry getters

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
}