package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class MecanumDrivetrain {

    // ==========================================
    // MOTORS
    // ==========================================

    private DcMotorEx frontLeft;
    private DcMotorEx frontRight;
    private DcMotorEx backLeft;
    private DcMotorEx backRight;

    // ==========================================
    // MOTOR SETTINGS
    // ==========================================

    private static final double MAX_TICKS_PER_SECOND = 2000.0;

    private static final double DEADBAND = 0.03;

    // Individual motor compensation
    // Keep at 1.0 until testing is complete.

    private static final double FL_MULTIPLIER = 1.0;
    private static final double FR_MULTIPLIER = 1.0;
    private static final double BL_MULTIPLIER = 1.0;
    private static final double BR_MULTIPLIER = 1.0;

    // ==========================================
    // DRIVETRAIN GEOMETRY
    // ==========================================

    private static final double WHEELBASE = 10.5;
    private static final double TRACKWIDTH = 13.0;

    // Positive moves the desired pivot forward.
    private static final double ROTATION_OFFSET = 0;

    private static final double HALF_LENGTH = WHEELBASE / 2.0;
    private static final double HALF_WIDTH = TRACKWIDTH / 2.0;

    private static final double ROTATION_RADIUS =
            HALF_LENGTH + HALF_WIDTH;

    // ==========================================
    // INITIALIZATION
    // ==========================================

    public void init(HardwareMap hwMap) {

        frontLeft = hwMap.get(DcMotorEx.class, "front-left");
        frontRight = hwMap.get(DcMotorEx.class, "front-right");
        backLeft = hwMap.get(DcMotorEx.class, "back-left");
        backRight = hwMap.get(DcMotorEx.class, "back-right");

        // Motor directions
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);

        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);

        // Brake behavior
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Encoder velocity mode
        frontLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    // ==========================================
    // DRIVE
    // ==========================================

    public void drive(double x, double y, double turn) {

        // Joystick deadband
        if (Math.abs(x) < DEADBAND) x = 0;
        if (Math.abs(y) < DEADBAND) y = 0;
        if (Math.abs(turn) < DEADBAND) turn = 0;

        // Calculate rotational contribution
        double frontRotation =
                (ROTATION_RADIUS - ROTATION_OFFSET)
                        / ROTATION_RADIUS;

        double rearRotation =
                (ROTATION_RADIUS + ROTATION_OFFSET)
                        / ROTATION_RADIUS;

        // Mecanum calculations
        double fl = y + x + turn * frontRotation;
        double fr = y - x - turn * frontRotation;

        double bl = y - x + turn * rearRotation;
        double br = y + x - turn * rearRotation;

        // Normalize
        double max = Math.max(
                1.0,
                Math.max(
                        Math.max(Math.abs(fl), Math.abs(fr)),
                        Math.max(Math.abs(bl), Math.abs(br))
                )
        );

        fl /= max;
        fr /= max;
        bl /= max;
        br /= max;

        // Apply individual motor multipliers
        double flVelocity =
                fl * MAX_TICKS_PER_SECOND * FL_MULTIPLIER;

        double frVelocity =
                fr * MAX_TICKS_PER_SECOND * FR_MULTIPLIER;

        double blVelocity =
                bl * MAX_TICKS_PER_SECOND * BL_MULTIPLIER;

        double brVelocity =
                br * MAX_TICKS_PER_SECOND * BR_MULTIPLIER;

        // Command velocity
        frontLeft.setVelocity(flVelocity);
        frontRight.setVelocity(frVelocity);
        backLeft.setVelocity(blVelocity);
        backRight.setVelocity(brVelocity);
    }

    // ==========================================
    // STOP
    // ==========================================

    public void stop() {

        frontLeft.setVelocity(0);
        frontRight.setVelocity(0);
        backLeft.setVelocity(0);
        backRight.setVelocity(0);
    }

    // ==========================================
    // ACTUAL VELOCITY TELEMETRY
    // ==========================================

    public double getFrontLeftVelocity() {
        return frontLeft.getVelocity();
    }

    public double getFrontRightVelocity() {
        return frontRight.getVelocity();
    }

    public double getBackLeftVelocity() {
        return backLeft.getVelocity();
    }

    public double getBackRightVelocity() {
        return backRight.getVelocity();
    }

    // ==========================================
    // ROTATION COEFFICIENT TELEMETRY
    // ==========================================

    public double getFrontRotationCoefficient() {
        return (ROTATION_RADIUS - ROTATION_OFFSET)
                / ROTATION_RADIUS;
    }

    public double getRearRotationCoefficient() {
        return (ROTATION_RADIUS + ROTATION_OFFSET)
                / ROTATION_RADIUS;
    }
}
