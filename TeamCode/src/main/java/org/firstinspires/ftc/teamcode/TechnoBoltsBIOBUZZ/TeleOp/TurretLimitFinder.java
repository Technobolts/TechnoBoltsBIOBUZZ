package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems.DFAutoAlign;

/*
 * TURRET LIMIT FINDER
 *
 * Moves the turret by hand, in small steps, and shows its angle.
 * Use it to find how far the turret can really turn each way.
 *
 * Gamepad 1:
 *   D-pad right = turn one way (small step)
 *   D-pad left  = turn the other way (small step)
 *   Hold left bumper while pressing = big step
 *   Y           = back to center
 */
@TeleOp(name = "Turret Limit Finder", group = "TechnoBolts")
public class TurretLimitFinder extends LinearOpMode {

    private static final double SMALL_STEP = 0.005;
    private static final double BIG_STEP = 0.04;

    @Override
    public void runOpMode() {

        Servo turret = hardwareMap.get(Servo.class, "turret");

        double position = DFAutoAlign.CENTER_POSITION;

        turret.setPosition(position);

        boolean lastRight = false;
        boolean lastLeft = false;
        boolean lastY = false;

        telemetry.addLine("Ready. Press play.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            double step = gamepad1.left_bumper ? BIG_STEP : SMALL_STEP;

            if (gamepad1.dpad_right && !lastRight) {
                position += step;
            }
            lastRight = gamepad1.dpad_right;

            if (gamepad1.dpad_left && !lastLeft) {
                position -= step;
            }
            lastLeft = gamepad1.dpad_left;

            if (gamepad1.y && !lastY) {
                position = DFAutoAlign.CENTER_POSITION;
            }
            lastY = gamepad1.y;

            position = Math.max(0.0, Math.min(1.0, position));

            turret.setPosition(position);

            // Same math DFAutoAlign uses, backwards
            double angle = (position - DFAutoAlign.CENTER_POSITION)
                    * DFAutoAlign.TURRET_RANGE_DEGREES
                    / DFAutoAlign.TURRET_DIRECTION;

            telemetry.addData("Servo Position", "%.3f", position);
            telemetry.addData("Turret Angle (degrees)", "%.0f", angle);
            telemetry.addLine();
            telemetry.addLine("Move a little at a time. STOP before the turret");
            telemetry.addLine("hits a stop or pulls on a wire. Never force it.");
            telemetry.addLine("Write down the angle at each end.");
            telemetry.update();
        }
    }
}