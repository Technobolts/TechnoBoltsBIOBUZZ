package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name = "DFAutoAlign Test", group = "TechnoBolts")
public class DFAutoAlignTest extends LinearOpMode {

    private DFAutoAlign autoAlign;

    private boolean isBlue = true;
    private boolean tracking = false;

    private boolean previousA = false;
    private boolean previousB = false;
    private boolean previousX = false;
    private boolean previousY = false;
    private boolean previousRB = false;
    private boolean previousUp = false;
    private boolean previousDown = false;
    private boolean previousLeft = false;
    private boolean previousRight = false;

    @Override
    public void runOpMode() {

        autoAlign = new DFAutoAlign();

        autoAlign.initTurret(hardwareMap);

        Pose2D startingPose = new Pose2D(
                DistanceUnit.INCH,
                DFAutoAlign.START_X,
                DFAutoAlign.START_Y,
                AngleUnit.DEGREES,
                DFAutoAlign.START_HEADING
        );

        autoAlign.initPinpoint(hardwareMap, startingPose);

        telemetry.addLine("DFAutoAlign Initialized");
        telemetry.addLine("Press RIGHT BUMPER to start/stop tracking");
        telemetry.update();

        waitForStart();

        // Set the position again now that the IMU has finished calibrating
        autoAlign.resetPosition(startingPose);

        while (opModeIsActive()) {

            // A toggles alliance
            if (gamepad1.a && !previousA) {
                isBlue = !isBlue;
            }
            previousA = gamepad1.a;

            // X resets Pinpoint
            if (gamepad1.x && !previousX) {
                autoAlign.resetPosition(startingPose);
            }
            previousX = gamepad1.x;

            // Y centers turret and stops tracking
            if (gamepad1.y && !previousY) {
                tracking = false;
                autoAlign.centerTurret();
            }
            previousY = gamepad1.y;

            // B resets the bottom goal tuning
            if (gamepad1.b && !previousB) {
                autoAlign.resetBottomShift();
            }
            previousB = gamepad1.b;

            // D-pad tunes the bottom goal (hold left bumper for big steps)
            double step = gamepad1.left_bumper ? 6.0 : 1.0;

            if (gamepad1.dpad_right && !previousRight) {
                autoAlign.adjustBottomShift(step, 0);
            }
            previousRight = gamepad1.dpad_right;

            if (gamepad1.dpad_left && !previousLeft) {
                autoAlign.adjustBottomShift(-step, 0);
            }
            previousLeft = gamepad1.dpad_left;

            if (gamepad1.dpad_up && !previousUp) {
                autoAlign.adjustBottomShift(0, step);
            }
            previousUp = gamepad1.dpad_up;

            if (gamepad1.dpad_down && !previousDown) {
                autoAlign.adjustBottomShift(0, -step);
            }
            previousDown = gamepad1.dpad_down;

            // Right bumper toggles tracking on/off
            if (gamepad1.right_bumper && !previousRB) {
                tracking = !tracking;
            }
            previousRB = gamepad1.right_bumper;

            if (tracking) {
                autoAlign.autoAlign(isBlue);
            } else {
                autoAlign.updateRobotPosition();
            }

            telemetry.addLine("===== STATUS =====");
            telemetry.addData("TRACKING", tracking ? "ON" : "OFF");
            telemetry.addData("Alliance", isBlue ? "BLUE" : "RED");

            telemetry.addLine("===== BOTTOM GOAL TUNING =====");
            telemetry.addData("Bottom X Shift", "%.1f", autoAlign.getBottomXShift());
            telemetry.addData("Bottom Y Shift", "%.1f", autoAlign.getBottomYShift());

            telemetry.addLine("===== ROBOT POSITION =====");
            telemetry.addData("Robot X", "%.2f", autoAlign.getRobotX());
            telemetry.addData("Robot Y", "%.2f", autoAlign.getRobotY());
            telemetry.addData("Heading", "%.2f", autoAlign.getRobotHeading());

            telemetry.addLine("===== RAW PODS (debug) =====");
            telemetry.addData("Encoder X (forward pod)", autoAlign.getEncoderX());
            telemetry.addData("Encoder Y (strafe pod)", autoAlign.getEncoderY());

            telemetry.addLine("===== TARGET =====");
            telemetry.addData("Target", autoAlign.getTargetName());
            telemetry.addData("Target X", "%.2f", autoAlign.getTargetX());
            telemetry.addData("Target Y", "%.2f", autoAlign.getTargetY());

            telemetry.addLine("===== TURRET =====");
            telemetry.addData("Field Angle", "%.2f", autoAlign.getFieldAngle());
            telemetry.addData("Turret Angle", "%.2f", autoAlign.getTurretAngle());
            telemetry.addData("Servo Requested", "%.3f", autoAlign.getRequestedServoPosition());
            telemetry.addData("Servo Actual", "%.3f", autoAlign.getActualServoPosition());
            telemetry.addData("Servo Clamped", autoAlign.isServoClamped());
            telemetry.addData("Turret Range", "%.1f degrees", autoAlign.getTurretRange());

            telemetry.addLine();
            telemetry.addLine("RB = Start/Stop Tracking");
            telemetry.addLine("A = Toggle Alliance, X = Reset Position");
            telemetry.addLine("Y = Center Turret (and stop)");
            telemetry.addLine("D-pad = Tune bottom goal (hold LB = big steps)");
            telemetry.addLine("B = Reset tuning to 0");

            telemetry.update();
        }
    }
}