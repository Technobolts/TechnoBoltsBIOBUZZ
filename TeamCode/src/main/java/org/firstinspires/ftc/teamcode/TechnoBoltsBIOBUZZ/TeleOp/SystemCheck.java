package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.TeleOp;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems.DFAutoAlign;

/*
 * SYSTEM CHECK
 *
 * Tests the turret, the odometry and the Limelight separately.
 * Each part says FOUND or NOT FOUND, so you can see which one is broken.
 *
 * Gamepad 1:
 *   A = turret to center
 *   B = turret a little one way
 *   X = turret a little the other way
 *   D-pad up / down = Limelight pipeline
 */
@TeleOp(name = "System Check", group = "TechnoBolts")
public class SystemCheck extends LinearOpMode {

    @Override
    public void runOpMode() {

        // ---------- TURRET ----------

        Servo turret = null;
        String turretStatus;

        try {
            turret = hardwareMap.get(Servo.class, "turret");
            turretStatus = "FOUND";
        } catch (Exception e) {
            turretStatus = "NOT FOUND - check the name 'turret' in Configure Robot";
        }

        // ---------- ODOMETRY ----------

        DFAutoAlign odometry = new DFAutoAlign();
        boolean odometryOk = false;
        String odometryStatus;

        Pose2D startPose = new Pose2D(
                DistanceUnit.INCH,
                DFAutoAlign.START_X,
                DFAutoAlign.START_Y,
                AngleUnit.DEGREES,
                DFAutoAlign.START_HEADING
        );

        try {
            odometry.initPinpoint(hardwareMap, startPose);
            odometryOk = true;
            odometryStatus = "FOUND";
        } catch (Exception e) {
            odometryStatus = "NOT FOUND - check the name 'pinpoint' in Configure Robot";
        }

        // ---------- LIMELIGHT ----------

        Limelight3A limelight = null;
        String limelightStatus;
        int pipeline = 0;

        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.pipelineSwitch(pipeline);
            limelight.setPollRateHz(100);
            limelight.start();
            limelightStatus = "FOUND";
        } catch (Exception e) {
            limelightStatus = "NOT FOUND - check the name 'limelight' in Configure Robot";
        }

        telemetry.addData("Turret", turretStatus);
        telemetry.addData("Odometry (pinpoint)", odometryStatus);
        telemetry.addData("Limelight", limelightStatus);
        telemetry.addLine("Press play to start the check");
        telemetry.update();

        waitForStart();

        if (odometryOk) {
            odometry.resetPosition(startPose);
        }

        double turretPosition = DFAutoAlign.CENTER_POSITION;
        long loops = 0;

        boolean lastUp = false;
        boolean lastDown = false;

        while (opModeIsActive()) {

            loops++;

            telemetry.addData("Program running (loop count)", loops);

            // ----- Turret -----
            telemetry.addLine("===== TURRET =====");
            telemetry.addData("Turret", turretStatus);

            if (turret != null) {

                if (gamepad1.a) {
                    turretPosition = DFAutoAlign.CENTER_POSITION;
                } else if (gamepad1.b) {
                    turretPosition = DFAutoAlign.CENTER_POSITION + 0.07;
                } else if (gamepad1.x) {
                    turretPosition = DFAutoAlign.CENTER_POSITION - 0.07;
                }

                turret.setPosition(turretPosition);

                telemetry.addData("Servo told to go to", "%.3f", turretPosition);
                telemetry.addLine("Hold A, B or X. Does the turret physically move?");
            }

            // ----- Odometry -----
            telemetry.addLine("===== ODOMETRY =====");
            telemetry.addData("Odometry", odometryStatus);

            if (odometryOk) {

                odometry.updateRobotPosition();

                telemetry.addData("Robot X / Y", "%.1f / %.1f",
                        odometry.getRobotX(), odometry.getRobotY());
                telemetry.addData("Heading", "%.1f", odometry.getRobotHeading());
                telemetry.addData("Pod counts X / Y", "%d / %d",
                        odometry.getEncoderX(), odometry.getEncoderY());
                telemetry.addLine("Push the robot. Do these numbers change?");
            }

            // ----- Limelight -----
            telemetry.addLine("===== LIMELIGHT =====");
            telemetry.addData("Limelight", limelightStatus);

            if (limelight != null) {

                if (gamepad1.dpad_up && !lastUp) {
                    pipeline = Math.min(pipeline + 1, 3);
                    limelight.pipelineSwitch(pipeline);
                }
                lastUp = gamepad1.dpad_up;

                if (gamepad1.dpad_down && !lastDown) {
                    pipeline = Math.max(pipeline - 1, 0);
                    limelight.pipelineSwitch(pipeline);
                }
                lastDown = gamepad1.dpad_down;

                telemetry.addData("Connected", limelight.isConnected());
                telemetry.addData("Running", limelight.isRunning());

                LLStatus status = limelight.getStatus();

                telemetry.addData("Camera FPS", "%d", (int) status.getFps());
                telemetry.addData("Pipeline I asked for", pipeline);
                telemetry.addData("Pipeline it is running", status.getPipelineIndex());

                LLResult result = limelight.getLatestResult();

                if (result == null) {
                    telemetry.addLine("NO RESULT AT ALL");
                } else {

                    telemetry.addData("Result valid", result.isValid());

                    for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                        telemetry.addData("Sees tag ID", tag.getFiducialId());
                    }

                    Pose3D pose = result.getBotpose();

                    if (pose != null) {

                        Position p = pose.getPosition().toUnit(DistanceUnit.INCH);

                        telemetry.addData("Raw X / Y (in)", "%.1f / %.1f", p.x, p.y);
                    }
                }

                telemetry.addLine("D-pad up / down changes the pipeline");
            }

            telemetry.update();
        }

        if (limelight != null) {
            limelight.stop();
        }
    }
}