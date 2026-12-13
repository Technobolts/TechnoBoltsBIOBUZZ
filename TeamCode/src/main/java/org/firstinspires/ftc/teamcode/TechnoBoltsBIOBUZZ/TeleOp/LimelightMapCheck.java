package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.TeleOp;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;

/*
 * Field-map checker. Uses ONLY the Limelight (pipeline 4).
 *
 * Park the robot at a spot you measured, aim at one goal, then read:
 *   - "Limelight pose (Pedro in)"  -> compare with where the robot REALLY is
 *   - one line per tag             -> the distance the Limelight thinks each tag is
 *                                     and the robot position that tag alone gives
 *
 * Tag-size check:
 *   Measure with a tape from the camera lens to the CENTER of one tag.
 *   Use D-pad up/down (+/- 1 in) or D-pad right/left (+/- 10 in) to enter that number.
 *   "Size error factor" = measured / reported distance.
 *     about 1.00 -> tag size is right
 *     about 2.00 -> pipeline tag size is 165.1 mm, should be 82.55
 *     about 1.23 -> pipeline tag size is 101.6 mm, should be 82.55
 *
 * The map is in Pedro axes with the field center as the origin, so
 * Pedro inches = Limelight inches + 72.
 */
@TeleOp(name = "Limelight Map Check", group = "TechnoBolts")
public class LimelightMapCheck extends LinearOpMode {

    private static final int ALL_TAGS_PIPELINE = 4;
    private static final double METERS_TO_INCHES = 39.3701;
    private static final double FIELD_CENTER_INCHES = 72.0;

    @Override
    public void runOpMode() {

        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");

        limelight.pipelineSwitch(ALL_TAGS_PIPELINE);
        limelight.setPollRateHz(100);
        limelight.start();

        telemetry.addLine("Limelight map check. Press play.");
        telemetry.update();

        double measuredDistance = 36.0;

        boolean lastUp = false;
        boolean lastDown = false;
        boolean lastRight = false;
        boolean lastLeft = false;

        waitForStart();

        while (opModeIsActive()) {

            // Enter the tape-measure distance
            if (gamepad1.dpad_up && !lastUp) measuredDistance += 1;
            if (gamepad1.dpad_down && !lastDown) measuredDistance -= 1;
            if (gamepad1.dpad_right && !lastRight) measuredDistance += 10;
            if (gamepad1.dpad_left && !lastLeft) measuredDistance -= 10;

            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            lastRight = gamepad1.dpad_right;
            lastLeft = gamepad1.dpad_left;

            measuredDistance = Math.max(1.0, measuredDistance);

            LLResult result = limelight.getLatestResult();

            telemetry.addLine("===== LIMELIGHT =====");

            if (result == null) {
                telemetry.addLine("No result yet");
                telemetry.update();
                continue;
            }

            telemetry.addData(
                    "Pipeline (running / wanted)",
                    "%d / %d",
                    result.getPipelineIndex(),
                    ALL_TAGS_PIPELINE
            );

            if (!result.isValid()) {
                telemetry.addLine("No AprilTag in view");
                telemetry.update();
                continue;
            }

            // ----- combined pose from every tag -----
            Pose3D bot = result.getBotpose();

            if (bot != null) {

                Position p = bot.getPosition().toUnit(DistanceUnit.INCH);

                telemetry.addData(
                        "Limelight pose (Pedro in)",
                        "x %.1f   y %.1f   heading %.0f deg",
                        p.x + FIELD_CENTER_INCHES,
                        p.y + FIELD_CENTER_INCHES,
                        bot.getOrientation().getYaw(AngleUnit.DEGREES)
                );

                telemetry.addData(
                        "Raw (center origin, in)",
                        "x %.1f   y %.1f   z %.1f",
                        p.x,
                        p.y,
                        p.z
                );
            }

            telemetry.addData(
                    "Tags used / avg distance",
                    "%d / %.0f in",
                    result.getBotposeTagCount(),
                    result.getBotposeAvgDist() * METERS_TO_INCHES
            );

            // ----- one line per tag -----
            telemetry.addLine("===== EACH TAG =====");

            List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();

            double firstReported = -1.0;

            for (LLResultTypes.FiducialResult tag : tags) {

                Pose3D camPose = tag.getTargetPoseCameraSpace();

                double reported = -1.0;

                if (camPose != null) {

                    Position c = camPose.getPosition().toUnit(DistanceUnit.INCH);

                    reported = Math.sqrt(c.x * c.x + c.y * c.y + c.z * c.z);
                }

                if (firstReported < 0 && reported > 0) {
                    firstReported = reported;
                }

                Pose3D own = tag.getRobotPoseFieldSpace();

                if (own != null) {

                    Position o = own.getPosition().toUnit(DistanceUnit.INCH);

                    telemetry.addData(
                            "Tag " + tag.getFiducialId(),
                            "dist %.1f in | this tag alone says x %.1f  y %.1f",
                            reported,
                            o.x + FIELD_CENTER_INCHES,
                            o.y + FIELD_CENTER_INCHES
                    );


                } else {

                    telemetry.addData(
                            "Tag " + tag.getFiducialId(),
                            "dist %.1f in",
                            reported
                    );
                }
            }

            // ----- tag size check -----
            telemetry.addLine("===== TAG SIZE CHECK =====");

            telemetry.addData(
                    "Measured distance (D-pad)",
                    "%.0f in   (up/down 1, left/right 10)",
                    measuredDistance
            );

            if (firstReported > 0) {

                telemetry.addData(
                        "Size error factor",
                        "%.2f   (1.00 = tag size correct)",
                        measuredDistance / firstReported
                );

            } else {

                telemetry.addLine("Size error factor: no tag distance yet");
            }

            telemetry.update();
        }

        limelight.stop();
    }
}