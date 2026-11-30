package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.TeleOp;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

/*
 * Tests ONLY the Limelight. Nothing else on the robot is used.
 *
 * D-pad up   = next pipeline (0 to 3)
 * D-pad down = previous pipeline
 */
@TeleOp(name = "Limelight Test", group = "TechnoBolts")
public class LimelightTest extends LinearOpMode {

    @Override
    public void runOpMode() {

        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");

        int pipeline = 0;

        limelight.pipelineSwitch(pipeline);
        limelight.setPollRateHz(100);
        limelight.start();

        telemetry.addLine("Limelight found. Press play.");
        telemetry.update();

        boolean lastUp = false;
        boolean lastDown = false;

        waitForStart();

        while (opModeIsActive()) {

            // D-pad switches pipelines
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

            // Connection
            telemetry.addLine("===== CONNECTION =====");
            telemetry.addData("Connected", limelight.isConnected());
            telemetry.addData("Running", limelight.isRunning());

            LLStatus status = limelight.getStatus();

            telemetry.addData("Camera FPS", "%d", (int) status.getFps());
            telemetry.addData("Temp", "%.1f C", status.getTemp());
            telemetry.addData("Pipeline I asked for", pipeline);
            telemetry.addData("Pipeline it is running", status.getPipelineIndex());

            // Reading
            telemetry.addLine("===== WHAT IT SEES =====");

            LLResult result = limelight.getLatestResult();

            if (result == null) {
                telemetry.addLine("NO RESULT AT ALL (nothing coming from the Limelight)");
            } else {

                telemetry.addData("Result valid", result.isValid());
                telemetry.addData("Age (ms)", result.getStaleness());

                for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                    telemetry.addData("Sees tag ID", tag.getFiducialId());
                }

                Pose3D pose = result.getBotpose();

                if (pose != null) {

                    Position p = pose.getPosition().toUnit(DistanceUnit.INCH);

                    telemetry.addData("Raw X / Y (in)", "%.1f / %.1f", p.x, p.y);
                }
            }

            telemetry.update();
        }

        limelight.stop();
    }
}