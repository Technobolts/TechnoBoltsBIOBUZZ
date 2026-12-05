
package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems.DFAutoAlign;
import org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems.LimelightRelocalizer;
import org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems.MecanumDrivetrain;

import java.util.ArrayList;
import java.util.List;

@TeleOp(name = "Limelight Tuner", group = "TechnoBolts")
public class LimelightTuner extends OpMode {

    private static final int FRAMES_PER_SAMPLE = 15;

    private static final Pose2D STARTING_POSE =
            new Pose2D(
                    DistanceUnit.INCH,
                    DFAutoAlign.START_X,
                    DFAutoAlign.START_Y,
                    AngleUnit.DEGREES,
                    DFAutoAlign.START_HEADING
            );

    private final MecanumDrivetrain drivetrain = new MecanumDrivetrain();
    private final DFAutoAlign autoAlign = new DFAutoAlign();
    private final LimelightRelocalizer limelight = new LimelightRelocalizer();

    private static class Sample {
        double cameraX;
        double cameraY;
        double robotX;
        double robotY;
        double headingDegrees;
        double turretDegrees;
    }

    private final List<Sample> samples = new ArrayList<>();

    private boolean sampling = false;
    private int framesCollected = 0;

    private double sumCameraX;
    private double sumCameraY;
    private double sumRobotX;
    private double sumRobotY;
    private double sumHeadingCos;
    private double sumHeadingSin;
    private double sumTurretDegrees;

    private boolean lastA;
    private boolean lastB;
    private boolean lastX;
    private boolean lastY;

    @Override
    public void init() {
        drivetrain.init(hardwareMap);

        autoAlign.initTurret(hardwareMap);
        autoAlign.initPinpoint(hardwareMap, STARTING_POSE);

        limelight.init(hardwareMap);

        telemetry.addLine("Limelight Tuner ready.");
        telemetry.addLine("Camera geometry is configured for the turret.");
        telemetry.addLine("Place robot at starting pose, then press PLAY.");
        telemetry.update();
    }

    @Override
    public void start() {
        autoAlign.resetPosition(STARTING_POSE);
    }

    @Override
    public void loop() {

        drivetrain.drive(
                -gamepad1.left_stick_x,
                gamepad1.left_stick_y,
                -gamepad1.right_stick_x
        );

        autoAlign.updateRobotPosition();

        // Aim turret at the blue goal.
        // This makes the camera angle change as the robot moves/turns.
        autoAlign.autoAlign(true);

        double robotHeading = autoAlign.getRobotHeading();
        double turretAngle = autoAlign.getTurretAngle();

        // IMPORTANT: pass the actual commanded turret angle.
        limelight.update(robotHeading, turretAngle);

        if (gamepad1.a && !lastA && !sampling) {
            startSampling();
        }

        if (gamepad1.b && !lastB && !samples.isEmpty()) {
            samples.remove(samples.size() - 1);
        }

        if (gamepad1.x && !lastX) {
            samples.clear();
            sampling = false;
            framesCollected = 0;
        }

        if (gamepad1.y && !lastY) {
            autoAlign.resetPosition(STARTING_POSE);
        }

        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastY = gamepad1.y;

        if (sampling && limelight.hasFix() && limelight.isNewFrame()) {

            sumCameraX += limelight.getCameraFieldX();
            sumCameraY += limelight.getCameraFieldY();

            sumRobotX += autoAlign.getRobotX();
            sumRobotY += autoAlign.getRobotY();

            double h = Math.toRadians(robotHeading);

            sumHeadingCos += Math.cos(h);
            sumHeadingSin += Math.sin(h);

            sumTurretDegrees += turretAngle;

            framesCollected++;

            if (framesCollected >= FRAMES_PER_SAMPLE) {
                finishSampling();
            }
        }

        showTelemetry();
    }

    @Override
    public void stop() {
        limelight.stop();
    }

    private void startSampling() {

        sampling = true;
        framesCollected = 0;

        sumCameraX = 0.0;
        sumCameraY = 0.0;
        sumRobotX = 0.0;
        sumRobotY = 0.0;
        sumHeadingCos = 0.0;
        sumHeadingSin = 0.0;
        sumTurretDegrees = 0.0;
    }

    private void finishSampling() {

        if (framesCollected <= 0) {
            sampling = false;
            return;
        }

        Sample sample = new Sample();

        sample.cameraX = sumCameraX / framesCollected;
        sample.cameraY = sumCameraY / framesCollected;

        sample.robotX = sumRobotX / framesCollected;
        sample.robotY = sumRobotY / framesCollected;

        sample.headingDegrees = Math.toDegrees(
                Math.atan2(sumHeadingSin, sumHeadingCos)
        );

        sample.turretDegrees = sumTurretDegrees / framesCollected;

        samples.add(sample);

        sampling = false;
    }

    /**
     * Camera position relative to robot center.
     *
     * Turret axis:
     *   -4 inches forward
     *    0 inches left
     *
     * Camera from turret axis:
     *   +5 inches forward
     *    0 inches left
     *
     * Rotate camera around turret axis, then rotate the result
     * into field coordinates using robot heading.
     */
    private double[] expectedCameraOffsetOnField(
            double headingDegrees,
            double turretDegrees
    ) {

        double turretRadians = Math.toRadians(turretDegrees);
        double headingRadians = Math.toRadians(headingDegrees);

        double cameraForwardFromRobot =
                -4.0 + 5.0 * Math.cos(turretRadians);

        double cameraLeftFromRobot =
                5.0 * Math.sin(turretRadians);

        double fieldX =
                cameraForwardFromRobot * Math.cos(headingRadians)
                        - cameraLeftFromRobot * Math.sin(headingRadians);

        double fieldY =
                cameraForwardFromRobot * Math.sin(headingRadians)
                        + cameraLeftFromRobot * Math.cos(headingRadians);

        return new double[]{fieldX, fieldY};
    }

    /**
     * Remaining map shift:
     *
     * camera field position
     * - robot odometry position
     * - expected camera offset
     */
    private double[] calculateMapShift() {

        if (samples.isEmpty()) {
            return null;
        }

        double shiftX = 0.0;
        double shiftY = 0.0;

        for (Sample sample : samples) {

            double[] expectedOffset = expectedCameraOffsetOnField(
                    sample.headingDegrees,
                    sample.turretDegrees
            );

            shiftX += sample.cameraX
                    - sample.robotX
                    - expectedOffset[0];

            shiftY += sample.cameraY
                    - sample.robotY
                    - expectedOffset[1];
        }

        return new double[]{
                shiftX / samples.size(),
                shiftY / samples.size()
        };
    }

    private double calculateRms(double shiftX, double shiftY) {

        if (samples.isEmpty()) {
            return 0.0;
        }

        double squaredError = 0.0;

        for (Sample sample : samples) {

            double[] expectedOffset = expectedCameraOffsetOnField(
                    sample.headingDegrees,
                    sample.turretDegrees
            );

            double predictedX = expectedOffset[0] + shiftX;
            double predictedY = expectedOffset[1] + shiftY;

            double actualX = sample.cameraX - sample.robotX;
            double actualY = sample.cameraY - sample.robotY;

            double errorX = actualX - predictedX;
            double errorY = actualY - predictedY;

            squaredError += errorX * errorX + errorY * errorY;
        }

        return Math.sqrt(squaredError / samples.size());
    }

    private double headingSpread() {

        double widest = 0.0;

        for (Sample a : samples) {
            for (Sample b : samples) {

                double difference =
                        Math.abs(a.headingDegrees - b.headingDegrees) % 360.0;

                if (difference > 180.0) {
                    difference = 360.0 - difference;
                }

                widest = Math.max(widest, difference);
            }
        }

        return widest;
    }

    private double turretSpread() {

        double min = Double.MAX_VALUE;
        double max = -Double.MAX_VALUE;

        for (Sample sample : samples) {
            min = Math.min(min, sample.turretDegrees);
            max = Math.max(max, sample.turretDegrees);
        }

        return samples.isEmpty() ? 0.0 : max - min;
    }

    private void showTelemetry() {

        telemetry.addLine("===== LIMELIGHT TUNER =====");

        telemetry.addData(
                "Robot X / Y / heading",
                "%.1f / %.1f / %.1f",
                autoAlign.getRobotX(),
                autoAlign.getRobotY(),
                autoAlign.getRobotHeading()
        );

        telemetry.addData(
                "Turret angle",
                "%.1f deg",
                autoAlign.getTurretAngle()
        );

        telemetry.addData("Limelight", limelight.getStatus());

        telemetry.addData(
                "Tags seen / used",
                "%d / %d (%s)",
                limelight.getDetectedTagCount(),
                limelight.getTagCount(),
                limelight.getDetectedTagIds()
        );

        telemetry.addData(
                "Samples",
                sampling
                        ? samples.size() + " saved; recording "
                          + framesCollected + "/" + FRAMES_PER_SAMPLE
                        : samples.size() + " saved; A = record"
        );

        telemetry.addLine("===== CAMERA GEOMETRY =====");
        telemetry.addLine("Turret axis: -4.0 forward, 0.0 left");
        telemetry.addLine("Camera:      +5.0 forward, 0.0 left");
        telemetry.addLine("Centered camera position: +1.0 forward");

        telemetry.addLine("===== MAP SHIFT RESULT =====");

        if (samples.isEmpty()) {

            telemetry.addLine("Record at least 1 sample.");

        } else {

            double[] shift = calculateMapShift();

            telemetry.addData(
                    "MAP_SHIFT_X_IN",
                    "%.3f",
                    shift[0]
            );

            telemetry.addData(
                    "MAP_SHIFT_Y_IN",
                    "%.3f",
                    shift[1]
            );

            telemetry.addData(
                    "RMS error",
                    "%.3f in",
                    calculateRms(shift[0], shift[1])
            );

            telemetry.addData(
                    "Robot heading spread",
                    "%.1f deg",
                    headingSpread()
            );

            telemetry.addData(
                    "Turret angle spread",
                    "%.1f deg",
                    turretSpread()
            );

            telemetry.addLine("Copy MAP_SHIFT_X_IN and MAP_SHIFT_Y_IN");
            telemetry.addLine("into LimelightRelocalizer.");
        }

        telemetry.addLine("A=record  B=undo  X=clear  Y=reset pose");

        telemetry.update();
    }
}
