package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems.DFAutoAlign;
import org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems.ShooterRegression;

import java.util.ArrayList;
import java.util.List;

/*
 * SHOOTER TUNER
 *
 * Drive to a spot, adjust the shooter speed until the ball goes in,
 * then press X to record that distance and speed.
 * After 3 or more different distances, the screen shows the equation
 * to paste into ShooterRegression.java.
 *
 * Gamepad 1: drive (and A in INIT = switch alliance)
 * Gamepad 2:
 *   B            = shooter on / off
 *   D-pad up/down    = speed +10 / -10
 *   D-pad right/left = speed +50 / -50
 *   X            = record this distance + speed
 *   Y            = delete the last recorded point
 *   Right bumper = intake (hold)
 *   A            = open gate (hold)
 */
@TeleOp(name = "Shooter Tuner", group = "TechnoBolts")
public class ShooterTuner extends OpMode {

    private final MecanumDrivetrain drivetrain = new MecanumDrivetrain();
    private final DFAutoAlign autoAlign = new DFAutoAlign();

    private DcMotor intake;
    private DcMotorEx shooter;
    private Servo gate;

    // Shooter PIDF
    private static final double SHOOTER_P = 116;
    private static final double SHOOTER_F = 16;

    // Gate servo positions
    private static final double GATE_CLOSED = 0.6;
    private static final double GATE_OPEN = 0.45;

    // Speed adjustment steps
    private static final double SMALL_STEP = 10;
    private static final double BIG_STEP = 50;

    private static final Pose2D STARTING_POSE = new Pose2D(
            DistanceUnit.INCH,
            DFAutoAlign.START_X,
            DFAutoAlign.START_Y,
            AngleUnit.DEGREES,
            DFAutoAlign.START_HEADING
    );

    // Recorded points: {distance, velocity}
    private final List<double[]> points = new ArrayList<>();

    private boolean isBlue = true;
    private boolean shooterOn = false;
    private double velocity = 800;

    // Previous button states
    private boolean lastAlliance = false;
    private boolean lastShooterButton = false;
    private boolean lastUp = false;
    private boolean lastDown = false;
    private boolean lastRight = false;
    private boolean lastLeft = false;
    private boolean lastRecord = false;
    private boolean lastUndo = false;

    @Override
    public void init() {

        drivetrain.init(hardwareMap);

        intake = hardwareMap.get(DcMotor.class, "intake");

        shooter = hardwareMap.get(DcMotorEx.class, "turretShooter");
        shooter.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(SHOOTER_P, 0, 0, SHOOTER_F)
        );
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        gate = hardwareMap.get(Servo.class, "gate");
        gate.setPosition(GATE_CLOSED);

        autoAlign.initTurret(hardwareMap);
        autoAlign.initPinpoint(hardwareMap, STARTING_POSE);

        telemetry.addLine("Init Complete");
        telemetry.update();
    }

    @Override
    public void init_loop() {

        boolean alliance = gamepad1.a;

        if (alliance && !lastAlliance) {
            isBlue = !isBlue;
        }

        lastAlliance = alliance;

        telemetry.addData("ALLIANCE", isBlue ? "BLUE" : "RED");
        telemetry.addLine("Gamepad 1: press A to switch alliance");
        telemetry.update();
    }

    @Override
    public void start() {
        autoAlign.resetPosition(STARTING_POSE);
    }

    @Override
    public void loop() {

        // Drive + turret tracking
        drivetrain.drive(
                -gamepad1.left_stick_x,
                gamepad1.left_stick_y,
                -gamepad1.right_stick_x
        );

        autoAlign.autoAlign(isBlue);

        // Intake + gate
        intake.setPower(gamepad2.right_bumper ? -1 : 0);
        gate.setPosition(gamepad2.a ? GATE_OPEN : GATE_CLOSED);

        // Shooter speed controls
        updateShooter();

        // Recording points
        updateRecording();

        // Screen
        updateTelemetry();
    }

    @Override
    public void stop() {
        intake.setPower(0);
        shooter.setVelocity(0);
    }

    // ---------- SHOOTER ----------

    private void updateShooter() {

        boolean shooterButton = gamepad2.b;

        if (shooterButton && !lastShooterButton) {
            shooterOn = !shooterOn;
        }

        lastShooterButton = shooterButton;

        if (gamepad2.dpad_up && !lastUp) {
            velocity += SMALL_STEP;
        }
        lastUp = gamepad2.dpad_up;

        if (gamepad2.dpad_down && !lastDown) {
            velocity -= SMALL_STEP;
        }
        lastDown = gamepad2.dpad_down;

        if (gamepad2.dpad_right && !lastRight) {
            velocity += BIG_STEP;
        }
        lastRight = gamepad2.dpad_right;

        if (gamepad2.dpad_left && !lastLeft) {
            velocity -= BIG_STEP;
        }
        lastLeft = gamepad2.dpad_left;

        velocity = Math.max(0, velocity);

        shooter.setVelocity(shooterOn ? velocity : 0);
    }

    // ---------- RECORDING ----------

    private void updateRecording() {

        boolean record = gamepad2.x;

        if (record && !lastRecord) {
            points.add(new double[]{autoAlign.getTargetDistance(), velocity});
        }

        lastRecord = record;

        boolean undo = gamepad2.y;

        if (undo && !lastUndo && !points.isEmpty()) {
            points.remove(points.size() - 1);
        }

        lastUndo = undo;
    }

    // ---------- TELEMETRY ----------

    private void updateTelemetry() {

        double distance = autoAlign.getTargetDistance();

        telemetry.addData("Shooter", shooterOn ? "ON" : "OFF");
        telemetry.addData("Distance To Goal", "%.1f in", distance);
        telemetry.addData("Shooter Speed (set)", "%.0f", velocity);
        telemetry.addData("Shooter Speed (actual)", "%.0f", shooter.getVelocity());
        telemetry.addData("Equation Says", "%.0f",
                ShooterRegression.getVelocity(distance));
        telemetry.addData("Turret Target", autoAlign.getTargetName());
        telemetry.addLine("--------------------------------");

        telemetry.addData("Points Recorded", points.size());

        int start = Math.max(0, points.size() - 5);

        for (int i = start; i < points.size(); i++) {
            telemetry.addData("Point " + (i + 1), "%.1f in -> %.0f",
                    points.get(i)[0], points.get(i)[1]);
        }

        if (points.size() >= 2) {

            double[] fit = fit();

            telemetry.addLine("--------------------------------");
            telemetry.addLine("PASTE INTO ShooterRegression.java:");
            telemetry.addData("A", "%.8f", fit[0]);
            telemetry.addData("B", "%.6f", fit[1]);
            telemetry.addData("C", "%.4f", fit[2]);
            telemetry.addData("MIN_DISTANCE", "%.1f", minDistance());
            telemetry.addData("MAX_DISTANCE", "%.1f", maxDistance());

            if (points.size() < 6) {
                telemetry.addLine("Tip: record 6 or more different distances for best results");
            }
        }

        telemetry.update();
    }

    // ---------- REGRESSION MATH ----------

    // Finds A, B, C for: velocity = A*d^2 + B*d + C
    private double[] fit() {

        int n = points.size();

        double sd = 0, sd2 = 0, sd3 = 0, sd4 = 0;
        double sv = 0, sdv = 0, sd2v = 0;

        for (double[] p : points) {

            double d = p[0];
            double v = p[1];

            sd += d;
            sd2 += d * d;
            sd3 += d * d * d;
            sd4 += d * d * d * d;
            sv += v;
            sdv += d * v;
            sd2v += d * d * v;
        }

        // 3 or more points: curved (quadratic) fit
        if (n >= 3) {

            double[][] m = {
                    {sd4, sd3, sd2, sd2v},
                    {sd3, sd2, sd, sdv},
                    {sd2, sd, n, sv}
            };

            double[] solution = solve(m, sd4);

            if (solution != null) {
                return solution;
            }
        }

        // 2 points (or points at the same distance): straight line fit
        double denominator = n * sd2 - sd * sd;

        if (Math.abs(denominator) > 1e-9) {

            double b = (n * sdv - sd * sv) / denominator;
            double c = (sv - b * sd) / n;

            return new double[]{0, b, c};
        }

        // All points at the same distance: just the average
        return new double[]{0, 0, sv / n};
    }

    // Solves a 3x4 system. Returns null if it can't be solved.
    private double[] solve(double[][] m, double scale) {

        for (int col = 0; col < 3; col++) {

            int pivot = col;

            for (int row = col + 1; row < 3; row++) {
                if (Math.abs(m[row][col]) > Math.abs(m[pivot][col])) {
                    pivot = row;
                }
            }

            if (Math.abs(m[pivot][col]) < 1e-9 * scale) {
                return null;
            }

            double[] temp = m[col];
            m[col] = m[pivot];
            m[pivot] = temp;

            for (int row = col + 1; row < 3; row++) {

                double factor = m[row][col] / m[col][col];

                for (int k = col; k < 4; k++) {
                    m[row][k] -= factor * m[col][k];
                }
            }
        }

        double[] result = new double[3];

        for (int row = 2; row >= 0; row--) {

            double sum = m[row][3];

            for (int k = row + 1; k < 3; k++) {
                sum -= m[row][k] * result[k];
            }

            result[row] = sum / m[row][row];
        }

        return result;
    }

    private double minDistance() {

        double min = Double.MAX_VALUE;

        for (double[] p : points) {
            min = Math.min(min, p[0]);
        }

        return min;
    }

    private double maxDistance() {

        double max = 0;

        for (double[] p : points) {
            max = Math.max(max, p[0]);
        }

        return max;
    }
}