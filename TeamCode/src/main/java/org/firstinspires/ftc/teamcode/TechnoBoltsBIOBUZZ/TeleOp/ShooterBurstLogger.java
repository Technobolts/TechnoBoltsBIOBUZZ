package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.TeleOp;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/*
 * SHOOTER BURST LOGGER   (measurement only - it changes nothing about your robot code)
 *
 * Shows what the flywheel does while you shoot 4 balls in about a second:
 * how far the speed drops on each ball, how fast it comes back, and whether the
 * motor is already giving everything it has (motor current stays high and flat).
 *
 * HOW TO USE  (Gamepad 1, same buttons as your match controls)
 *   B                  shooter on / off
 *   D-pad up / down    target speed +10 / -10      (ticks per second)
 *   D-pad right / left target speed +50 / -50
 *   Right bumper       intake on / off
 *   A (hold)           open gate  <- this starts the recording
 *
 *  1. Press B, set the target to the speed you really shoot at, wait for it to settle.
 *  2. Turn the intake on, load 4 balls, then hold A for about a second like in a
 *     match and let go. The recording starts when the gate opens and ends one
 *     second after it closes.
 *  3. The results appear on the Driver Station screen and a CSV is saved
 *     (/sdcard/FIRST/settings/shooter_burst_N.csv).
 *  4. Repeat 3-5 times. Do a close shot and a far shot, and if you can, one more
 *     later with a half-used battery.
 *
 * TIMED FEED TEST (to space the balls out instead of holding A)
 *   Gamepad 1  X          run 4 gate pulses automatically (shooter must be on)
 *   Gamepad 2  D-pad up/down     gap between pulses  +20 / -20 ms
 *   Gamepad 2  D-pad right/left  how long the gate stays open per pulse  +10 / -10 ms
 *   The gate opens for "open" ms, closes for "gap" ms, 4 times. Keep the intake on
 *   with 4 balls loaded. Watch the results: you want 4 separate dips, each smaller.
 *
 * Keep everyone clear of the shooter while it spins.
 */
@TeleOp(name = "Shooter Burst Logger", group = "TechnoBolts")
public class ShooterBurstLogger extends OpMode {

    // Same settings as RobotTeleOp so the test matches real shooting
    private static final double SHOOTER_P = 200;
    private static final double SHOOTER_F = 17;
    private static final double GATE_CLOSED = 0.6;
    private static final double GATE_OPEN = 0.45;
    private static final double INTAKE_POWER = -0.7;

    private static final double PRE_SECONDS = 0.30;           // kept from before the gate opens
    private static final double AFTER_CLOSE_SECONDS = 1.0;    // recorded after the gate closes
    private static final double MAX_BURST_SECONDS = 4.0;

    // A speed fall of at least this many percent of the target counts as one ball
    private static final double DIP_PERCENT = 2.5;

    // timed feed test
    private static final int AUTO_BALLS = 4;
    private static final double OPEN_STEP_MS = 10;
    private static final double GAP_STEP_MS = 20;

    private static final double SMALL_STEP = 10;
    private static final double BIG_STEP = 50;

    private DcMotorEx shooter;
    private DcMotor intake;
    private Servo gate;
    private VoltageSensor battery;

    private double target = 1300;
    private boolean shooterOn = false;
    private boolean intakeOn = false;

    private boolean lastB, lastUp, lastDown, lastRight, lastLeft, lastBumper, lastGate;
    private boolean lastX, lastG2Up, lastG2Down, lastG2Right, lastG2Left;

    // timed feed settings (change live with gamepad 2 D-pad)
    private double openMs = 120.0;
    private double gapMs = 180.0;
    private boolean autoActive = false;
    private double autoStart = 0.0;
    private String burstFeed = "hold A";

    // each row: {absolute time s, velocity, current A, battery V, gate open (1/0)}
    private final List<double[]> buffer = new ArrayList<>();

    private boolean recording = false;
    private double gateOpenTime = 0.0;
    private double gateCloseTime = -1.0;
    private double burstTarget = 0.0;

    private double lastVoltage = 12.0;
    private double lastVoltageTime = -1.0;

    private int burstCount = 0;
    private List<String> summary = new ArrayList<>();
    private String savedFile = "";

    @Override
    public void init() {

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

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

        battery = hardwareMap.voltageSensor.iterator().next();

        telemetry.addLine("Shooter Burst Logger ready.");
        telemetry.addLine("B = shooter, D-pad = speed, bumper = intake, hold A = gate");
        telemetry.update();
    }

    @Override
    public void loop() {

        double now = getRuntime();

        // ----- controls -----
        if (gamepad1.b && !lastB) shooterOn = !shooterOn;
        if (gamepad1.dpad_up && !lastUp) target += SMALL_STEP;
        if (gamepad1.dpad_down && !lastDown) target -= SMALL_STEP;
        if (gamepad1.dpad_right && !lastRight) target += BIG_STEP;
        if (gamepad1.dpad_left && !lastLeft) target -= BIG_STEP;
        if (gamepad1.right_bumper && !lastBumper) intakeOn = !intakeOn;

        target = Math.max(0.0, target);

        // timed feed settings
        if (gamepad2.dpad_up && !lastG2Up) gapMs += GAP_STEP_MS;
        if (gamepad2.dpad_down && !lastG2Down) gapMs -= GAP_STEP_MS;
        if (gamepad2.dpad_right && !lastG2Right) openMs += OPEN_STEP_MS;
        if (gamepad2.dpad_left && !lastG2Left) openMs -= OPEN_STEP_MS;

        openMs = Math.max(20.0, openMs);
        gapMs = Math.max(0.0, gapMs);

        lastG2Up = gamepad2.dpad_up;
        lastG2Down = gamepad2.dpad_down;
        lastG2Right = gamepad2.dpad_right;
        lastG2Left = gamepad2.dpad_left;

        if (gamepad1.x && !lastX && shooterOn && !recording && !autoActive) {
            autoActive = true;
            autoStart = now;
        }

        lastX = gamepad1.x;

        lastB = gamepad1.b;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastRight = gamepad1.dpad_right;
        lastLeft = gamepad1.dpad_left;
        lastBumper = gamepad1.right_bumper;

        boolean gateOpen = gamepad1.a;

        if (autoActive) {

            double sinceMs = (now - autoStart) * 1000.0;

            if (sinceMs >= AUTO_BALLS * (openMs + gapMs)) {
                autoActive = false;
            } else if (isGateOpen(sinceMs, openMs, gapMs)) {
                gateOpen = true;
            }
        }

        shooter.setVelocity(shooterOn ? target : 0.0);
        intake.setPower(intakeOn ? INTAKE_POWER : 0.0);
        gate.setPosition(gateOpen ? GATE_OPEN : GATE_CLOSED);

        // ----- sample -----
        double velocity = shooter.getVelocity();
        double current = shooter.getCurrent(CurrentUnit.AMPS);

        if (now - lastVoltageTime > 0.05) {
            lastVoltage = battery.getVoltage();
            lastVoltageTime = now;
        }

        buffer.add(new double[]{now, velocity, current, lastVoltage, gateOpen ? 1.0 : 0.0});

        // ----- recording state -----
        if (!recording) {

            // keep only the last PRE_SECONDS while waiting
            while (!buffer.isEmpty() && now - buffer.get(0)[0] > PRE_SECONDS) {
                buffer.remove(0);
            }

            if (gateOpen && !lastGate && shooterOn) {
                recording = true;
                gateOpenTime = now;
                gateCloseTime = -1.0;
                burstTarget = target;
                burstFeed = autoActive
                        ? "timed " + (int) openMs + " open / " + (int) gapMs + " gap ms"
                        : "hold A";
            }

        } else {

            if (gateOpen) {
                gateCloseTime = -1.0;
            } else if (gateCloseTime < 0.0) {
                gateCloseTime = now;
            }

            boolean done =
                    (gateCloseTime >= 0.0 && now - gateCloseTime >= AFTER_CLOSE_SECONDS)
                            || (now - gateOpenTime >= MAX_BURST_SECONDS);

            if (done) {
                finishBurst();
            }
        }

        lastGate = gateOpen;

        showTelemetry(velocity, current);
    }

    @Override
    public void stop() {

        if (shooter != null) shooter.setVelocity(0.0);
        if (intake != null) intake.setPower(0.0);
        if (gate != null) gate.setPosition(GATE_CLOSED);
    }

    private void finishBurst() {

        recording = false;
        burstCount++;

        // times relative to the moment the gate opened
        List<double[]> rows = new ArrayList<>();

        for (double[] r : buffer) {
            rows.add(new double[]{r[0] - gateOpenTime, r[1], r[2], r[3], r[4]});
        }

        summary = analyze(rows, burstTarget);
        summary.add(0, "BURST #" + burstCount + "   (target " + (int) burstTarget
                + ")   feed: " + burstFeed);

        StringBuilder csv = new StringBuilder();
        csv.append("t_s,velocity_ticks_per_s,current_A,battery_V,gate_open\n");

        for (double[] r : rows) {
            csv.append(String.format(Locale.US, "%.4f,%.1f,%.2f,%.2f,%d\n",
                    r[0], r[1], r[2], r[3], (int) r[4]));
        }

        try {
            String name = "shooter_burst_" + burstCount + ".csv";
            ReadWriteFile.writeFile(AppUtil.getInstance().getSettingsFile(name), csv.toString());
            savedFile = name;
        } catch (Exception e) {
            savedFile = "(could not save file)";
        }

        buffer.clear();
    }

    /** Gate schedule: open for openMs, closed for gapMs, repeating. */
    static boolean isGateOpen(double sinceMs, double openMs, double gapMs) {

        double period = openMs + gapMs;

        return (sinceMs % period) < openMs;
    }

    // ------------------------------------------------------------------
    // Works out the dips from one burst.
    // rows: {time s (0 = gate opened), velocity, current A, battery V, gate}
    // ------------------------------------------------------------------
    static List<String> analyze(List<double[]> rows, double target) {

        List<String> out = new ArrayList<>();
        int n = rows.size();

        if (n < 5) {
            out.add("Too few samples to analyze.");
            return out;
        }

        // speed before the gate opened
        double preSum = 0.0;
        int preCount = 0;

        for (double[] r : rows) {
            if (r[0] < 0.0) {
                preSum += r[1];
                preCount++;
            }
        }

        double before = preCount > 0 ? preSum / preCount : target;

        // 3-point smoothing so encoder noise is not mistaken for a dip
        double[] sv = new double[n];

        for (int i = 0; i < n; i++) {
            int a = Math.max(0, i - 1);
            int b = Math.min(n - 1, i + 1);
            sv[i] = (rows.get(a)[1] + rows.get(i)[1] + rows.get(b)[1]) / 3.0;
        }

        // A ball hitting the flywheel makes the speed FALL sharply. A dip is counted
        // when the speed is at least DIP_PERCENT below where it was a moment earlier.
        // (Slow wobble and encoder noise are far smaller than this.)
        double dropNeeded = DIP_PERCENT / 100.0 * target;
        double lookBack = 0.12;
        List<Integer> dips = new ArrayList<>();

        {
            int k = 0;

            while (k < n) {

                double t = rows.get(k)[0];

                boolean falling = false;

                if (t >= 0.0) {

                    double recentHigh = sv[k];

                    for (int j = 0; j < k; j++) {
                        if (t - rows.get(j)[0] <= lookBack) {
                            recentHigh = Math.max(recentHigh, sv[j]);
                        }
                    }

                    falling = recentHigh - sv[k] >= dropNeeded;
                }

                if (!falling) {
                    k++;
                    continue;
                }

                // walk through the whole fall + bottom and keep the lowest point
                int lowestInEvent = k;
                double endT = t;

                while (k < n) {

                    double tk = rows.get(k)[0];

                    double recentHigh = sv[k];

                    for (int j = 0; j < k; j++) {
                        if (tk - rows.get(j)[0] <= lookBack) {
                            recentHigh = Math.max(recentHigh, sv[j]);
                        }
                    }

                    boolean stillLow = recentHigh - sv[k] >= dropNeeded;

                    if (stillLow) {
                        endT = tk;
                        if (sv[k] < sv[lowestInEvent]) {
                            lowestInEvent = k;
                        }
                    } else if (tk - endT > 0.04) {
                        break;
                    }

                    k++;
                }

                // two events closer than 0.08 s are the same ball
                if (!dips.isEmpty()
                        && rows.get(lowestInEvent)[0] - rows.get(dips.get(dips.size() - 1))[0] < 0.08) {

                    if (sv[lowestInEvent] < sv[dips.get(dips.size() - 1)]) {
                        dips.set(dips.size() - 1, lowestInEvent);
                    }

                } else {
                    dips.add(lowestInEvent);
                }
            }
        }

        // lowest point
        int lowest = -1;

        for (int q = 0; q < n; q++) {
            if (rows.get(q)[0] >= 0.0 && (lowest < 0 || sv[q] < sv[lowest])) {
                lowest = q;
            }
        }

        out.add(String.format(Locale.US,
                "Speed before burst: %.0f  (%.1f%% of target)",
                before, 100.0 * before / target));

        if (lowest >= 0) {
            out.add(String.format(Locale.US,
                    "LOWEST speed: %.0f  = %.1f%% below target, at %.2f s",
                    sv[lowest],
                    100.0 * (target - sv[lowest]) / target,
                    rows.get(lowest)[0]));
        }

        out.add("Dips found: " + dips.size() + "  (should be one per ball; falls under "
                + DIP_PERCENT + "% are not counted)");

        for (int d = 0; d < dips.size(); d++) {

            int k = dips.get(d);

            out.add(String.format(Locale.US,
                    "  Ball %d: %.0f at %.2f s   (%.1f%% below target, %.0f A)",
                    d + 1,
                    sv[k],
                    rows.get(k)[0],
                    100.0 * (target - sv[k]) / target,
                    rows.get(k)[2]));
        }

        // recovery: last time the speed was more than 2% under target
        double limit = 0.98 * target;
        int lastLow = -1;

        for (int k = 0; k < n; k++) {
            if (rows.get(k)[0] >= 0.0 && sv[k] < limit) {
                lastLow = k;
            }
        }

        if (lastLow < 0) {
            out.add("Never dropped more than 2% below target.");
        } else if (lastLow >= n - 1) {
            out.add("Did NOT get back within 2% of target during the log.");
        } else {
            out.add(String.format(Locale.US,
                    "Back within 2%% of target at %.2f s after the gate opened",
                    rows.get(lastLow + 1)[0]));
        }

        // current + battery
        double peak = 0.0;
        double minVolt = Double.MAX_VALUE;

        for (double[] r : rows) {
            if (r[0] >= 0.0) {
                peak = Math.max(peak, r[2]);
            }
            minVolt = Math.min(minVolt, r[3]);
        }

        out.add(String.format(Locale.US,
                "Motor current: peak %.1f A   (flat and high through the dips = motor maxed out)",
                peak));

        out.add(String.format(Locale.US,
                "Battery: %.1f V at start, %.1f V lowest",
                rows.get(0)[3], minVolt));

        // speed trace every 0.1 s
        double endT = Math.min(rows.get(n - 1)[0], 2.0);
        StringBuilder line = new StringBuilder();
        int perLine = 0;
        double lineStart = 0.0;

        for (double tt = 0.0; tt <= endT + 1e-9; tt += 0.1) {

            int best = 0;

            for (int k = 0; k < n; k++) {
                if (Math.abs(rows.get(k)[0] - tt) < Math.abs(rows.get(best)[0] - tt)) {
                    best = k;
                }
            }

            if (perLine == 0) {
                lineStart = tt;
            }

            line.append(String.format(Locale.US, "%.0f ", sv[best]));
            perLine++;

            if (perLine == 10) {
                out.add(String.format(Locale.US, "Speed %.1f-%.1fs: %s",
                        lineStart, lineStart + 0.9, line.toString().trim()));
                line.setLength(0);
                perLine = 0;
            }
        }

        if (perLine > 0) {
            out.add(String.format(Locale.US, "Speed %.1fs on: %s",
                    lineStart, line.toString().trim()));
        }

        double span = rows.get(n - 1)[0] - rows.get(0)[0];
        out.add(String.format(Locale.US, "(%d samples, one every %.1f ms)",
                n, 1000.0 * span / (n - 1)));

        return out;
    }

    private void showTelemetry(double velocity, double current) {

        telemetry.addData("State", recording ? "RECORDING..." : "waiting - hold A to start a burst");
        telemetry.addData("Shooter", shooterOn ? "ON" : "OFF");
        telemetry.addData("Intake", intakeOn ? "ON" : "OFF");
        telemetry.addData("Target speed (D-pad)", "%.0f", target);
        telemetry.addData("Current speed", "%.0f", velocity);
        telemetry.addData("Motor current", "%.1f A", current);
        telemetry.addData("Battery", "%.1f V", lastVoltage);
        telemetry.addData(
                "Timed feed (X to run, gamepad 2 D-pad)",
                "open %.0f ms / gap %.0f ms  x %d balls%s",
                openMs, gapMs, AUTO_BALLS, autoActive ? "  RUNNING" : "");

        if (!summary.isEmpty()) {

            telemetry.addLine("===== LAST BURST =====");

            for (String s : summary) {
                telemetry.addLine(s);
            }

            telemetry.addData("Saved as", savedFile);
        }

        telemetry.update();
    }
}