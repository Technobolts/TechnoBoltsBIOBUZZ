package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * TURRET READY LIGHT
 *
 * Uses the goBILDA RGB Indicator Light (PWM Controlled) to tell the drive team
 * when the shooter is ready:
 *
 *   GREEN = the flywheel is spinning inside the shooting range (MIN_RPM to MAX_RPM)
 *   RED   = it isn't (too slow, too fast, stopped, or the range hasn't been set yet)
 *
 * The light is FULLY AUTOMATIC. Nobody presses a button to change it. Every loop,
 * update() looks at how fast the flywheel is actually spinning and picks the color.
 *
 * HOW TO USE IT IN AN OPMODE (same pattern as MecanumDrivetrain / LimelightRelocalizer):
 *
 *   private final TurretReadyLight readyLight = new TurretReadyLight();
 *
 *   init():     readyLight.init(hardwareMap);
 *   loop():     readyLight.update(shooter.getVelocity());
 *               readyLight.addTelemetry(telemetry);    // must be BEFORE telemetry.update()
 *
 * TWO RULES THAT MATTER:
 *   1. The shooter motor must be set to Direction.REVERSE (like RobotTeleOp does).
 *      Otherwise the shooting direction reads as a NEGATIVE speed and the
 *      light stays RED forever.
 *   2. Call addTelemetry() before whatever calls telemetry.update() that loop.
 *      In Auto, the routines (AutoRedA etc.) call telemetry.update() inside
 *      their own update(), so the light goes FIRST in AutoSelector.loop().
 *
 * WHERE IT'S CALLED:
 *   TeleOp: RobotTeleOp (init, loop, updateTelemetry)
 *   Auto:   AutoSelector (init, loop). One spot covers all four auto routines.
 *
 * WIRING / CONFIG:
 *   Plug the light into a Control Hub SERVO port. In Configure Robot, add that
 *   port as a "Servo" and name it whatever LIGHT_NAME says below.
 *
 * Everything marked TODO is a placeholder until we know the real number.
 */
public class TurretReadyLight {

    // =====================================================================
    // 1. NAME IN THE ROBOT CONFIGURATION
    // =====================================================================

    // The name the light has in Configure Robot on the Driver Hub.
    // If this doesn't match exactly, the OpMode will crash at init with
    // "unable to find a hardware device with name ...".
    public static final String LIGHT_NAME = "readyLight";        // TODO

    // =====================================================================
    // 2. TURNING MOTOR SPEED INTO FLYWHEEL RPM
    // =====================================================================
    //
    // turretShooter.getVelocity() does NOT give RPM. It gives
    // "encoder ticks per second". The motor's encoder counts tiny steps
    // ("ticks") as the shaft turns. To turn that into RPM:
    //
    //     motor RPM    = (ticks per second / ticks per motor turn) * 60
    //     flywheel RPM = motor RPM * gear ratio
    //
    // Example: 1200 ticks/sec on a 28-tick motor = 1200 / 28 * 60 = about 2571 RPM.

    // How many ticks the encoder counts in ONE full turn of the motor shaft.
    // 28 is right for a goBILDA Yellow Jacket motor with no gearbox (the 6000 RPM one).
    // A motor with a gearbox has a different number. Check its goBILDA product page.
    public static final double TICKS_PER_MOTOR_REV = 28.0;       // TODO

    // How many times the FLYWHEEL turns for each turn of the MOTOR.
    //   1.0 = motor drives the flywheel directly
    //   2.0 = flywheel spins twice as fast as the motor (geared up)
    //   0.5 = flywheel spins half as fast as the motor (geared down)
    public static final double FLYWHEEL_GEAR_RATIO = 1.0;        // TODO

    // =====================================================================
    // 3. THE SHOOTING RANGE
    // =====================================================================

    // Slowest flywheel RPM that still scores. Below this, the light is RED.
    public static final double MIN_RPM = 0.0;                    // TODO

    // Fastest flywheel RPM that still scores. Above this, the light is RED.
    public static final double MAX_RPM = 0.0;                    // TODO

    // While MIN_RPM and MAX_RPM are still 0, the light stays RED no matter what,
    // so it can never show a fake "ready" before the range is filled in.

    // =====================================================================
    // 4. ANTI-FLICKER SETTINGS
    // =====================================================================
    //
    // The flywheel speed reading wobbles a little every loop, and each shot
    // makes the RPM dip for a moment. Without these settings, the light would
    // flip RED/GREEN/RED/GREEN whenever the speed sits near the edge of the range.
    // Bigger numbers = less flicker, but the light reacts a bit slower.
    // Set all three to 0 to get the old instant (flickery) behavior.

    // How long (seconds) the RPM must stay INSIDE the range, without a break,
    // before the light turns GREEN.
    public static final double SETTLE_SECONDS = 0.15;            // TODO: tune

    // How long (seconds) the RPM must stay OUTSIDE the range, without a break,
    // before a GREEN light turns back to RED.
    public static final double DROP_SECONDS = 0.10;              // TODO: tune

    // Extra wiggle room (RPM) once the light is GREEN. It only counts as
    // "outside" after the RPM goes this far past MIN_RPM or MAX_RPM.
    // Example: range 3000-3400 with 50 here. GREEN stays GREEN from 2950 to 3450.
    // (To turn GREEN in the first place, it still has to reach 3000-3400.)
    public static final double HYSTERESIS_RPM = 50.0;            // TODO: tune

    // =====================================================================
    // 5. LIGHT COLORS
    // =====================================================================
    //
    // WHAT IS PWM?
    // PWM = Pulse Width Modulation. A servo port sends a short "on" pulse about
    // 50 times a second. The LENGTH of each pulse is the message. It's measured
    // in microseconds ("us" = millionths of a second).
    //   - A normal servo reads pulse length as "which angle to move to".
    //   - This light reads pulse length as "which color to show".
    // So to pick a color, we pick a pulse length.

    // Pulse length (us) that makes the light RED.
    // TODO: these two are UNVERIFIED GUESSES. Check them against goBILDA's color
    // chart ("Product Insight #4" on the light's product page), or just look at
    // the light while "Turret Ready Light Color Check" (TurretReadyLightTest) runs.
    public static final double RED_PULSE_US = 1100;              // TODO

    // Pulse length (us) that makes the light GREEN.
    public static final double GREEN_PULSE_US = 1500;            // TODO

    // The shortest and longest pulse the light understands, from goBILDA's
    // spec sheet (500 to 2500 us). These are facts about the light: don't change them.
    //
    // Why we need them: the SDK only lets us send a number from 0.0 to 1.0
    // with setPosition(). By default, 0.0 to 1.0 becomes a 600-2400 us pulse,
    // which is narrower than the light's range and would shift every color.
    // init() stretches the port to 500-2500 us so the numbers match goBILDA's:
    //     position 0.0 = 500 us,  0.5 = 1500 us,  1.0 = 2500 us
    public static final double LIGHT_MIN_PULSE_US = 500;
    public static final double LIGHT_MAX_PULSE_US = 2500;

    // =====================================================================
    // INTERNAL STATE (the code manages these; you don't set them)
    // =====================================================================

    // The light itself. ServoImplEx is the "extended" version of Servo. It works
    // the same as a normal Servo, but it also has setPwmRange(), which we need
    // to stretch the pulse range to 500-2500 us. A plain Servo can't do that.
    private ServoImplEx light;

    // A stopwatch used by the anti-flicker logic.
    // It measures how long, WITHOUT A BREAK, the RPM has been asking for a color change:
    //   - while RED:   how long the RPM has stayed inside the range
    //   - while GREEN: how long the RPM has stayed outside the range (+ wiggle room)
    // The stopwatch starts from 0 on the FIRST loop the RPM asks for a change.
    // Any loop where the RPM stops asking, the count is thrown away.
    // The color only changes once the stopwatch reaches SETTLE_SECONDS / DROP_SECONDS.
    private final ElapsedTime switchTimer = new ElapsedTime();

    // true while switchTimer is counting a "please change color" streak.
    // false = no streak right now, so the next loop that asks for a change
    // starts the stopwatch fresh from 0. (Without this, time that passed
    // before the first update() call could count toward SETTLE_SECONDS.)
    private boolean counting = false;

    // Latest flywheel RPM, saved so telemetry can show it.
    private double rpm = 0.0;

    // true = light is GREEN, false = light is RED.
    private boolean ready = false;

    // The last pulse we actually sent to the light. We only send a new one when
    // the color changes, so we're not talking to the Control Hub every loop for nothing.
    // NaN ("Not a Number") means "nothing sent yet", so the first color always goes out.
    private double lastPulseUs = Double.NaN;

    // =====================================================================
    // METHODS
    // =====================================================================

    /** Call once in init(). Finds the light, sets its pulse range, and turns it RED. */
    public void init(HardwareMap hardwareMap) {
        light = hardwareMap.get(ServoImplEx.class, LIGHT_NAME);
        light.setPwmRange(new PwmControl.PwmRange(LIGHT_MIN_PULSE_US, LIGHT_MAX_PULSE_US));
        reset();
    }

    /** Puts the light back to RED and throws away any stopwatch count. */
    public void reset() {
        ready = false;
        counting = false;
        switchTimer.reset();
        lastPulseUs = Double.NaN;
        setPulse(RED_PULSE_US);
    }

    /**
     * Call once every loop. This is where the light decides RED or GREEN by itself.
     *
     * @param shooterTicksPerSecond pass in turretShooter.getVelocity()
     * @return true if the light is GREEN (shooter ready)
     */
    public boolean update(double shooterTicksPerSecond) {
        rpm = ticksPerSecondToRpm(shooterTicksPerSecond);

        if (!isRangeSet()) {
            // Range not set yet, so always stay RED.
            ready = false;
            counting = false;

        } else if (!ready) {
            // ---------- Light is RED right now ----------
            // "inside" = true when the RPM is between MIN_RPM and MAX_RPM (inside the range).
            boolean inside = rpm >= MIN_RPM && rpm <= MAX_RPM;

            if (!inside) {
                // RPM is NOT in the range this loop, so throw away the count.
                // This is what stops flicker: a quick wobble into the range
                // isn't enough. It has to STAY inside for SETTLE_SECONDS in a row.
                counting = false;
            } else {
                if (!counting) {
                    // First loop inside the range: start the stopwatch at 0.
                    switchTimer.reset();
                    counting = true;
                }
                if (switchTimer.seconds() >= SETTLE_SECONDS) {
                    // RPM has stayed inside long enough. Switch to GREEN.
                    ready = true;
                    counting = false;
                }
                // Otherwise: inside, but not long enough yet. Stay RED, keep counting.
            }

        } else {
            // ---------- Light is GREEN right now ----------
            // "outside" = true when the RPM has gone past the range PLUS the wiggle room.
            boolean outside = rpm < MIN_RPM - HYSTERESIS_RPM
                    || rpm > MAX_RPM + HYSTERESIS_RPM;

            if (!outside) {
                // RPM is still OK this loop, so throw away the count.
                // A quick dip (like right after a shot) won't turn the light RED.
                counting = false;
            } else {
                if (!counting) {
                    // First loop outside: start the stopwatch at 0.
                    switchTimer.reset();
                    counting = true;
                }
                if (switchTimer.seconds() >= DROP_SECONDS) {
                    // RPM has stayed outside long enough. Switch to RED.
                    ready = false;
                    counting = false;
                }
            }
        }

        setPulse(ready ? GREEN_PULSE_US : RED_PULSE_US);
        return ready;
    }

    /** true once the team has filled in MIN_RPM and MAX_RPM (both above 0, MAX bigger). */
    public static boolean isRangeSet() {
        return MIN_RPM > 0 && MAX_RPM > MIN_RPM;
    }

    /**
     * Adds one status line to the Driver Hub, for example:
     *   Ready Light : GREEN | Min 3000 | Max 3400 | Current 3215 RPM
     * Call it before telemetry.update().
     */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData(
                "Ready Light",
                "%s | Min %.0f | Max %.0f | Current %.0f RPM",
                ready ? "GREEN" : (isRangeSet() ? "RED" : "RED (range not set)"),
                MIN_RPM,
                MAX_RPM,
                rpm
        );
    }

    /**
     * Sends a pulse length (in us) to the light, which sets its color.
     * update() uses this for RED/GREEN. TurretReadyLightTest also uses it
     * directly for the color check.
     */
    public void setPulse(double pulseUs) {
        if (light == null) {
            return;   // init() wasn't called, so there's no light to talk to
        }

        // Keep the pulse inside what the light understands (500-2500 us).
        double clamped = Math.max(LIGHT_MIN_PULSE_US, Math.min(LIGHT_MAX_PULSE_US, pulseUs));

        // Same color as last time? Don't resend it.
        if (clamped == lastPulseUs) {
            return;
        }

        lastPulseUs = clamped;

        // Turn microseconds into the 0.0-1.0 number setPosition() wants.
        // Example: 1100 us -> (1100 - 500) / (2500 - 500) = 0.30
        light.setPosition((clamped - LIGHT_MIN_PULSE_US) / (LIGHT_MAX_PULSE_US - LIGHT_MIN_PULSE_US));
    }

    /**
     * Encoder ticks per second -> flywheel RPM (see section 2 above).
     *
     * RobotTeleOp and AutoSelector both set the shooter to REVERSE, so the
     * shooting direction reads as a positive speed. If the flywheel spins
     * backwards (or REVERSE is missing), the RPM comes out negative and the
     * light stays RED.
     */
    public static double ticksPerSecondToRpm(double ticksPerSecond) {
        double motorRpm = ticksPerSecond / TICKS_PER_MOTOR_REV * 60.0;
        return motorRpm * FLYWHEEL_GEAR_RATIO;
    }

    /** Latest flywheel RPM. */
    public double getRpm()      { return rpm; }

    /** true if the light is GREEN. */
    public boolean isReady()    { return ready; }

    /** The pulse length (us) the light is currently showing. */
    public double getPulseUs()  { return lastPulseUs; }
}
