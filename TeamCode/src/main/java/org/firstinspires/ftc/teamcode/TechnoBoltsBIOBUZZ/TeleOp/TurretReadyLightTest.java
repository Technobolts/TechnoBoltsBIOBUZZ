package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems.TurretReadyLight;

/**
 * TURRET READY LIGHT COLOR CHECK (pit testing only, not for matches)
 *
 * This OpMode only checks that the two colors are right. It does not touch
 * the shooter and no buttons do anything.
 *
 * Press INIT (and PLAY if you want, it keeps going either way).
 * The light swaps RED -> GREEN -> RED ... by itself, once a second.
 * The Driver Hub says which color it SHOULD be showing right now.
 * If what you see doesn't match, change RED_PULSE_US or GREEN_PULSE_US
 * in TurretReadyLight and redeploy.
 *
 * To check the light against the real flywheel speed (and the anti-flicker
 * settings), run Robot TeleOp with the light added, and spin the shooter
 * up with the normal shooter controls.
 */
@TeleOp(name = "Turret Ready Light Color Check", group = "TechnoBolts")
public class TurretReadyLightTest extends LinearOpMode {

    // How many seconds each color stays on before swapping to the other one.
    private static final double SECONDS_PER_COLOR = 1.0;

    @Override
    public void runOpMode() {

        // Find the light in the robot config and turn it RED.
        TurretReadyLight readyLight = new TurretReadyLight();
        readyLight.init(hardwareMap);

        // Stopwatch that decides which color to show.
        ElapsedTime timer = new ElapsedTime();

        // Runs from INIT until STOP, whether or not PLAY is pressed.
        //   opModeInInit()  = true between INIT and PLAY
        //   opModeIsActive() = true between PLAY and STOP
        while (opModeInInit() || opModeIsActive()) {

            // Count how many whole "color slots" have passed. Even = RED, odd = GREEN.
            int slot = (int) (timer.seconds() / SECONDS_PER_COLOR);
            boolean showGreen = (slot % 2 == 1);

            readyLight.setPulse(showGreen
                    ? TurretReadyLight.GREEN_PULSE_US
                    : TurretReadyLight.RED_PULSE_US);

            telemetry.addLine("===== READY LIGHT COLOR CHECK =====");
            telemetry.addData("Light should look", showGreen ? "GREEN" : "RED");
            telemetry.addData("Pulse Sent", "%.0f us", readyLight.getPulseUs());
            telemetry.addLine("If a color looks wrong, change RED_PULSE_US /");
            telemetry.addLine("GREEN_PULSE_US in TurretReadyLight.");
            telemetry.update();
        }
    }
}
