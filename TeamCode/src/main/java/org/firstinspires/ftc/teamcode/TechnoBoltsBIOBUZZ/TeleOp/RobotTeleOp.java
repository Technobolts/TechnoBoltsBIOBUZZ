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
import org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems.LimelightRelocalizer;
import org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems.ShooterRegression;

/*
 * CONTROLS
 *
 * Gamepad 1 (driver)
 *   Left stick   = drive
 *   Right stick  = turn
 *   Y            = relocalize with the Limelight (stand still, face the goal's tags)
 *   A (in INIT)  = switch alliance Blue / Red
 *
 * Gamepad 2 (operator)
 *   Right bumper = intake (hold)
 *   A            = open gate (hold)
 *   B            = shooter on / off
 *
 * The turret tracks the goal by itself the whole match.
 * The shooter speed comes from ShooterRegression (distance to the goal).
 * The Limelight pipeline follows the goal the turret is aiming at.
 */
@TeleOp(name = "Robot TeleOp")
public class RobotTeleOp extends OpMode {

    // ---------- SUBSYSTEMS ----------

    private final MecanumDrivetrain drivetrain = new MecanumDrivetrain();
    private final DFAutoAlign autoAlign = new DFAutoAlign();
    private final LimelightRelocalizer limelight = new LimelightRelocalizer();

    // ---------- HARDWARE ----------

    private DcMotor intake;
    private DcMotorEx shooter;
    private Servo gate;

    // ---------- SETTINGS ----------

    // Shooter PIDF
    private static final double SHOOTER_P = 116;
    private static final double SHOOTER_F = 16;

    // Gate servo positions
    private static final double GATE_CLOSED = 0.63;
    private static final double GATE_OPEN = 0.45;

    // Where the robot starts the match (used for turret tracking)
    private static final Pose2D STARTING_POSE = new Pose2D(
            DistanceUnit.INCH,
            DFAutoAlign.START_X,
            DFAutoAlign.START_Y,
            AngleUnit.DEGREES,
            DFAutoAlign.START_HEADING
    );

    // ---------- STATE ----------

    private boolean isBlue = true;
    private boolean shooterOn = false;
    private String relocalizeStatus = "-";

    // Previous button states (for press detection)
    private boolean lastAlliance = false;
    private boolean lastShooterButton = false;
    private boolean lastRelocalizeButton = false;

    // ---------- INIT ----------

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

        limelight.init(hardwareMap);

        telemetry.addLine("Init Complete");
        telemetry.update();
    }

    @Override
    public void init_loop() {

        // Alliance can only be changed here, so it can't flip by accident in a match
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

        // Set the position again now that the IMU has finished calibrating
        autoAlign.resetPosition(STARTING_POSE);
    }

    // ---------- MAIN LOOP ----------

    @Override
    public void loop() {

        // Drivetrain
        drivetrain.drive(
                -gamepad1.left_stick_x,
                gamepad1.left_stick_y,
                -gamepad1.right_stick_x
        );

        // Turret tracking
        autoAlign.autoAlign(isBlue);

        // Limelight (looks at the tags of the goal the turret is aiming at)
        limelight.setTarget(autoAlign.getTargetName());
        limelight.update(autoAlign.getRobotHeading());
        updateRelocalize();

        // Intake (hold right bumper)
        intake.setPower(gamepad2.right_bumper ? -1 : 0);

        // Gate (hold A to open)
        gate.setPosition(gamepad2.a ? GATE_OPEN : GATE_CLOSED);

        // Shooter
        double targetVelocity = updateShooter();

        // Telemetry
        updateTelemetry(targetVelocity);
    }

    @Override
    public void stop() {
        intake.setPower(0);
        shooter.setVelocity(0);
        limelight.stop();
    }

    // ---------- HELPERS ----------

    // Y sets the robot's position from the Limelight (heading stays the same)
    private void updateRelocalize() {

        boolean button = gamepad1.y;

        if (button && !lastRelocalizeButton) {

            if (limelight.hasFix()) {

                autoAlign.resetPosition(new Pose2D(
                        DistanceUnit.INCH,
                        limelight.getX(),
                        limelight.getY(),
                        AngleUnit.DEGREES,
                        autoAlign.getRobotHeading()
                ));

                relocalizeStatus = "Done";

            } else {
                relocalizeStatus = "Failed - " + limelight.getStatus();
            }
        }

        lastRelocalizeButton = button;
    }

    // Runs the shooter and returns the speed it is aiming for
    private double updateShooter() {

        // B toggles the shooter
        boolean shooterButton = gamepad2.b;

        if (shooterButton && !lastShooterButton) {
            shooterOn = !shooterOn;
        }

        lastShooterButton = shooterButton;

        // Speed comes from the regression equation
        double targetVelocity =
                ShooterRegression.getVelocity(autoAlign.getTargetDistance());

        shooter.setVelocity(shooterOn ? targetVelocity : 0);

        return targetVelocity;
    }

    private void updateTelemetry(double targetVelocity) {

        telemetry.addData("Alliance", isBlue ? "BLUE" : "RED");
        telemetry.addLine("--------------------------------");

        telemetry.addData("Shooter", shooterOn ? "ON" : "OFF");
        telemetry.addData("Distance To Goal", "%.1f in", autoAlign.getTargetDistance());
        telemetry.addData("Shooter Target", "%.0f", shooterOn ? targetVelocity : 0);
        telemetry.addData("Shooter Current", "%.0f", shooter.getVelocity());
        telemetry.addLine("--------------------------------");

        telemetry.addData("Turret Target", autoAlign.getTargetName());
        telemetry.addData("Robot X / Y", "%.1f / %.1f",
                autoAlign.getRobotX(), autoAlign.getRobotY());
        telemetry.addData("Heading", "%.1f", autoAlign.getRobotHeading());
        telemetry.addData("Turret Angle", "%.1f", autoAlign.getTurretAngle());
        telemetry.addData("Turret Clamped", autoAlign.isServoClamped());
        telemetry.addLine("--------------------------------");

        telemetry.addData("Limelight Pipeline", limelight.getPipeline());
        telemetry.addData("Limelight Tags", limelight.getTagCount());
        telemetry.addData("Limelight Fix", limelight.hasFix() ? "YES" : "NO");
        telemetry.addData("Limelight Status", limelight.getStatus());
        telemetry.addData("Limelight X / Y", "%.1f / %.1f",
                limelight.getX(), limelight.getY());
        telemetry.addData("Limelight Raw X / Y", "%.1f / %.1f",
                limelight.getRawX(), limelight.getRawY());
        telemetry.addData("Relocalize (Y)", relocalizeStatus);
        telemetry.addLine("--------------------------------");

        telemetry.addData("FL / FR", "%.0f / %.0f",
                drivetrain.getFrontLeftVelocity(), drivetrain.getFrontRightVelocity());
        telemetry.addData("BL / BR", "%.0f / %.0f",
                drivetrain.getBackLeftVelocity(), drivetrain.getBackRightVelocity());

        telemetry.update();
    }
}