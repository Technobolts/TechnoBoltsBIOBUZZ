package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems.DFAutoAlign;
import org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems.ShooterTable;

@TeleOp(name = "Robot TeleOp")
public class RobotTeleOp extends OpMode {

    MecanumDrivetrain drivetrain = new MecanumDrivetrain();
    DFAutoAlign autoAlign = new DFAutoAlign();

    DcMotor intake = null;
    DcMotorEx Shooter = null;

    // Shooter settings
    double P = 31;
    double F = 31;

    // Live adjustment added on top of the table (D-pad up/down)
    double velocityTrim = 0;
    final double TRIM_STEP = 10;

    boolean motorOn = false;
    boolean lastBumperState = false;
    boolean lastDpadUp = false;
    boolean lastDpadDown = false;

    // Turret tracking settings
    final Pose2D STARTING_POSE = new Pose2D(
            DistanceUnit.INCH,
            DFAutoAlign.START_X,
            DFAutoAlign.START_Y,
            AngleUnit.DEGREES,
            DFAutoAlign.START_HEADING
    );

    boolean isBlue = true;
    boolean lastAllianceButton = false;

    @Override
    public void init() {

        drivetrain.init(hardwareMap);

        intake = hardwareMap.get(DcMotor.class, "intake");

        Shooter = hardwareMap.get(DcMotorEx.class, "turretShooter");

        // Configure shooter PIDF
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);

        Shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        Shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        Shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Turret tracking
        autoAlign.initTurret(hardwareMap);
        autoAlign.initPinpoint(hardwareMap, STARTING_POSE);

        telemetry.addLine("Init Complete");
        telemetry.addLine("Press A to switch alliance");
        telemetry.update();
    }

    @Override
    public void init_loop() {

        updateAlliance();

        telemetry.addData("Alliance", isBlue ? "BLUE" : "RED");
        telemetry.addLine("Press A to switch alliance");
        telemetry.update();
    }

    @Override
    public void start() {

        // Set the position again now that the IMU has finished calibrating
        autoAlign.resetPosition(STARTING_POSE);
    }

    @Override
    public void loop() {

        // ---------- DRIVETRAIN ----------

        double x = -gamepad1.left_stick_x;
        double y = gamepad1.left_stick_y;
        double turn = -gamepad1.right_stick_x;

        drivetrain.drive(x, y, turn);


        // ---------- TURRET TRACKING ----------

        updateAlliance();
        autoAlign.autoAlign(isBlue);


        // ---------- INTAKE ----------

        if (gamepad1.right_bumper) {
            intake.setPower(-1);
        } else {
            intake.setPower(0);
        }


        // ---------- SHOOTER ----------

        // Toggle shooter with gamepad1 B
        boolean currentBumperState = gamepad1.b;

        if (currentBumperState && !lastBumperState) {
            motorOn = !motorOn;
        }

        lastBumperState = currentBumperState;

        // D-pad up/down trims the shooter speed
        if (gamepad1.dpad_up && !lastDpadUp) {
            velocityTrim += TRIM_STEP;
        }
        lastDpadUp = gamepad1.dpad_up;

        if (gamepad1.dpad_down && !lastDpadDown) {
            velocityTrim -= TRIM_STEP;
        }
        lastDpadDown = gamepad1.dpad_down;

        // Shooter speed depends on distance to the goal
        double targetVelocity =
                ShooterTable.getVelocity(autoAlign.getTargetDistance())
                        + velocityTrim;

        if (motorOn) {
            Shooter.setVelocity(targetVelocity);
        } else {
            Shooter.setVelocity(0);
        }

        double curVelocity = Shooter.getVelocity();


        // ---------- TELEMETRY ----------

        telemetry.addData("FL Velocity",
                drivetrain.getFrontLeftVelocity());

        telemetry.addData("FR Velocity",
                drivetrain.getFrontRightVelocity());

        telemetry.addData("BL Velocity",
                drivetrain.getBackLeftVelocity());

        telemetry.addData("BR Velocity",
                drivetrain.getBackRightVelocity());

        telemetry.addLine("--------------------------------");

        telemetry.addData("Shooter Enabled", motorOn);
        telemetry.addData("Distance To Goal", "%.1f in",
                autoAlign.getTargetDistance());
        telemetry.addData("Shooter Trim", "%.0f", velocityTrim);
        telemetry.addData("Shooter Target Velocity",
                "%.0f", motorOn ? targetVelocity : 0);
        telemetry.addData("Shooter Current Velocity",
                "%.2f", curVelocity);

        telemetry.addLine("--------------------------------");

        telemetry.addData("Alliance", isBlue ? "BLUE" : "RED");
        telemetry.addData("Turret Target", autoAlign.getTargetName());
        telemetry.addData("Robot X / Y", "%.1f / %.1f",
                autoAlign.getRobotX(), autoAlign.getRobotY());
        telemetry.addData("Turret Angle", "%.1f", autoAlign.getTurretAngle());
        telemetry.addData("Turret Clamped", autoAlign.isServoClamped());

        telemetry.update();
    }

    @Override
    public void stop() {
        intake.setPower(0);
        Shooter.setVelocity(0);
    }

    // Press A to switch between Blue and Red
    private void updateAlliance() {

        if (gamepad1.a && !lastAllianceButton) {
            isBlue = !isBlue;
        }

        lastAllianceButton = gamepad1.a;
    }
}