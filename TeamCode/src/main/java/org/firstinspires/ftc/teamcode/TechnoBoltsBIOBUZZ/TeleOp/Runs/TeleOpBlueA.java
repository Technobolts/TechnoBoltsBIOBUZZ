package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.TeleOp.Runs;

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
import org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems.PoseFusion;
import org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems.ShooterRegression;

/*
 * ONE TELEOP FOR EVERYTHING
 *
 * DURING INIT (gamepad 1) - set up the match:
 *   A                 = switch alliance (Blue / Red)
 *   D-pad right/left  = start X  + / -
 *   D-pad up/down     = start Y  + / -
 *   B / X             = start heading + / -
 *   Y                 = put the start pose back to the defaults below
 *   Hold RIGHT bumper = big steps   (6 in, 90 degrees)
 *   Hold LEFT bumper  = fine steps  (0.25 in, 1 degree)
 *   No bumper         = normal steps (1 in, 5 degrees)
 *   Place the robot on the start pose shown, THEN press play.
 *
 * DURING THE MATCH
 *   Gamepad 1: sticks drive, Y = Limelight corrections on / off
 *   Gamepad 2: right bumper = intake on / off, A = gate (hold), B = shooter on / off,
 *              right stick Y = manual shooter speed,
 *              left bumper = turret manual / auto,
 *              right stick X = emergency turret control,
 *              D-pad left/right = nudge turret, D-pad up = center turret
 */
@TeleOp
public class TeleOpBlueA extends OpMode {

    private final MecanumDrivetrain drivetrain =
            new MecanumDrivetrain();

    private final DFAutoAlign autoAlign =
            new DFAutoAlign();

    private final LimelightRelocalizer limelight =
            new LimelightRelocalizer();

    private final PoseFusion fusion =
            new PoseFusion(autoAlign, limelight);

    private DcMotor intake;
    private DcMotorEx shooter;
    private Servo gate;

    private static final double SHOOTER_P = 300;
    private static final double SHOOTER_F = 17;

    private static final double MAX_MANUAL_VELOCITY = 1200;
    private static final double STICK_DEADZONE = 0.1;

    private static final double GATE_CLOSED = 0.6;
    private static final double GATE_OPEN = 0.45;

    // ==========================================
    // START POSE
    //
    // Where the robot sits when the match starts (field inches and degrees).
    // These are the DEFAULTS. You can also change them while the TeleOp is in
    // INIT (see the controls at the top of this file), no need to edit code.
    // ==========================================
    private static final double DEFAULT_START_X = 127;
    private static final double DEFAULT_START_Y = 50;
    private static final double DEFAULT_START_HEADING = 270.0;

    private static final double FIELD_SIZE_INCHES = 144.0;

    private static final double POSITION_STEP = 1.0;
    private static final double BIG_POSITION_STEP = 6.0;
    private static final double FINE_POSITION_STEP = 0.25;

    private static final double HEADING_STEP = 5.0;
    private static final double BIG_HEADING_STEP = 90.0;
    private static final double FINE_HEADING_STEP = 1.0;

    private double startX = DEFAULT_START_X;
    private double startY = DEFAULT_START_Y;
    private double startHeading = DEFAULT_START_HEADING;

    private boolean isBlue = true;

    private boolean shooterOn = false;
    private boolean manualShooter = false;
    private boolean intakeOn = false;

    private boolean lastAlliance = false;
    private boolean lastShooterButton = false;
    private boolean lastIntakeButton = false;
    private boolean lastFusionButton = false;

    // Start pose buttons (INIT only)
    private boolean lastStartRight = false;
    private boolean lastStartLeft = false;
    private boolean lastStartUp = false;
    private boolean lastStartDown = false;
    private boolean lastStartTurnLeft = false;
    private boolean lastStartTurnRight = false;
    private boolean lastStartReset = false;

    // Emergency / manual turret control (Gamepad 2)
    // Left bumper: toggle manual / automatic turret
    // Right stick X: emergency takeover and manual turret rotation
    // D-pad left/right: nudge turret
    // D-pad up: center turret

    private static final double EMERGENCY_STICK_THRESHOLD = 0.5;
    private static final double TURRET_NUDGE_DEGREES = 1.5;

    private boolean turretManual = false;
    private boolean lastTurretButton = false;
    private boolean lastDpadLeft = false;
    private boolean lastDpadRight = false;
    private boolean lastDpadUp = false;

    @Override
    public void init() {

        drivetrain.init(hardwareMap);

        intake = hardwareMap.get(
                DcMotor.class,
                "intake"
        );

        shooter = hardwareMap.get(
                DcMotorEx.class,
                "turretShooter"
        );

        shooter.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(
                        SHOOTER_P,
                        0,
                        0,
                        SHOOTER_F
                )
        );

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooter.setDirection(DcMotorSimple.Direction.REVERSE);

        shooter.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        gate = hardwareMap.get(
                Servo.class,
                "gate"
        );

        gate.setPosition(GATE_CLOSED);

        autoAlign.initTurret(hardwareMap);

        // The real start pose is set again in start(), after you adjust it in INIT
        autoAlign.initPinpoint(
                hardwareMap,
                startPose()
        );

        limelight.init(hardwareMap);

        fusion.setEnabled(true);

        telemetry.addLine("Init Complete");

        telemetry.addLine(
                "Limelight pipeline: "
                        + LimelightRelocalizer.ALL_TAGS_PIPELINE
                        + " (all AprilTags)"
        );

        telemetry.update();
    }

    @Override
    public void init_loop() {

        // Alliance
        boolean allianceButton = gamepad1.a;

        if (allianceButton && !lastAlliance) {
            isBlue = !isBlue;
        }

        lastAlliance = allianceButton;

        // Start pose
        updateStartPose();

        telemetry.addData(
                "ALLIANCE",
                isBlue ? "BLUE" : "RED"
        );

        telemetry.addData(
                "START POSE (X / Y / Heading)",
                "%.2f / %.2f / %.1f",
                startX,
                startY,
                startHeading
        );

        telemetry.addLine("Place the robot on this pose, then press play.");

        telemetry.addLine("--------------------------------");

        telemetry.addLine("Gamepad 1 A: switch alliance");
        telemetry.addLine("D-pad: X (left/right) and Y (up/down)");
        telemetry.addLine("B / X: heading + / -     Y: back to defaults");
        telemetry.addLine("Right bumper = big steps, left bumper = fine steps");

        telemetry.update();
    }

    @Override
    public void start() {

        autoAlign.resetPosition(startPose());

        autoAlign.centerTurret();

        // Buttons still held from INIT should not count as a new press
        lastFusionButton = gamepad1.y;
        lastShooterButton = gamepad2.b;
        lastIntakeButton = gamepad2.right_bumper;
        lastTurretButton = gamepad2.left_bumper;
        lastDpadLeft = gamepad2.dpad_left;
        lastDpadRight = gamepad2.dpad_right;
        lastDpadUp = gamepad2.dpad_up;
    }

    @Override
    public void loop() {

        // 1. Drivetrain
        drivetrain.drive(
                -gamepad1.left_stick_x,
                gamepad1.left_stick_y,
                -gamepad1.right_stick_x
        );

        // 2. Pinpoint and turret
        updateTurret();

        // 3. Limelight
        limelight.update(
                autoAlign.getRobotHeading(),
                autoAlign.getTurretAngle()
        );

        // 4. Pose fusion
        updateFusionToggle();

        fusion.update();

        // 5. Intake
        updateIntake();

        // 6. Gate
        gate.setPosition(
                gamepad2.a ? GATE_OPEN : GATE_CLOSED
        );

        // 7. Shooter
        double commandedVelocity = updateShooter();

        // 8. Telemetry
        updateTelemetry(commandedVelocity);
    }

    @Override
    public void stop() {

        if (intake != null) {
            intake.setPower(0);
        }

        if (shooter != null) {
            shooter.setVelocity(0);
        }

        if (gate != null) {
            gate.setPosition(GATE_CLOSED);
        }

        limelight.stop();
    }

    // ==========================================
    // START POSE
    // ==========================================

    private Pose2D startPose() {

        return new Pose2D(
                DistanceUnit.INCH,
                startX,
                startY,
                AngleUnit.DEGREES,
                startHeading
        );
    }

    private void updateStartPose() {

        double positionStep = POSITION_STEP;
        double headingStep = HEADING_STEP;

        if (gamepad1.right_bumper) {

            positionStep = BIG_POSITION_STEP;
            headingStep = BIG_HEADING_STEP;

        } else if (gamepad1.left_bumper) {

            positionStep = FINE_POSITION_STEP;
            headingStep = FINE_HEADING_STEP;
        }

        boolean right = gamepad1.dpad_right;
        boolean left = gamepad1.dpad_left;
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;
        boolean turnLeft = gamepad1.b;
        boolean turnRight = gamepad1.x;
        boolean reset = gamepad1.y;

        if (right && !lastStartRight) {
            startX += positionStep;
        }

        if (left && !lastStartLeft) {
            startX -= positionStep;
        }

        if (up && !lastStartUp) {
            startY += positionStep;
        }

        if (down && !lastStartDown) {
            startY -= positionStep;
        }

        if (turnLeft && !lastStartTurnLeft) {
            startHeading += headingStep;
        }

        if (turnRight && !lastStartTurnRight) {
            startHeading -= headingStep;
        }

        if (reset && !lastStartReset) {

            startX = DEFAULT_START_X;
            startY = DEFAULT_START_Y;
            startHeading = DEFAULT_START_HEADING;
        }

        lastStartRight = right;
        lastStartLeft = left;
        lastStartUp = up;
        lastStartDown = down;
        lastStartTurnLeft = turnLeft;
        lastStartTurnRight = turnRight;
        lastStartReset = reset;

        // Keep the numbers on the field and the heading between 0 and 360
        startX = Math.max(0.0, Math.min(FIELD_SIZE_INCHES, startX));
        startY = Math.max(0.0, Math.min(FIELD_SIZE_INCHES, startY));

        startHeading = startHeading % 360.0;

        if (startHeading < 0.0) {
            startHeading += 360.0;
        }
    }

    // ==========================================
    // TURRET CONTROL
    // ==========================================

    private void updateTurret() {

        boolean button = gamepad2.left_bumper;

        if (button && !lastTurretButton) {
            turretManual = !turretManual;
        }

        lastTurretButton = button;

        // RIGHT joystick X controls the turret.
        // Push right to turn the turret right.
        double stick = -gamepad2.right_stick_x;

        boolean nudgeLeft =
                gamepad2.dpad_left && !lastDpadLeft;

        boolean nudgeRight =
                gamepad2.dpad_right && !lastDpadRight;

        boolean center =
                gamepad2.dpad_up && !lastDpadUp;

        lastDpadLeft = gamepad2.dpad_left;
        lastDpadRight = gamepad2.dpad_right;
        lastDpadUp = gamepad2.dpad_up;

        // Emergency takeover when the right stick is pushed
        // beyond the threshold or a D-pad command is pressed.
        if (!turretManual
                && (Math.abs(stick) > EMERGENCY_STICK_THRESHOLD
                || nudgeLeft
                || nudgeRight
                || center)) {

            turretManual = true;
        }

        if (!turretManual) {
            autoAlign.autoAlign(isBlue);
            return;
        }

        // Keep goal distance updated for shooter calculations.
        autoAlign.updateTarget(isBlue);

        if (center) {
            autoAlign.centerTurret();
        }

        if (nudgeLeft) {
            autoAlign.nudgeTurret(TURRET_NUDGE_DEGREES);
        }

        if (nudgeRight) {
            autoAlign.nudgeTurret(-TURRET_NUDGE_DEGREES);
        }

        autoAlign.manualTurret(stick);
    }

    // ==========================================
    // FUSION CONTROL
    // ==========================================

    private void updateFusionToggle() {

        boolean button = gamepad1.y;

        if (button && !lastFusionButton) {

            fusion.setEnabled(
                    !fusion.isEnabled()
            );
        }

        lastFusionButton = button;
    }

    // ==========================================
    // INTAKE CONTROL
    // ==========================================

    private void updateIntake() {

        boolean button = gamepad2.right_bumper;

        if (button && !lastIntakeButton) {
            intakeOn = !intakeOn;
        }

        lastIntakeButton = button;

        intake.setPower(
                intakeOn ? -1 : 0.0
        );
    }

    // ==========================================
    // SHOOTER CONTROL
    // ==========================================

    private double updateShooter() {

        boolean shooterButton = gamepad2.b;

        if (shooterButton && !lastShooterButton) {
            shooterOn = !shooterOn;
        }

        lastShooterButton = shooterButton;

        // Right joystick Y remains manual shooter control.
        double stick = -gamepad2.right_stick_y;

        manualShooter = Math.abs(stick) > STICK_DEADZONE;

        double velocity;

        if (manualShooter) {

            velocity = Math.max(0.0, stick)
                    * MAX_MANUAL_VELOCITY;

        } else if (shooterOn) {

            velocity = ShooterRegression.getVelocity(
                    autoAlign.getTargetDistance()
            );

        } else {

            velocity = 0.0;
        }

        shooter.setVelocity(velocity);

        return velocity;
    }

    // ==========================================
    // TELEMETRY
    // ==========================================

    private void updateTelemetry(double commandedVelocity) {

        telemetry.addData(
                "TURRET MODE",
                turretManual
                        ? "MANUAL - Left bumper = AUTO"
                        : (autoAlign.isTurretHeld()
                        ? "AUTO (holding still)"
                        : "AUTO")
        );

        telemetry.addData(
                "Turret Emergency Stick",
                "%.2f",
                gamepad2.right_stick_x
        );

        telemetry.addData(
                "Alliance",
                isBlue ? "BLUE" : "RED"
        );

        telemetry.addData(
                "Start Pose Used (X / Y / Heading)",
                "%.2f / %.2f / %.1f",
                startX,
                startY,
                startHeading
        );

        telemetry.addData(
                "Intake",
                intakeOn ? "ON" : "OFF"
        );

        telemetry.addLine("--------------------------------");

        telemetry.addData(
                "Shooter Mode",
                manualShooter
                        ? "MANUAL"
                        : (shooterOn ? "AUTO" : "OFF")
        );

        telemetry.addData(
                "Distance To Goal",
                "%.1f in",
                autoAlign.getTargetDistance()
        );

        telemetry.addData(
                "Equation Says",
                "%.0f",
                ShooterRegression.getVelocity(
                        autoAlign.getTargetDistance()
                )
        );

        telemetry.addData(
                "Shooter Target",
                "%.0f",
                commandedVelocity
        );

        telemetry.addData(
                "Shooter Current",
                "%.0f",
                shooter.getVelocity()
        );

        telemetry.addLine("--------------------------------");

        telemetry.addData(
                "Turret Target",
                autoAlign.getTargetName()
        );

        telemetry.addData(
                "Robot X / Y",
                "%.1f / %.1f",
                autoAlign.getRobotX(),
                autoAlign.getRobotY()
        );

        telemetry.addData(
                "Heading",
                "%.1f",
                autoAlign.getRobotHeading()
        );

        telemetry.addData(
                "Turret Angle",
                "%.1f",
                autoAlign.getTurretAngle()
        );

        telemetry.addData(
                "Turret Servo",
                "%.3f",
                autoAlign.getActualServoPosition()
        );

        telemetry.addData(
                "Turret Clamped",
                autoAlign.isServoClamped()
        );

        telemetry.addLine("--------------------------------");

        telemetry.addData(
                "RELOCALIZATION",
                fusion.getHeadline()
        );

        telemetry.addData(
                "Fusion (Y)",
                fusion.isEnabled() ? "ON" : "OFF"
        );

        telemetry.addData(
                "Last Check Result",
                fusion.getStatus()
        );

        telemetry.addData(
                "Last Correction",
                fusion.getLastCorrectionText()
        );

        telemetry.addData(
                "Blends / Snaps",
                "%s / %s",
                fusion.getBlendCount(),
                fusion.getSnapCount()
        );

        telemetry.addData(
                "Odo vs Limelight (last check)",
                "%.1f in apart, %.1f s ago",
                fusion.getLastError(),
                fusion.getSecondsSinceCheck()
        );

        telemetry.addLine("--------------------------------");

        telemetry.addData(
                "Limelight Pipeline (running / wanted)",
                "%s / %s",
                limelight.getPipeline(),
                LimelightRelocalizer.ALL_TAGS_PIPELINE
        );

        telemetry.addData(
                "Tags Seen / Used For Position",
                "%s / %s",
                limelight.getDetectedTagCount(),
                limelight.getTagCount()
        );

        telemetry.addData(
                "Tag IDs Seen",
                limelight.getDetectedTagIds()
        );

        telemetry.addData(
                "Avg Tag Distance",
                "%.0f in",
                limelight.getAvgTagDistanceInches()
        );

        telemetry.addData(
                "Limelight Status",
                limelight.getStatus()
        );

        telemetry.addData(
                "Limelight X / Y",
                "%.1f / %.1f",
                limelight.getX(),
                limelight.getY()
        );

        telemetry.addData(
                "Limelight Raw X / Y / Yaw",
                "%.1f / %.1f / %.1f",
                limelight.getRawX(),
                limelight.getRawY(),
                limelight.getRawYaw()
        );

        telemetry.addData(
                "Camera Offset Removed (in)",
                "%.1f / %.1f",
                limelight.getCameraOffsetX(),
                limelight.getCameraOffsetY()
        );

        // Compare Limelight position with odometry.
        if (limelight.hasFix()) {

            double errX =
                    limelight.getX() - autoAlign.getRobotX();

            double errY =
                    limelight.getY() - autoAlign.getRobotY();

            double h = Math.toRadians(
                    autoAlign.getRobotHeading()
            );

            double errForward =
                    errX * Math.cos(h) + errY * Math.sin(h);

            double errLeft =
                    -errX * Math.sin(h) + errY * Math.cos(h);

            telemetry.addData(
                    "Limelight minus Odo (field x / y)",
                    "%.1f / %.1f",
                    errX,
                    errY
            );

            telemetry.addData(
                    "Limelight minus Odo (robot fwd / left)",
                    "%.1f / %.1f",
                    errForward,
                    errLeft
            );
        }

        telemetry.addData(
                "Field Turn / Heading Error",
                "%s / %.1f",
                limelight.getQuarterTurns(),
                limelight.getHeadingError()
        );

        telemetry.addData(
                "Limelight Latency",
                "%.1f ms",
                limelight.getLatencyMs()
        );

        telemetry.addLine("--------------------------------");

        telemetry.addData(
                "FL / FR",
                "%.0f / %.0f",
                drivetrain.getFrontLeftVelocity(),
                drivetrain.getFrontRightVelocity()
        );

        telemetry.addData(
                "BL / BR",
                "%.0f / %.0f",
                drivetrain.getBackLeftVelocity(),
                drivetrain.getBackRightVelocity()
        );

        telemetry.update();
    }
}