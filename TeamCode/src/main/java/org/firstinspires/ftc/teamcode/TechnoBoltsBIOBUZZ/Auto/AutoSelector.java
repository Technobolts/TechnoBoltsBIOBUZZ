package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.Auto;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Auto Selector", group = "Autonomous")
public class AutoSelector extends OpMode {

    enum Alliance { RED, BLUE }
    enum AutoType { A, B }

    private Alliance alliance = Alliance.RED;
    private AutoType autoType = AutoType.A;

    private DcMotorEx turretShooter;
    private Servo gate;
    private DcMotor intake;


    private boolean lastGamepad2X = false;

    private Follower follower;

    private AutoRedA redA;
    private AutoRedB redB;
    private AutoBlueA blueA;
    private AutoBlueB blueB;
    double P = 300;
    double F = 17;

    @Override
    public void init() {

        follower = Constants.create(hardwareMap);
        turretShooter = hardwareMap.get(DcMotorEx.class,"turretShooter");
        gate = hardwareMap.get(Servo.class,"gate");
        intake = hardwareMap.get(DcMotor.class, "intake");
        turretShooter.setDirection(DcMotorSimple.Direction.REVERSE);
        turretShooter.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, 0, 0, F));

        redA = new AutoRedA(follower, hardwareMap, telemetry, turretShooter, gate, intake);
        redB = new AutoRedB(follower, hardwareMap, telemetry, turretShooter, gate, intake);
        blueA = new AutoBlueA(follower, hardwareMap, telemetry, turretShooter, gate, intake);
        blueB = new AutoBlueB(follower, hardwareMap, telemetry, turretShooter, gate, intake);

    }

    @Override
    public void init_loop() {

        telemetry.addLine("=== AUTO SELECTION ===");
        telemetry.addLine("Press X to TOGGLE Alliance (RED / BLUE)");
        telemetry.addLine("Press A: Auto A | Press B: Auto B");

        if (gamepad2.x && !lastGamepad2X) {
            alliance = (alliance == Alliance.RED) ? Alliance.BLUE : Alliance.RED;
        }

        lastGamepad2X = gamepad2.x;

        if (gamepad2.a) autoType = AutoType.A;
        if (gamepad2.b) autoType = AutoType.B;

        telemetry.addData("Selected Alliance", alliance);
        telemetry.addData("Selected Auto", autoType);
        telemetry.update();

    }

    @Override
    public void start() {

        if (alliance == Alliance.RED) {
            if (autoType == AutoType.A) redA.start();
            else redB.start();
        } else {
            if (autoType == AutoType.A) blueA.start();
            else blueB.start();
        }

    }

    @Override
    public void loop() {

        if (alliance == Alliance.RED) {
            if (autoType == AutoType.A) redA.update();
            else redB.update();
        } else {
            if (autoType == AutoType.A) blueA.update();
            else blueB.update();
        }

    }

}
