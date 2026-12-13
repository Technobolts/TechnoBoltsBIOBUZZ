
package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.Auto;

import static android.os.SystemClock.sleep;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import java.util.Timer;

public class AutoRedA {

    private final Follower follower;
    private final Telemetry telemetry;

    private final DcMotorEx turretShooter;
    private final Servo gate;
    private final DcMotor intake;
    double shooterPowerOn = 1100;
    double shooterPowerOff = 0;
    double gateOpen = 0.45;
    double gateClose = 0.6;
    double intakeOn = -1;
    double intakeOff = 0;



    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Constructor
    public AutoRedA(Follower follower, HardwareMap hardwareMap, Telemetry telemetry, DcMotorEx turretShooter, Servo gate, DcMotor intake) {
        this.follower = follower;
        this.telemetry = telemetry;
        this.turretShooter = turretShooter;
        this.gate = gate;
        this.intake = intake;
    }

    // Start autonomous
    public void start() {
        follower.setPose(start);
        buildPaths();
        pathState = PathState.DRIVE_TO_SHOOT;
    }

    // Update autonomous
    public void update() {
        follower.update();
        autonomousPathUpdate();
    }

    // Autonomous path states
    public enum PathState {
        DRIVE_TO_SHOOT,
        SHOOT_TO_PARK,
        DRIVE_TO_PARK,
        DONE
    }
    private void shooterOn(){turretShooter.setVelocity(shooterPowerOn);}
    private void shooterOff(){turretShooter.setPower(shooterPowerOff);}

    private void openGate(){gate.setPosition(gateOpen);}
    private void closeGate(){gate.setPosition(gateClose);}

    private void intakeOn(){intake.setPower(intakeOn);}
    private void intakeOff(){intake.setPower(intakeOff);}



    private PathState pathState;

    // Robot poses

    private final Pose start = poseFactory.of(60, 133, 270);
    private final Pose startToShootPos = poseFactory.of(60, 148, 270);
    private final Pose path1 = poseFactory.of(12, 117, 270);
    private final Pose path1Control1 = poseFactory.of(60.7884, 109.7987, 0);

    // Path declarations
    private Path startToShootPosPath, startPostoParkPath;

    // Build paths
    public void buildPaths() {
        startToShootPosPath = line(start, startToShootPos).linear(start, startToShootPos);

        startPostoParkPath = curve(startToShootPos, path1Control1, path1)
                .linear(startToShootPos, path1);
    }

    // Autonomous state machine
    public void autonomousPathUpdate() {
        switch (pathState) {
            case DRIVE_TO_SHOOT:
                if(!follower.isBusy()) {
                    follower.follow(startToShootPosPath);
                    pathState = AutoRedA.PathState.SHOOT_TO_PARK;
                }
                break;

            case SHOOT_TO_PARK:
                if (!follower.isBusy()) {
                    follower.follow(startPostoParkPath);
                    sleep(7000);
                    shooterOn();
                    sleep(1000);
                    openGate();
                    sleep(1000);
                    intakeOn();
                    sleep(8000);
                    shooterOff();
                    closeGate();
                    intakeOff();
                    pathState = PathState.DRIVE_TO_PARK;
                }
                break;

            case DRIVE_TO_PARK:
                if (!follower.isBusy()) {
                    pathState = PathState.DONE;
                }
                break;

            case DONE:
                break;

            default:
                telemetry.addLine("No State Commanded");
                break;

        }

        telemetry.addData("Path State", pathState);
        telemetry.update();
    }

}
