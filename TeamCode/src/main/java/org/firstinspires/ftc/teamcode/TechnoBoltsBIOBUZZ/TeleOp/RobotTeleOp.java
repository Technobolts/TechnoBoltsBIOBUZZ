package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems.MecanumDrivetrain;

@TeleOp
public class RobotTeleOp extends OpMode {

    MecanumDrivetrain drivetrain = new MecanumDrivetrain();

    DcMotor intake = null;

    @Override
    public void init() {
        drivetrain.init(hardwareMap);
        intake = hardwareMap.get(DcMotor.class, "intake");

    }

    @Override
    public void loop() {
        // Left stick: forward/back (y) and strafe (x). Right stick: rotation.
        double x = -gamepad1.left_stick_x;
        double y = -gamepad1.left_stick_y;   // stick up is negative, so invert
        double turn = -gamepad1.right_stick_x;

        drivetrain.drive(x,y,turn);

        if(gamepad1.right_bumper){
            intake.setPower(-1);
        }
        else{
            intake.setPower(0);
        }

        telemetry.addData("FL", drivetrain.getFrontLeftVelocity());
        telemetry.addData("FR", drivetrain.getFrontRightVelocity());
        telemetry.addData("BL", drivetrain.getBackLeftVelocity());
        telemetry.addData("BR", drivetrain.getBackRightVelocity());

        telemetry.update();

    }
}
