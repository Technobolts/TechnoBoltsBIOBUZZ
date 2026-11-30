package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Gate Test")
public class GateServo extends LinearOpMode{
    private Servo gate;

    @Override
    public void runOpMode() {

        gate = hardwareMap.get(Servo.class, "gate");

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.a) {
                gate.setPosition(0.45);
            }
            else {
                gate.setPosition(0.8);
            }
        }
    }
}
