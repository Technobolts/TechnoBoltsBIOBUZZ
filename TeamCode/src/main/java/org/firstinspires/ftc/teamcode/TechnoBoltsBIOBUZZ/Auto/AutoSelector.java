
package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.Auto;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Auto Selector", group = "Autonomous")
public class AutoSelector extends OpMode {

    enum Alliance { RED, BLUE }
    enum AutoType { A, B }

    private Alliance alliance = Alliance.RED;
    private AutoType autoType = AutoType.A;

    private boolean lastGamepad2X = false;

    private Follower follower;

    private AutoRedA redA;
    private AutoRedB redB;
    private AutoBlueA blueA;
    private AutoBlueB blueB;

    @Override
    public void init() {

        follower = Constants.create(hardwareMap);

        redA = new AutoRedA(follower, hardwareMap, telemetry);
        redB = new AutoRedB(follower, hardwareMap, telemetry);
        blueA = new AutoBlueA(follower, hardwareMap, telemetry);
        blueB = new AutoBlueB(follower, hardwareMap, telemetry);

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
