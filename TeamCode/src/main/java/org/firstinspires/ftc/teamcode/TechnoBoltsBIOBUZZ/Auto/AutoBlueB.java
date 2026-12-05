package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.Auto;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

public class AutoBlueB {

    private final Follower follower;
    private final Telemetry telemetry;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Constructor
    public AutoBlueB(Follower follower, HardwareMap hardwareMap, Telemetry telemetry) {
        this.follower = follower;
        this.telemetry = telemetry;
    }

    // Start autonomous
    public void start() {
        follower.setPose(start);
        buildPaths();
        pathState = PathState.DRIVE_START;
    }

    // Update autonomous
    public void update() {
        follower.update();
        autonomousPathUpdate();
    }

    // Autonomous path states
    public enum PathState {
        DRIVE_START,
        DRIVE_TO_PARK,
        DONE
    }

    private PathState pathState;

    // Robot poses

    private final Pose start = poseFactory.of(82, 8.0, 90);
    private final Pose path1 = poseFactory.of(125.0608, 24.4349, 90);
    private final Pose path1Control1 = poseFactory.of(78.2622, 26.2282, 0);

    // Path declarations
    private Path startPostoParkPath;

    // Build paths
    public void buildPaths() {
        startPostoParkPath = curve(start, path1Control1, path1)
                .linear(start, path1);
    }

    // Autonomous state machine
    public void autonomousPathUpdate() {
        switch (pathState) {

            case DRIVE_START:
                if (!follower.isBusy()) {
                    follower.follow(startPostoParkPath);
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
