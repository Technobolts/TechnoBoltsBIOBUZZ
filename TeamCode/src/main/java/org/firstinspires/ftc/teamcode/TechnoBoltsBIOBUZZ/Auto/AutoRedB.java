
package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.Auto;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import static com.pedropathing.api.Paths.curve;

public class AutoRedB {

    private final Follower follower;
    private final Telemetry telemetry;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Constructor
    public AutoRedB(Follower follower, HardwareMap hardwareMap, Telemetry telemetry) {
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
    private final Pose start = poseFactory.of(58.063, 8.8834, 90);
    private final Pose shootPreloadToPark = poseFactory.of(9.9907, 106.4116, 90);
    private final Pose shootPreloadToParkControl1 = poseFactory.of(17.7792, 53.1208, 0);

    // Path declarations
    private Path shootPreloadToParkPath;

    // Build paths
    public void buildPaths() {
        shootPreloadToParkPath = curve(start, shootPreloadToParkControl1, shootPreloadToPark)
                .linear(start, shootPreloadToPark);
    }

    // Autonomous state machine
    public void autonomousPathUpdate() {
        switch (pathState) {

            case DRIVE_START:
                if (!follower.isBusy()) {
                    follower.follow(shootPreloadToParkPath);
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
