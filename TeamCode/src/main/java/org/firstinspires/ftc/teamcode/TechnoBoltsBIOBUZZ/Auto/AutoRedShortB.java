//package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.Auto;
//

//import com.pedropathing.api.PoseFactory;
//import com.pedropathing.follower.Follower;
//import com.pedropathing.math.Pose;
//import com.pedropathing.paths.Path;
//
//import com.qualcomm.robotcore.hardware.HardwareMap;
//
//import org.firstinspires.ftc.robotcore.external.Telemetry;
//
//import static com.pedropathing.api.Paths.line;
//
//public class AutoRedShortB {
//
//    private final Follower follower;
//    private final Telemetry telemetry;
//
//    private final PoseFactory poseFactory = PoseFactory.degrees();
//
//    // Constructor
//    public AutoRedShortB(Follower follower, HardwareMap hardwareMap, Telemetry telemetry) {
//        this.follower = follower;
//        this.telemetry = telemetry;
//    }
//
//    // Start autonomous
//    public void start() {
//        follower.setPose(start);
//        buildPaths();
//        pathState = PathState.SHOOT_TO_PARK;
//    }
//
//    // Update autonomous
//    public void update() {
//        follower.update();
//        autonomousPathUpdate();
//    }
//
//    // Autonomous path states
//    public enum PathState {
//        SHOOT_TO_PARK,
//        DRIVE_TO_PICK_POLLEN,
//        DRIVE_TO_PARK,
//        DONE
//    }
//
//    private PathState pathState;
//
//    // Robot poses
//    private final Pose start = poseFactory.of(58.3881, 8.9647, -90);
//    private final Pose shootPreloadtoPickPollen = poseFactory.of(13.546, 46.683, 360);
//    private final Pose shootPollenAtoPickPollenBStart = poseFactory.of(13.546, 46.683, 360);
//    private final Pose pickPollentoPark = poseFactory.of(9.5728, 106.6436, 360);
//
//    // Path declarations
//    private Path shootPreloadtoPickPollenPath;
//    private Path pickPollentoParkPath;
//
//    // Build paths
//    public void buildPaths() {
//        shootPreloadtoPickPollenPath = line(start, shootPreloadtoPickPollen).linear(start, shootPreloadtoPickPollen);
//        pickPollentoParkPath = line(shootPollenAtoPickPollenBStart, pickPollentoPark).linear(shootPollenAtoPickPollenBStart, pickPollentoPark);
//    }
//
//    // Autonomous state machine
//    public void autonomousPathUpdate() {
//        switch (pathState) {
//
//            case SHOOT_TO_PARK:
//                if (!follower.isBusy()) {
//                    follower.follow(shootPreloadtoPickPollenPath);
//                    pathState = PathState.DRIVE_TO_PICK_POLLEN;
//                }
//                break;
//
//            case DRIVE_TO_PICK_POLLEN:
//                if (!follower.isBusy()) {
//                    follower.follow(pickPollentoParkPath);
//                    pathState = PathState.DRIVE_TO_PARK;
//                }
//                break;
//
//            case DRIVE_TO_PARK:
//                if (!follower.isBusy()) {
//                    pathState = PathState.DONE;
//                }
//                break;
//
//            case DONE:
//                break;
//
//            default:
//                telemetry.addLine("No State Commanded");
//                break;
//
//        }
//
//        telemetry.addData("Path State", pathState);
//        telemetry.update();
//    }
//
//}
