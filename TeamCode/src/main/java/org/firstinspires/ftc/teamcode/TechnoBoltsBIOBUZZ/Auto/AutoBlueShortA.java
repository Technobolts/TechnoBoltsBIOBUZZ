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
//import static com.pedropathing.api.Paths.curve;
//import static com.pedropathing.api.Paths.line;
//
//public class AutoBlueShortA {
//
//    private final Follower follower;
//    private final Telemetry telemetry;
//
//    private final PoseFactory poseFactory = PoseFactory.degrees();
//
//    // Constructor
//    public AutoBlueShortA(Follower follower, HardwareMap hardwareMap, Telemetry telemetry) {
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
//        DRIVE_TO_PICK_POLLEN_A,
//        DRIVE_TO_PARK,
//        DONE
//    }
//
//    private PathState pathState;
//
//    // Robot poses
//    private final Pose start = poseFactory.of(84.2231, 132.7476, 90);
//
//    private final Pose shootPreloadtoPickPollenA = poseFactory.of(129.685, 95.094, 360);
//
//    private final Pose pickPollenAtoParkStart = poseFactory.of(129.685, 95.094, 360);
//    private final Pose pickPollenAtoPark = poseFactory.of(131.6245, 34.7459, 360);
//    private final Pose pickPollenAtoParkControl1 = poseFactory.of(109.9034, 67.8267, 0);
//
//    // Path declarations
//    private Path shootPreloadtoPickPollenAPath;
//    private Path pickPollenAtoParkPath;
//
//    // Build paths
//    public void buildPaths() {
//
//        shootPreloadtoPickPollenAPath = line(start, shootPreloadtoPickPollenA).linear(start, shootPreloadtoPickPollenA);
//
//        pickPollenAtoParkPath = curve(pickPollenAtoParkStart, pickPollenAtoParkControl1, pickPollenAtoPark).linear(pickPollenAtoParkStart, pickPollenAtoPark);
//
//    }
//
//    // Autonomous state machine
//    public void autonomousPathUpdate() {
//        switch (pathState) {
//
//            case SHOOT_TO_PARK:
//                if (!follower.isBusy()) {
//                    follower.follow(shootPreloadtoPickPollenAPath);
//                    pathState = PathState.DRIVE_TO_PICK_POLLEN_A;
//                }
//                break;
//
//            case DRIVE_TO_PICK_POLLEN_A:
//                if (!follower.isBusy()) {
//                    follower.follow(pickPollenAtoParkPath);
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
