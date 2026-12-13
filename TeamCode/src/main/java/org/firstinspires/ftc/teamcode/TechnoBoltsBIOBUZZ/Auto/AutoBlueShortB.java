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
//public class AutoBlueShortB {
//
//    private final Follower follower;
//    private final Telemetry telemetry;
//
//    private final PoseFactory poseFactory = PoseFactory.degrees();
//
//    // Constructor
//    public AutoBlueShortB(Follower follower, HardwareMap hardwareMap, Telemetry telemetry) {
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
//    private final Pose start = poseFactory.of(81.2709, 8.2226, -90);
//
//    private final Pose shootPreloadtoPickPollenA = poseFactory.of(94.2697, 12.5844, -90);
//    private final Pose shootPreloadtoPickPollenAControl1 = poseFactory.of(86.3877, 18.0256, 0);
//
//    private final Pose pickPollenAtoParkStart = poseFactory.of(94.2697, 12.5844, -90);
//    private final Pose pickPollenAtoPark = poseFactory.of(131.6245, 34.7459, -90);
//
//    // Path declarations
//    private Path shootPreloadtoPickPollenAPath;
//    private Path pickPollenAtoParkPath;
//
//    // Build paths
//    public void buildPaths() {
//
//        shootPreloadtoPickPollenAPath = curve(start, shootPreloadtoPickPollenAControl1, shootPreloadtoPickPollenA).linear(start, shootPreloadtoPickPollenA);
//
//        pickPollenAtoParkPath = line(pickPollenAtoParkStart, pickPollenAtoPark).linear(pickPollenAtoParkStart, pickPollenAtoPark);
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
