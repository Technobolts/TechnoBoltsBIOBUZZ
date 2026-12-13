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
//public class AutoRedFullA {
//
//    private final Follower follower;
//    private final Telemetry telemetry;
//
//    private final PoseFactory poseFactory = PoseFactory.degrees().mirrorX(70.75);
//
//    // Constructor
//    public AutoRedFullA(Follower follower, HardwareMap hardwareMap, Telemetry telemetry) {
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
//        DRIVE_TO_SHOOT_POLLEN_A,
//        DRIVE_TO_PICK_POLLEN_B,
//        DRIVE_TO_SHOOT_POLLEN_B,
//        DONE
//    }
//
//    private PathState pathState;
//
//    // Robot poses
//    private final Pose start = poseFactory.of(59.33, 133.8196, 90);
//
//    private final Pose shootPreloadtoPickPollen = poseFactory.of(46.53, 129.33, 90);
//    private final Pose shootPreloadtoPickPollenControl1 = poseFactory.of(59, 116.058, 0);
//
//    private final Pose pickPollentoshootPollenAStart = poseFactory.of(46.5189, 130.3344, 90);
//    private final Pose pickPollentoshootPollenA = poseFactory.of(58.3794, 8.9624, -90);
//    private final Pose pickPollentoshootPollenAControl1 = poseFactory.of(2.6072, 68.6908, 0);
//
//    private final Pose shootPollenAtoPickPollenBStart = poseFactory.of(58.3794, 8.9624, -90);
//    private final Pose shootPollenAtoPickPollenB = poseFactory.of(13.55, 46.68, 180);
//
//    private final Pose pickPollenBtoshootPollenBStart = poseFactory.of(10.0468, 46.915, 180);
//    private final Pose pickPollenBtoshootPollenB = poseFactory.of(58.3881, 8.9647, -90);
//
//    // Path declarations
//    private Path shootPreloadtoPickPollenPath;
//    private Path pickPollentoshootPollenAPath;
//    private Path shootPollenAtoPickPollenBPath;
//    private Path pickPollenBtoshootPollenBPath;
//
//    // Build paths
//    public void buildPaths() {
//
//        shootPreloadtoPickPollenPath = curve(start, shootPreloadtoPickPollenControl1, shootPreloadtoPickPollen).linear(start, shootPreloadtoPickPollen);
//
//        pickPollentoshootPollenAPath = curve(pickPollentoshootPollenAStart, pickPollentoshootPollenAControl1, pickPollentoshootPollenA).linear(pickPollentoshootPollenAStart, pickPollentoshootPollenA);
//
//        shootPollenAtoPickPollenBPath = line(shootPollenAtoPickPollenBStart, shootPollenAtoPickPollenB).linear(shootPollenAtoPickPollenBStart, shootPollenAtoPickPollenB);
//
//        pickPollenBtoshootPollenBPath = line(pickPollenBtoshootPollenBStart, pickPollenBtoshootPollenB).linear(pickPollenBtoshootPollenBStart, pickPollenBtoshootPollenB);
//
//    }
//
//    // Autonomous state machine
//    public void autonomousPathUpdate() {
//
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
//                    follower.follow(pickPollentoshootPollenAPath);
//                    pathState = PathState.DRIVE_TO_SHOOT_POLLEN_A;
//                }
//                break;
//
//            case DRIVE_TO_SHOOT_POLLEN_A:
//                if (!follower.isBusy()) {
//                    follower.follow(shootPollenAtoPickPollenBPath);
//                    pathState = PathState.DRIVE_TO_PICK_POLLEN_B;
//                }
//                break;
//
//            case DRIVE_TO_PICK_POLLEN_B:
//                if (!follower.isBusy()) {
//                    follower.follow(pickPollenBtoshootPollenBPath);
//                    pathState = PathState.DRIVE_TO_SHOOT_POLLEN_B;
//                }
//                break;
//
//            case DRIVE_TO_SHOOT_POLLEN_B:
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
//
//    }
//
//}
//
////1: Shoot preloaded pollen into red side
////2: Pick up 4 pollen from the flower right next to us and go to other side
////3: Shoot 4 into other side
////4: Go to pick up pollen from the flower on the side and come back and shoot
////5: Go to park zone (or don't - not necessary)