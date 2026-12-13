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
//public class AutoRedFullB {
//
//    private final Follower follower;
//    private final Telemetry telemetry;
//
//    private final PoseFactory poseFactory = PoseFactory.degrees();
//
//    // Constructor
//    public AutoRedFullB(Follower follower, HardwareMap hardwareMap, Telemetry telemetry) {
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
//        DRIVE_TO_SHOOT_POLLEN_A,
//        DRIVE_TO_PICK_POLLEN_B,
//        DRIVE_TO_SHOOT_POLLEN_B,
//        DONE
//    }
//
//    private PathState pathState;
//
//    // Robot poses
//    private final Pose start = poseFactory.of(58.3881, 8.9647, -90);
//
//    private final Pose shootPreloadtoPickPollenA = poseFactory.of(13.546, 46.683, 360);
//
//    private final Pose pickPollenAtoShootPollenAStart = poseFactory.of(13.546, 46.683, 360);
//    private final Pose pickPollenAtoShootPollenA = poseFactory.of(59.3339, 133.3456, 90);
//    private final Pose pickPollenAtoShootPollenAControl1 = poseFactory.of(8.2854, 98.1571, 0);
//    private final Pose pickPollenAtoShootPollenAControl2 = poseFactory.of(78.5122, 122.8048, 0);
//
//    private final Pose shootPollenAtoPickPollenBStart = poseFactory.of(59.3339, 133.3456, 90);
//    private final Pose shootPollenAtoPickPollenB = poseFactory.of(46.5276, 129.3269, 90);
//    private final Pose shootPollenAtoPickPollenBControl1 = poseFactory.of(59, 116.06, 0);
//
//    private final Pose pickPollenBtoShootPollenBStart = poseFactory.of(46.5276, 129.3269, 90);
//    private final Pose pickPollenBtoShootPollenB = poseFactory.of(59.33, 133.35, 90);
//    private final Pose pickPollenBtoShootPollenBControl1 = poseFactory.of(58.2889, 116.2895, 0);
//
//    // Path declarations
//    private Path shootPreloadtoPickPollenAPath;
//    private Path pickPollenAtoShootPollenAPath;
//    private Path shootPollenAtoPickPollenBPath;
//    private Path pickPollenBtoShootPollenBPath;
//
//    // Build paths
//    public void buildPaths() {
//
//        shootPreloadtoPickPollenAPath = line(start, shootPreloadtoPickPollenA).linear(start, shootPreloadtoPickPollenA);
//
//        pickPollenAtoShootPollenAPath = curve(pickPollenAtoShootPollenAStart, pickPollenAtoShootPollenAControl1, pickPollenAtoShootPollenAControl2, pickPollenAtoShootPollenA).linear(pickPollenAtoShootPollenAStart, pickPollenAtoShootPollenA);
//
//        shootPollenAtoPickPollenBPath = curve(shootPollenAtoPickPollenBStart, shootPollenAtoPickPollenBControl1, shootPollenAtoPickPollenB).linear(shootPollenAtoPickPollenBStart, shootPollenAtoPickPollenB);
//
//        pickPollenBtoShootPollenBPath = curve(pickPollenBtoShootPollenBStart, pickPollenBtoShootPollenBControl1, pickPollenBtoShootPollenB).linear(pickPollenBtoShootPollenBStart, pickPollenBtoShootPollenB);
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
//                    follower.follow(pickPollenAtoShootPollenAPath);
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
//                    follower.follow(pickPollenBtoShootPollenBPath);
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
//    }
//
//}
