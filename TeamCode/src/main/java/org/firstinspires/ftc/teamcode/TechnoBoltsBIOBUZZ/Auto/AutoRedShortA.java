//package org.firstinspires.ftc.teamcode.TechnoBoltsBIOBUZZ.Auto;
//

//import com.pedropathing.api.PoseFactory;
//import com.pedropathing.follower.Follower;
//import com.pedropathing.math.Pose;
//import com.pedropathing.paths.Path;
//import com.qualcomm.robotcore.hardware.HardwareMap;
//
//import org.firstinspires.ftc.robotcore.external.Telemetry;
//
//import static com.pedropathing.api.Paths.curve;
//import static com.pedropathing.api.Paths.line;
//
//public class AutoRedShortA {
//
//    private final Follower follower;
//    private final Telemetry telemetry;
//
//    // Pose factory using degrees
//    private final PoseFactory poseFactory = PoseFactory.degrees();
//
//
//    // Constructor
//    public AutoRedShortA(Follower follower, HardwareMap hardwareMap, Telemetry telemetry) {
//
//        this.follower = follower;
//        this.telemetry = telemetry;
//
//    }
//
//
//    // Start autonomous
//    public void start() {
//
//        follower.setPose(start);
//
//        buildPaths();
//
//        pathState = PathState.SHOOT_TO_PARK;
//
//    }
//
//
//    // Update autonomous
//    public void update() {
//
//        follower.update();
//
//        autonomousPathUpdate();
//
//    }
//
//
//    // Autonomous path states
//    public enum PathState {
//
//        SHOOT_TO_PARK,
//
//        DRIVE_TO_PICK_POLLEN,
//
//        DRIVE_TO_SHOOT_POLLEN1,
//
//        DRIVE_TO_PARK,
//
//        DONE
//
//    }
//
//    private PathState pathState;
//
//
//    // Robot poses
//
//    private final Pose start =
//            poseFactory.of(58.38, 133.8196, 90);
//
//    private final Pose shootPreloadToPickPollen =
//            poseFactory.of(46.5189, 130.3344, 90);
//
//    private final Pose shootPreloadToPickPollenControl1 =
//            poseFactory.of(59, 116.058, 0);
//
//    private final Pose pickPollenToShootPollen1Start =
//            poseFactory.of(46.5189, 130.3344, 90);
//
//    private final Pose pickPollenToShootPollen1 =
//            poseFactory.of(59.4662, 133.7245, 90);
//
//    private final Pose pickPollenToShootPollen1Control1 =
//            poseFactory.of(58.991, 115.9071, 0);
//
//    private final Pose shootPollen1ToParkStart =
//            poseFactory.of(59.4662, 133.7245, 90);
//
//    private final Pose shootPollen1ToPark =
//            poseFactory.of(8.1111, 106.542, 90);
//
//
//    // Path declarations
//
//    private Path shootPreloadToPickPollenPath;
//
//    private Path pickPollenToShootPollen1Path;
//
//    private Path shootPollen1ToParkPath;
//
//
//    // Build paths
//    public void buildPaths() {
//
//        // Path 1: Start to pick pollen
//        shootPreloadToPickPollenPath =
//                curve(
//                        start,
//                        shootPreloadToPickPollenControl1,
//                        shootPreloadToPickPollen
//                ).linear(start, shootPreloadToPickPollen);
//
//
//        // Path 2: Pick pollen to next shooting position
//        pickPollenToShootPollen1Path =
//                curve(
//                        pickPollenToShootPollen1Start,
//                        pickPollenToShootPollen1Control1,
//                        pickPollenToShootPollen1
//                ).linear(
//                        pickPollenToShootPollen1Start,
//                        pickPollenToShootPollen1
//                );
//
//
//        // Path 3: Shooting position to park
//        shootPollen1ToParkPath =
//                line(
//                        shootPollen1ToParkStart,
//                        shootPollen1ToPark
//                ).linear(
//                        shootPollen1ToParkStart,
//                        shootPollen1ToPark
//                );
//
//    }
//
//
//    // Autonomous state machine
//    public void autonomousPathUpdate() {
//
//        switch (pathState) {
//
//            case SHOOT_TO_PARK:
//
//                if (!follower.isBusy()) {
//
//                    follower.follow(shootPreloadToPickPollenPath);
//
//                    pathState = PathState.DRIVE_TO_PICK_POLLEN;
//
//                }
//
//                break;
//
//
//            case DRIVE_TO_PICK_POLLEN:
//
//                if (!follower.isBusy()) {
//
//                    follower.follow(pickPollenToShootPollen1Path);
//
//                    pathState = PathState.DRIVE_TO_SHOOT_POLLEN1;
//
//                }
//
//                break;
//
//
//            case DRIVE_TO_SHOOT_POLLEN1:
//
//                if (!follower.isBusy()) {
//
//                    follower.follow(shootPollen1ToParkPath);
//
//                    pathState = PathState.DRIVE_TO_PARK;
//
//                }
//
//                break;
//
//
//            case DRIVE_TO_PARK:
//
//                if (!follower.isBusy()) {
//
//                    pathState = PathState.DONE;
//
//                }
//
//                break;
//
//
//            case DONE:
//
//                break;
//
//
//            default:
//
//                telemetry.addLine("No State Commanded");
//                break;
//
//        }
//
//    }
//
//}
////1: Shoot preloaded pollen into red side
////2: Pick up the 4 pollen from the flower right next to us
////3: Go to park in human player zone