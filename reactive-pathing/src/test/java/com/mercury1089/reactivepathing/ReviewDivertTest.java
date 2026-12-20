package com.mercury1089.reactivepathing;

import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import java.util.List;
import java.util.function.Consumer;
import org.junit.jupiter.api.Test;

/** Review tests: divert/pickup paths should respect their own constraints and start rotation. */
public class ReviewDivertTest extends SimulatedRobotTest {

    static PathPlannerPath slowDivert(Translation2d start, Translation2d end, Rotation2d startRot, Rotation2d endRot, double maxV, double maxA) {
        Rotation2d heading = end.minus(start).getAngle();
        return new PathPlannerPath(
                PathPlannerPath.waypointsFromPoses(new Pose2d(start, heading), new Pose2d(end, heading)),
                new PathConstraints(maxV, maxA, Math.PI, Math.PI),
                new IdealStartingState(0, startRot),
                new GoalEndState(0, endRot));
    }

    String step() {
        return SmartDashboard.getString("Reactive Pathing/Step", "");
    }

    /** runs the command, calling the probe every loop. */
    void runWith(Command command, double maxSeconds, Consumer<Double> probe) throws InterruptedException {
        CommandScheduler.getInstance().schedule(command);
        double time = 0;
        while (time < maxSeconds && command.isScheduled()) {
            drive.step(0.02);
            SimHooks.stepTiming(0.02);
            DriverStationSim.notifyNewData();
            DriverStation.refreshData();
            CommandScheduler.getInstance().run();
            time += 0.02;
            probe.accept(time);
            Thread.sleep(1);
        }
    }

    // Divert path 0.2 m/s, 0.2 m/s^2, starting ~0.42 m from where the robot stops at the region end.
    // PathPlanner's PathfindingCommand ends at once when the robot is < 0.5 m from the target, so the
    // follower starts with the robot off the path and the P=5 controller pushes way past 0.2 m/s.
    @Test
    public void reviewDivertNearRegionEndStaysUnderDivertPathSpeed() throws Exception {
        useCameras();
        robotsOnField.add(new Translation2d(4.2, 4.1));
        PathPlannerPath divert = slowDivert(new Translation2d(5.3, 4.3), new Translation2d(5.3, 6.5), Rotation2d.kZero, Rotation2d.kZero, 0.2, 0.2);
        List<Region> regions = List.of(robotRegion(1.0, Region.Action.DIVERT, Region.Team.ANY, divert));
        double[] max = {0};
        runWith(new ReactivePathCommand(straightPath(), regions), 25, (t) -> {
            if (step().equals("DIVERTING")) {
                double v = Math.hypot(drive.speeds.vxMetersPerSecond, drive.speeds.vyMetersPerSecond);
                max[0] = Math.max(max[0], v);
            }
        });
        assertTrue(max[0] <= 0.3, "divert path is limited to 0.2 m/s but robot was commanded " + max[0] + " m/s");
    }

    // Same, but follow-by-progress mode.
    @Test
    public void reviewDivertNearRegionEndStaysUnderDivertPathSpeedByProgress() throws Exception {
        ReactivePathing.followByProgress();
        useCameras();
        robotsOnField.add(new Translation2d(4.2, 4.1));
        PathPlannerPath divert = slowDivert(new Translation2d(5.3, 4.3), new Translation2d(5.3, 6.5), Rotation2d.kZero, Rotation2d.kZero, 0.2, 0.2);
        List<Region> regions = List.of(robotRegion(1.0, Region.Action.DIVERT, Region.Team.ANY, divert));
        double[] max = {0};
        runWith(new ReactivePathCommand(straightPath(), regions), 25, (t) -> {
            if (step().equals("DIVERTING")) {
                double v = Math.hypot(drive.speeds.vxMetersPerSecond, drive.speeds.vyMetersPerSecond);
                max[0] = Math.max(max[0], v);
            }
        });
        assertTrue(max[0] <= 0.3, "divert path is limited to 0.2 m/s but robot was commanded " + max[0] + " m/s");
    }

    // Divert path whose ideal start rotation is 0 deg and end rotation is 180 deg (no rotation
    // targets in between). The pathfinding leg to its start aims at the FIRST rotation target in the
    // path points, which is the goal end rotation, so the robot arrives at the divert start turned 180.
    @Test
    public void reviewRobotArrivesAtDivertStartWithTheDivertStartRotation() throws Exception {
        useCameras();
        robotsOnField.add(new Translation2d(4.2, 4.1));
        Translation2d start = new Translation2d(6.5, 5.5);
        PathPlannerPath divert = slowDivert(start, new Translation2d(6.5, 7.5), Rotation2d.kZero, Rotation2d.k180deg, 2, 2);
        List<Region> regions = List.of(robotRegion(1.0, Region.Action.DIVERT, Region.Team.ANY, divert));
        double[] rotAtStart = {Double.NaN};
        runWith(new ReactivePathCommand(straightPath(), regions), 25, (t) -> {
            if (step().equals("DIVERTING") && Double.isNaN(rotAtStart[0]) && drive.pose.getTranslation().getDistance(start) < 0.15) {
                rotAtStart[0] = drive.pose.getRotation().getDegrees();
            }
        });
        assertTrue(!Double.isNaN(rotAtStart[0]), "never reached divert start");
        assertTrue(Math.abs(rotAtStart[0]) < 30, "divert path starts at 0 deg but robot reached its start at " + rotAtStart[0] + " deg");
    }

    // A drivetrain that can't stop instantly (3 m/s^2), like a real one. Region with no wait time and
    // DIVERT: the robot is still moving ~2 m/s when the divert starts, PathfindingCommand's
    // "stopping distance" v^2/(2*0.2) = 10 m makes it finish at once, and the follower starts far
    // from the divert start.
    @Test
    public void reviewDivertWithoutWaitWhileMovingStaysUnderDivertPathSpeed() throws Exception {
        SimDrive laggy = new SimDrive() {
            ChassisSpeedsHolder actual = new ChassisSpeedsHolder();

            @Override
            void step(double seconds) {
                double maxChange = 3.0 * seconds;
                actual.vx += clamp(speeds.vxMetersPerSecond - actual.vx, maxChange);
                actual.vy += clamp(speeds.vyMetersPerSecond - actual.vy, maxChange);
                actual.w = speeds.omegaRadiansPerSecond;
                pose = pose.exp(new edu.wpi.first.math.geometry.Twist2d(actual.vx * seconds, actual.vy * seconds, actual.w * seconds));
                reported = new edu.wpi.first.math.kinematics.ChassisSpeeds(actual.vx, actual.vy, actual.w);
            }
        };
        drive = laggy;
        ReactivePathing.reset();
        configureWithReportedSpeeds();
        useCameras();
        robotsOnField.add(new Translation2d(4.2, 4.1));
        PathPlannerPath divert = slowDivert(new Translation2d(6.5, 5.5), new Translation2d(6.5, 7.5), Rotation2d.kZero, Rotation2d.kZero, 0.2, 0.2);
        List<Region> regions = List.of(robotRegion(0.0, Region.Action.DIVERT, Region.Team.ANY, divert));
        double[] max = {0};
        runWith(new ReactivePathCommand(straightPath(), regions), 8, (t) -> {
            if (step().equals("DIVERTING")) {
                double v = Math.hypot(drive.speeds.vxMetersPerSecond, drive.speeds.vyMetersPerSecond);
                max[0] = Math.max(max[0], v);
            }
        });
        assertTrue(max[0] <= 0.5, "divert path is limited to 0.2 m/s but robot was commanded " + max[0] + " m/s");
    }

    static double clamp(double v, double m) {
        return Math.max(-m, Math.min(m, v));
    }

    static class ChassisSpeedsHolder {
        double vx, vy, w;
    }

    edu.wpi.first.math.kinematics.ChassisSpeeds reported = new edu.wpi.first.math.kinematics.ChassisSpeeds();

    void configureWithReportedSpeeds() {
        com.pathplanner.lib.config.ModuleConfig module = new com.pathplanner.lib.config.ModuleConfig(0.048, 4.5, 1.2,
                edu.wpi.first.math.system.plant.DCMotor.getKrakenX60(1).withReduction(6.14), 60, 1);
        com.pathplanner.lib.config.RobotConfig config = new com.pathplanner.lib.config.RobotConfig(50, 6, module, new Translation2d(0.3, 0.3),
                new Translation2d(0.3, -0.3), new Translation2d(-0.3, 0.3), new Translation2d(-0.3, -0.3));
        ReactivePathing.configure(() -> drive.pose, (pose) -> drive.pose = pose, () -> reported, (speeds) -> drive.drive(speeds),
                new com.pathplanner.lib.controllers.PPHolonomicDriveController(new com.pathplanner.lib.config.PIDConstants(5, 0, 0),
                        new com.pathplanner.lib.config.PIDConstants(5, 0, 0)),
                config, () -> false, drive);
    }

    // A main path with preventFlipping = true, on red: the regions stay put (flipIfRed checks
    // path.preventFlipping), but the divert path is a separate PathPlannerPath with
    // preventFlipping = false, so PathPlanner flips it to the other side of the field.
    @Test
    public void reviewDivertPathOfANeverFlippedPathIsNotFlippedOnRed() throws Exception {
        ReactivePathing.reset();
        configure(true);
        useCameras();
        robotsOnField.add(new Translation2d(4.2, 4.1));
        PathPlannerPath main = straightPath();
        main.preventFlipping = true;
        List<Region> regions = List.of(robotRegion(1.0, Region.Action.DIVERT, Region.Team.ANY, divertPath()));
        double[] maxX = {0};
        runWith(new ReactivePathCommand(main, regions), 25, (t) -> maxX[0] = Math.max(maxX[0], drive.pose.getX()));
        assertTrue(maxX[0] < 9.0, "never-flipped path diverted to the red side, max x = " + maxX[0] + ", end " + drive.pose);
    }

    // A game piece 0.4 m from the robot: plainPathfindToPose ends at once (< 0.5 m), so the robot
    // never drives onto the piece.
    @Test
    public void reviewPickupDrivesOntoAPieceThatIsClose() throws Exception {
        useCameras();
        // piece-camera sees a piece 0.4 m to the left of where the robot will be when it enters the region
        Region region = new Region(0.2, 0.6, Region.Trigger.GAME_PIECE, Region.Team.ANY, 0, Region.Action.CONTINUE, null,
                List.of(new Translation2d(3.0, 4.2), new Translation2d(4.0, 4.2), new Translation2d(4.0, 4.8), new Translation2d(3.0, 4.8)));
        double[] closest = {Double.POSITIVE_INFINITY};
        Translation2d piece = new Translation2d(3.5, 4.45);
        runWith(new ReactivePathCommand(straightPath(), List.of(region)), 20, (t) -> {
            if (drive.pose.getX() > 3.35 && piecesOnField.isEmpty() && closest[0] == Double.POSITIVE_INFINITY) {
                piecesOnField.add(piece);
            }
            if (!piecesOnField.isEmpty()) {
                closest[0] = Math.min(closest[0], drive.pose.getTranslation().getDistance(piece));
            }
        });
        assertTrue(closest[0] < 0.1, "robot never drove onto the piece, closest " + closest[0]);
    }

    // Follow-by-progress version of the rotation test: there's no join path at all, so the robot
    // starts the divert path still facing the divert path's END rotation.
    @Test
    public void reviewRobotArrivesAtDivertStartWithTheDivertStartRotationByProgress() throws Exception {
        ReactivePathing.followByProgress();
        useCameras();
        robotsOnField.add(new Translation2d(4.2, 4.1));
        Translation2d start = new Translation2d(6.5, 5.5);
        PathPlannerPath divert = slowDivert(start, new Translation2d(6.5, 7.5), Rotation2d.kZero, Rotation2d.k180deg, 2, 2);
        List<Region> regions = List.of(robotRegion(1.0, Region.Action.DIVERT, Region.Team.ANY, divert));
        double[] rotAtStart = {Double.NaN};
        runWith(new ReactivePathCommand(straightPath(), regions), 25, (t) -> {
            if (step().equals("DIVERTING") && Double.isNaN(rotAtStart[0]) && drive.pose.getTranslation().getDistance(start) < 0.15) {
                rotAtStart[0] = drive.pose.getRotation().getDegrees();
            }
        });
        assertTrue(!Double.isNaN(rotAtStart[0]), "never reached divert start");
        assertTrue(Math.abs(rotAtStart[0]) < 30, "divert path starts at 0 deg but robot reached its start at " + rotAtStart[0] + " deg");
    }

    // After a pickup that ends < 0.5 m from the rejoin point, the pathfind back is skipped and the
    // rest of the path starts with the robot off it: P=5 on ~0.4 m error beats the 0.5 m/s limit.
    @Test
    public void reviewRejoinAfterPickupStaysUnderPathSpeed() throws Exception {
        useCameras();
        PathPlannerPath slow = new PathPlannerPath(
                PathPlannerPath.waypointsFromPoses(new Pose2d(2, 4, Rotation2d.kZero), new Pose2d(8, 4, Rotation2d.kZero)),
                new PathConstraints(0.8, 0.8, 6, 6), null, new GoalEndState(0, Rotation2d.kZero));
        slow.name = "test";
        piecesOnField.add(new Translation2d(5.3, 4.35));
        Region region = new Region(0.45, 0.6, Region.Trigger.GAME_PIECE, Region.Team.ANY, 0, Region.Action.CONTINUE, null,
                List.of(new Translation2d(5.0, 4.0), new Translation2d(5.8, 4.0), new Translation2d(5.8, 4.6), new Translation2d(5.0, 4.6)));
        double[] max = {0};
        runWith(new ReactivePathCommand(slow, List.of(region)), 40, (t) -> {
            double v = Math.hypot(drive.speeds.vxMetersPerSecond, drive.speeds.vyMetersPerSecond);
            max[0] = Math.max(max[0], v);
        });
        assertTrue(max[0] <= 0.9, "path is limited to 0.8 m/s but robot was commanded " + max[0] + " m/s");
    }

    // Editor label: "Block timeout (s)". The robot in the way drives away 0.3 s after we stop, but
    // WAITING only looks at the clock, so we sit there for the whole 3 s timeout anyway.
    // (The robot drives off in view of the camera: a robot that just vanishes 0.8 m from us may only
    // have been lost by the camera, so it counts as still there; see Review2SafetyTest.)
    @Test
    public void reviewStopsWaitingWhenTheRobotLeaves() throws Exception {
        useCameras();
        robotsOnField.add(new Translation2d(4.2, 4.1));
        List<Region> regions = List.of(robotRegion(3.0, Region.Action.CONTINUE, Region.Team.ANY, null));
        double[] waitStart = {-1};
        double[] waited = {0};
        runWith(new ReactivePathCommand(straightPath(), regions), 25, (t) -> {
            if (step().equals("WAITING")) {
                if (waitStart[0] < 0) waitStart[0] = t;
                if (t - waitStart[0] > 0.3 && !robotsOnField.isEmpty()) {
                    Translation2d robot = robotsOnField.get(0);
                    robotsOnField.set(0, new Translation2d(robot.getX(), robot.getY() + 0.05)); // 2.5 m/s to the left
                }
                waited[0] = t - waitStart[0];
            }
        });
        assertTrue(waited[0] < 1.5, "robot left after 0.3 s but we waited " + waited[0] + " s");
    }

    // Block timeout 0 ("divert right away"): a robot seen for a moment at the start of the region
    // and gone long before its end still makes us divert, because the latched sawRobot is never
    // re-checked on this branch (the WAITING branch does re-check).
    @Test
    public void reviewDoesNotDivertForARobotThatAlreadyLeft() throws Exception {
        useCameras();
        List<Region> regions = List.of(robotRegion(0.0, Region.Action.DIVERT, Region.Team.ANY, divertPath()));
        runWith(new ReactivePathCommand(straightPath(), regions), 25, (t) -> {
            double x = drive.pose.getX();
            robotsOnField.clear();
            if (x > 3.85 && x < 3.95) robotsOnField.add(new Translation2d(4.2, 4.1));
        });
        assertTrue(drive.pose.getX() > 7.5, "robot left at x=3.95 but we still diverted; ended at " + drive.pose);
    }
}
