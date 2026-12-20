package com.mercury1089.reactivepathing;

import static org.junit.jupiter.api.Assertions.assertTrue;

import com.mercury1089.detection.Camera;
import com.pathplanner.lib.path.GoalEndState;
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
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * Second review: robotInTheWay at the region end and in WAITING, with a camera that behaves like
 * the team's LifeCam: it can't see a robot closer than minSeen (center to center) or outside a
 * +-30 degree field of view, and it can drop frames.
 */
public class Review2SafetyTest extends SimulatedRobotTest {
    double minSeen = 1.0; // m, center to center: closer than this the camera loses the robot
    static final double HALF_FOV_DEGREES = 30; // LifeCam HD-3000 is about 60 degrees wide

    double time;
    double dropFrom = -1; // camera sees nothing between these times (dropped frames)
    double dropTo = -1;
    double minDistance;
    double stoppedAtRegionEnd;

    List<Translation2d> whatTheCameraSees() {
        List<Translation2d> seen = new ArrayList<>();
        if (time >= dropFrom && time < dropTo) {
            return seen;
        }
        Pose2d pose = drive.pose;
        for (Translation2d robot : robotsOnField) {
            Translation2d fromUs = robot.minus(pose.getTranslation()).rotateBy(pose.getRotation().unaryMinus());
            boolean inView = Math.abs(fromUs.getAngle().getDegrees()) <= HALF_FOV_DEGREES;
            if (fromUs.getNorm() >= minSeen && inView) {
                seen.add(robot);
            }
        }
        return seen;
    }

    void useRealisticCamera() {
        ReactivePathing.watchForRobots(Camera.simulated(() -> whatTheCameraSees(), () -> List.of()));
    }

    void runAndMeasure(Command command, double maxSeconds) throws InterruptedException {
        CommandScheduler.getInstance().schedule(command);
        time = 0;
        minDistance = Double.POSITIVE_INFINITY;
        stoppedAtRegionEnd = 0;
        while (time < maxSeconds && command.isScheduled()) {
            drive.step(0.02);
            SimHooks.stepTiming(0.02);
            DriverStationSim.notifyNewData();
            DriverStation.refreshData();
            CommandScheduler.getInstance().run();
            time += 0.02;
            for (Translation2d robot : robotsOnField) {
                minDistance = Math.min(minDistance, drive.pose.getTranslation().getDistance(robot));
            }
            boolean still = Math.hypot(drive.speeds.vxMetersPerSecond, drive.speeds.vyMetersPerSecond) < 0.01;
            if (still && drive.pose.getTranslation().getDistance(regionEnd) < 0.3) {
                stoppedAtRegionEnd += 0.02;
            }
        }
    }

    static PathPlannerPath slowStraightPath(double speed) {
        PathPlannerPath path = new PathPlannerPath(
                PathPlannerPath.waypointsFromPoses(new Pose2d(2, 4, Rotation2d.kZero), new Pose2d(8, 4, Rotation2d.kZero)),
                new PathConstraints(speed, 2, 6, 6), null, new GoalEndState(0, Rotation2d.kZero));
        path.name = "test";
        return path;
    }

    // a robot parked right ahead of the region end (path points in the region end at x=4.82, so a
    // robot "in the way" ahead of us is within IN_THE_WAY_METERS = 0.9 m of x=4.82: we stop at
    // x=5.0, so it is always well inside 1 m). the camera sees it on the way in, then loses it
    // because it's too close. the region says wait 3 s
    @Test
    public void review2WaitsTheFullTimeForARobotTooCloseToSee() throws Exception {
        useRealisticCamera();
        robotsOnField.add(new Translation2d(5.6, 4.0));
        runAndMeasure(new ReactivePathCommand(straightPath(), List.of(robotRegion(3.0, Region.Action.CONTINUE, Region.Team.ANY, null))), 20);
        assertTrue(stoppedAtRegionEnd >= 2.9, "waited only " + stoppedAtRegionEnd + " s of 3.0 s for a robot 0.6 m ahead; closest "
                + minDistance + " m");
    }

    // same, but the region diverts after 1 s if the robot is still there. it is still there
    @Test
    public void review2DivertsAroundARobotTooCloseToSee() throws Exception {
        useRealisticCamera();
        robotsOnField.add(new Translation2d(5.6, 4.0));
        runAndMeasure(new ReactivePathCommand(straightPath(), List.of(robotRegion(1.0, Region.Action.DIVERT, Region.Team.ANY, divertPath()))), 25);
        assertTrue(drive.pose.getY() > 6.5, "did not divert: ended at " + drive.pose + ", closest to the parked robot " + minDistance
                + " m, waited " + stoppedAtRegionEnd + " s");
    }

    // divert without waiting, on a slower path (0.5 m/s): the robot is seen when we enter the
    // region, leaves the field of view more than 0.5 s before the region end, and is forgotten
    @Test
    public void review2DivertsAroundARobotThatLeftTheFieldOfView() throws Exception {
        useRealisticCamera();
        robotsOnField.add(new Translation2d(5.3, 3.35)); // 0.81 m from the last region point, below the path
        runAndMeasure(new ReactivePathCommand(slowStraightPath(0.5), List.of(robotRegion(0.0, Region.Action.DIVERT, Region.Team.ANY, divertPath()))),
                40);
        assertTrue(drive.pose.getY() > 6.5, "did not divert: ended at " + drive.pose + ", passed " + minDistance
                + " m (center to center) from the robot");
    }

    // a camera that CAN see close robots (minSeen 0.5 m), a robot 0.85 m from the region end and
    // in view, and the camera drops 0.6 s of frames (6 frames at 10 fps) while we wait. wait 3 s
    @Test
    public void review2KeepsWaitingThroughDroppedFrames() throws Exception {
        useRealisticCamera();
        minSeen = 0.5;
        robotsOnField.add(new Translation2d(5.6, 4.3)); // 0.84 m from the last region point, 27 deg off center at the stop: visible
        dropFrom = 2.8; // the robot reaches the region end about 2.0 s in
        dropTo = 3.4;
        runAndMeasure(new ReactivePathCommand(straightPath(), List.of(robotRegion(3.0, Region.Action.CONTINUE, Region.Team.ANY, null))), 20);
        assertTrue(stoppedAtRegionEnd >= 2.9, "a 0.6 s camera dropout ended a 3 s wait after " + stoppedAtRegionEnd + " s; step "
                + SmartDashboard.getString("Reactive Pathing/Step", "?"));
    }
}
