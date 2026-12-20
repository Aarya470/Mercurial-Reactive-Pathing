package com.mercury1089.reactivepathing;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.mercury1089.detection.FakeCamera;
import com.mercury1089.detection.Sighting;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import com.pathplanner.lib.path.Waypoint;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;
import org.junit.jupiter.api.Test;

/** Third review (end-to-end simulation findings): sparse path points, ghost robots, cut-off sightings, camera facing. */
public class Review3Test extends SimulatedRobotTest {

    // runs the command and says whether it ever waited for a robot
    boolean runAndSeeIfItWaited(Command command, double maxSeconds) throws InterruptedException {
        CommandScheduler.getInstance().schedule(command);
        boolean waited = false;
        for (double t = 0; t < maxSeconds && command.isScheduled(); t += 0.02) {
            drive.step(0.02);
            SimHooks.stepTiming(0.02);
            DriverStationSim.notifyNewData();
            DriverStation.refreshData();
            CommandScheduler.getInstance().run();
            if (SmartDashboard.getString("Reactive Pathing/Step", "").equals("WAITING")) {
                waited = true;
            }
            Thread.sleep(1);
        }
        return waited;
    }

    void watchWith(Supplier<List<Sighting>> robots) {
        FakeCamera camera = new FakeCamera(robots);
        camera.usePose(() -> drive.pose);
        ReactivePathing.watchForRobots(camera);
    }

    // a sighting of a robot at this field spot, as seen from where we are now
    Sighting seen(Translation2d field, double time, boolean cutOff) {
        Translation2d fromUs = field.minus(drive.pose.getTranslation()).rotateBy(drive.pose.getRotation().unaryMinus());
        return FakeCamera.robot(fromUs, field, time, cutOff);
    }

    // ---------------------------------------------------------------- B: sparse path points

    // the team's straight.path: PathPlanner makes only a few points on a straight path (one inside
    // the 0.4-0.9 region, at x=1.20). a robot 0.72 m past the region end is in the way, but about
    // 1 m from that one point
    @Test
    public void aRobotNearTheRegionsStretchCountsEvenBetweenPathPoints() throws Exception {
        double y = 0.41792771084337454;
        List<Waypoint> waypoints = List.of(
                new Waypoint(null, new Translation2d(0.4239036144578311, y), new Translation2d(1.4239036144578314, y)),
                new Waypoint(new Translation2d(0.7352289156626508, y), new Translation2d(1.7352289156626508, y), null));
        PathPlannerPath path = new PathPlannerPath(waypoints, new PathConstraints(1, 1, 6, 6), null, new GoalEndState(0, Rotation2d.kZero));
        path.name = "test";
        int pointsInRegion = 0;
        for (PathPoint point : path.getAllPathPoints()) {
            if (point.waypointRelativePos >= 0.4 && point.waypointRelativePos <= 0.9) {
                pointsInRegion++;
            }
        }
        assertTrue(pointsInRegion <= 2, "sanity: the path points should be sparse here, found " + pointsInRegion);

        drive.pose = new Pose2d(0.4239036144578311, y, Rotation2d.kZero);
        Translation2d robot = new Translation2d(2.2, y);
        watchWith(() -> List.of(seen(robot, Timer.getFPGATimestamp(), false)));
        Region region = new Region(0.4, 0.9, Region.Trigger.ROBOT, Region.Team.ANY, 1.0, Region.Action.CONTINUE, null, List.of());
        assertTrue(runAndSeeIfItWaited(new ReactivePathCommand(path, List.of(region)), 15), "drove through a robot 0.72 m past the region end");
    }

    @Test
    public void theRegionLineFollowsTheCurveExactly() {
        PathPlannerPath path = PathToolsTest.curvyPath();
        List<Translation2d> line = PathTools.lineAlong(path, 0.25, 1.4, 0.02);
        for (PathPoint point : path.getAllPathPoints()) {
            if (point.waypointRelativePos >= 0.25 && point.waypointRelativePos <= 1.4) {
                double closest = Double.POSITIVE_INFINITY;
                for (int i = 0; i < line.size() - 1; i++) {
                    closest = Math.min(closest, PathTools.distanceToSegment(line.get(i), line.get(i + 1), point.position));
                }
                assertTrue(closest < 0.01, "PathPlanner's point at " + point.waypointRelativePos + " is " + closest + " m off our line");
            }
        }
    }

    // ---------------------------------------------------------------- C: ghost from before the auto

    // the first picture of the auto was taken before the odometry reset, so it puts a robot right in
    // the way where there is none. pictures from before the path started are ignored
    @Test
    public void aPictureTakenBeforeThePathStartedIsIgnored() throws Exception {
        double before = Timer.getFPGATimestamp() - 0.05;
        Translation2d ghost = new Translation2d(5.6, 4.0);
        watchWith(() -> List.of(seen(ghost, before, false)));
        List<Region> regions = List.of(robotRegion(1.5, Region.Action.CONTINUE, Region.Team.ANY, null));
        assertFalse(runAndSeeIfItWaited(new ReactivePathCommand(straightPath(), regions), 20), "waited for a ghost robot");
        assertEndsAt(8, 4);
    }

    // ---------------------------------------------------------------- D: cut off at the bottom of the picture

    // a robot parked 0.78 m from the region's stretch. once we're within 1.3 m the camera only sees its
    // top (cut off), and always says "1.3 m away" however close it really is. that must not slide
    // the remembered robot away from us and out of the way
    @Test
    public void aCutOffSightingDoesNotPushARobotAway() throws Exception {
        Translation2d parked = new Translation2d(5.6, 4.0);
        watchWith(() -> {
            List<Sighting> list = new ArrayList<>();
            double now = Timer.getFPGATimestamp();
            Translation2d here = drive.pose.getTranslation();
            if (here.getDistance(parked) > 1.3) {
                list.add(seen(parked, now, false));
            } else {
                Translation2d direction = parked.minus(here).div(parked.minus(here).getNorm());
                list.add(seen(here.plus(direction.times(1.3)), now, true));
            }
            return list;
        });
        List<Region> regions = List.of(robotRegion(1.0, Region.Action.CONTINUE, Region.Team.ANY, null));
        assertTrue(runAndSeeIfItWaited(new ReactivePathCommand(straightPath(), regions), 20), "a cut-off sighting pushed the robot out of the way");
    }

    // ---------------------------------------------------------------- E: rear or side cameras

    @Test
    public void aRearCameraCanTellARobotBehindUsLeft() {
        Pose2d here = new Pose2d(5, 4, Rotation2d.kZero);
        Translation2d farBehind = new Translation2d(3, 4.1);
        // a camera facing backward: the robot was near the middle of its picture, and still would be
        assertTrue(ReactivePathCommand.isGone(farBehind, 0.0, 2.0, 177.0, here, 1.2, 180.0));
        // a front camera couldn't see there, so it stays
        assertFalse(ReactivePathCommand.isGone(farBehind, 0.0, 2.0, 177.0, here, 1.2, 0.0));
        // a side camera (facing left) and a robot off to the left
        assertTrue(ReactivePathCommand.isGone(new Translation2d(5.1, 6.5), 0.0, 2.5, 88.0, here, 1.2, 90.0));
    }
}
