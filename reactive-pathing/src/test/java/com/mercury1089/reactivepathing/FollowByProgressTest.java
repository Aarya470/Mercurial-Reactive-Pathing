package com.mercury1089.reactivepathing;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.path.EventMarker;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import java.util.List;
import org.junit.jupiter.api.Test;

public class FollowByProgressTest extends SimulatedRobotTest {
    double markerX;

    double distanceToEnd() {
        return drive.pose.getTranslation().getDistance(new Translation2d(8, 4));
    }

    PathPlannerPath pathWithMarker() {
        EventMarker marker = new EventMarker("halfway", 1.0, -1.0, new InstantCommand(() -> markerX = drive.pose.getX()));
        PathPlannerPath path = new PathPlannerPath(
                PathPlannerPath.waypointsFromPoses(new Pose2d(2, 4, Rotation2d.kZero), new Pose2d(5, 4, Rotation2d.kZero), new Pose2d(8, 4, Rotation2d.kZero)),
                List.of(), List.of(), List.of(), List.of(marker), new PathConstraints(2, 2, 6, 6), null, new GoalEndState(0, Rotation2d.kZero), false);
        path.name = "marker test";
        return path;
    }

    double runWithBump(Command command, double bumpAt, double bumpMeters) throws InterruptedException {
        CommandScheduler.getInstance().schedule(command);
        double time = 0;
        boolean bumped = false;
        while (time < 20 && command.isScheduled()) {
            drive.step(0.02);
            SimHooks.stepTiming(0.02);
            DriverStationSim.notifyNewData();
            DriverStation.refreshData();
            CommandScheduler.getInstance().run();
            time += 0.02;
            if (!bumped && time >= bumpAt) {
                drive.pose = new Pose2d(drive.pose.getX() - bumpMeters, drive.pose.getY() + 0.3, drive.pose.getRotation());
                bumped = true;
            }
            Thread.sleep(1);
        }
        return time;
    }

    @Test
    public void theOptionPicksTheFollower() {
        assertTrue(ReactivePathing.followPath(straightPath()) instanceof com.pathplanner.lib.commands.FollowPathCommand);
        ReactivePathing.followByProgress();
        assertTrue(ReactivePathing.followPath(straightPath()) instanceof FollowPathByProgressCommand);
        ReactivePathing.followByTime();
        assertTrue(ReactivePathing.followPath(straightPath()) instanceof com.pathplanner.lib.commands.FollowPathCommand);
    }

    @Test
    public void aRobotThatKeepsUpEndsAtTheEndInAboutTheSameTime() throws Exception {
        double timeBased = run(ReactivePathing.followPath(straightPath()), 20);
        drive.pose = new Pose2d(2, 4, Rotation2d.kZero);

        ReactivePathing.followByProgress();
        double byProgress = run(ReactivePathing.followPath(straightPath()), 20);
        assertTrue(distanceToEnd() <= 0.05, "ended " + distanceToEnd() + " m from the end");
        assertEquals(timeBased, byProgress, 0.5);
    }

    @Test
    public void aSlowRobotStillGetsToTheEnd() throws Exception {
        drive.speedScale = 0.3;
        run(ReactivePathing.followPath(straightPath()), 20);
        double timeBasedMiss = distanceToEnd();
        drive.pose = new Pose2d(2, 4, Rotation2d.kZero);

        ReactivePathing.followByProgress();
        run(ReactivePathing.followPath(straightPath()), 20);
        System.out.printf("slow robot: by time ended %.2f m short, by progress %.3f m%n", timeBasedMiss, distanceToEnd());
        assertTrue(timeBasedMiss > 0.2, "by time should end short, ended " + timeBasedMiss + " m away");
        assertTrue(distanceToEnd() <= 0.05, "by progress ended " + distanceToEnd() + " m from the end");
    }

    @Test
    public void aBumpedRobotCarriesOnFromWhereItIs() throws Exception {
        ReactivePathing.followByProgress();
        runWithBump(ReactivePathing.followPath(straightPath()), 1.5, 1.0);
        assertTrue(distanceToEnd() <= 0.05, "ended " + distanceToEnd() + " m from the end");
    }

    @Test
    public void markersRunWhenTheRobotPassesThem() throws Exception {
        drive.speedScale = 0.3;
        markerX = -1;
        run(ReactivePathing.followPath(pathWithMarker()), 25);
        double timeBasedX = markerX;
        drive.pose = new Pose2d(2, 4, Rotation2d.kZero);

        ReactivePathing.followByProgress();
        markerX = -1;
        run(ReactivePathing.followPath(pathWithMarker()), 25);
        System.out.printf("marker at x=5: by time it ran at x=%.2f, by progress at x=%.2f%n", timeBasedX, markerX);
        assertEquals(5.0, markerX, 0.15);
        assertTrue(timeBasedX < 4.6, "by time the marker ran at x=" + timeBasedX);
    }

    @Test
    public void aPinnedRobotGivesUpInsteadOfFreezingTheAuto() throws Exception {
        ReactivePathing.followByProgress(0.05, 3.0, 2.0);
        drive.speedScale = 0.0;
        Command follow = ReactivePathing.followPath(straightPath());
        double time = run(follow, 20);
        assertTrue(!follow.isScheduled(), "never ended");
        assertTrue(time < 10, "took " + time + " s");
    }

    @Test
    public void onRedItEndsAtTheFlippedEnd() throws Exception {
        ReactivePathing.reset();
        configure(true);
        ReactivePathing.followByProgress();
        Translation2d start = FlippingUtil.flipFieldPosition(new Translation2d(2, 4));
        drive.pose = new Pose2d(start, Rotation2d.k180deg);
        run(ReactivePathing.followPath(straightPath()), 20);
        Translation2d end = FlippingUtil.flipFieldPosition(new Translation2d(8, 4));
        assertTrue(drive.pose.getTranslation().getDistance(end) <= 0.05, "ended at " + drive.pose);
    }

    @Test
    public void regionsWorkTheSameWay() throws Exception {
        ReactivePathing.followByProgress();
        useCameras();
        robotsOnField.add(new Translation2d(4.2, 4.1));
        List<Region> regions = List.of(robotRegion(1.5, Region.Action.CONTINUE, Region.Team.ANY, null));
        run(new ReactivePathCommand(straightPath(), regions), 20);
        assertTrue(distanceToEnd() <= 0.05, "ended " + distanceToEnd() + " m from the end");
        assertTrue(timeStoppedInRegion >= 1.4, "stopped " + timeStoppedInRegion + " s at the region end");
    }

    @Test
    public void divertingWorksTheSameWay() throws Exception {
        ReactivePathing.followByProgress();
        useCameras();
        robotsOnField.add(new Translation2d(4.2, 4.1));
        List<Region> regions = List.of(robotRegion(1.0, Region.Action.DIVERT, Region.Team.ANY, divertPath()));
        run(new ReactivePathCommand(straightPath(), regions), 25);
        assertTrue(drive.pose.getTranslation().getDistance(new Translation2d(5.5, 7)) <= 0.05, "ended at " + drive.pose);
    }
}
