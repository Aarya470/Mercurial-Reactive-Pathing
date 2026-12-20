package com.mercury1089.reactivepathing;

import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.RotationTarget;
import com.pathplanner.lib.path.PointTowardsZone;
import com.pathplanner.lib.path.ConstraintsZone;
import com.pathplanner.lib.path.EventMarker;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.List;
import org.junit.jupiter.api.Test;

/** Second review: the speed cap in ReactivePathing.limitSpeeds / fastestOf. */
public class Review2SpeedCapTest extends SimulatedRobotTest {

    // what PathConstraints.fromJson makes for a path saved with the "Unlimited" box ticked: the
    // numbers in the file are kept, only the flag says unlimited (PathConstraints.java fromJson)
    static PathPlannerPath unlimitedPathFromGui() {
        PathPlannerPath path = new PathPlannerPath(
                PathPlannerPath.waypointsFromPoses(new Pose2d(2, 4, Rotation2d.kZero), new Pose2d(8, 4, Rotation2d.kZero)),
                new PathConstraints(1.0, 2.0, Math.toRadians(540), Math.toRadians(720), 12.0, true),
                null,
                new GoalEndState(0, Rotation2d.kZero));
        path.name = "test";
        return path;
    }

    @Test
    public void review2UnlimitedPathTrajectoryIsFasterThanTheCap() {
        PathPlannerPath path = unlimitedPathFromGui();
        PathPlannerTrajectory t = path.generateTrajectory(new ChassisSpeeds(), Rotation2d.kZero, ReviewPathToolsTest.config());
        double maxV = 0;
        for (PathPlannerTrajectoryState s : t.getStates()) {
            maxV = Math.max(maxV, s.linearVelocity);
        }
        double cap = ReactivePathing.withRoom(ReactivePathing.fastestOf(path).maxVelocityMPS());
        assertTrue(maxV <= cap, "the unlimited path's trajectory goes " + maxV + " m/s but the drive is capped at " + cap + " m/s");
    }

    // time-based follower: the trajectory runs at robot max, the cap holds the robot to 1.1 m/s,
    // FollowPathCommand ends on time, so the robot stops far short of the end
    @Test
    public void review2UnlimitedPathReachesItsEndTimeBased() throws Exception {
        double time = run(ReactivePathing.followPath(unlimitedPathFromGui()), 20);
        assertTrue(drive.pose.getX() > 7.75, "unlimited path ended at x=" + drive.pose.getX() + " after " + time + " s (end is x=8)");
    }

    @Test
    public void review2UnlimitedPathReachesItsEndByProgress() throws Exception {
        ReactivePathing.followByProgress();
        double time = run(ReactivePathing.followPath(unlimitedPathFromGui()), 20);
        double plain = 6.0 / 4.5;
        assertTrue(time < plain * 3, "unlimited 6 m path took " + time + " s by progress");
    }

    // a rotation-heavy path: is the trajectory's own omega inside withRoom(maxAngularVelocity)?
    @Test
    public void review2RotationHeavyPathStaysInsideTheTurnCap() {
        PathPlannerPath path = new PathPlannerPath(
                PathPlannerPath.waypointsFromPoses(new Pose2d(2, 4, Rotation2d.kZero), new Pose2d(3, 4, Rotation2d.kZero)),
                List.of(new RotationTarget(0.5, Rotation2d.fromDegrees(180))), List.<PointTowardsZone>of(), List.<ConstraintsZone>of(),
                List.<EventMarker>of(), new PathConstraints(3, 3, 1.0, 2.0), null, new GoalEndState(0, Rotation2d.fromDegrees(180)), false);
        PathPlannerTrajectory t = path.generateTrajectory(new ChassisSpeeds(), Rotation2d.kZero, ReviewPathToolsTest.config());
        double maxOmega = 0;
        for (PathPlannerTrajectoryState s : t.getStates()) {
            maxOmega = Math.max(maxOmega, Math.abs(s.fieldSpeeds.omegaRadiansPerSecond));
        }
        double cap = ReactivePathing.withRoom(ReactivePathing.fastestOf(path).maxAngularVelocityRadPerSec());
        assertTrue(maxOmega <= cap, "trajectory turns at " + maxOmega + " rad/s, cap is " + cap);
    }
}
