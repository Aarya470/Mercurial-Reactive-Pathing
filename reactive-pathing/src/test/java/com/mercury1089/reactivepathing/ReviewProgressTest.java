package com.mercury1089.reactivepathing;

import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.junit.jupiter.api.Test;

/** Review tests for follow-by-progress end conditions and speed. */
public class ReviewProgressTest extends SimulatedRobotTest {

    static PathPlannerPath path(double endVel, double maxV, double maxA) {
        PathPlannerPath p = new PathPlannerPath(
                PathPlannerPath.waypointsFromPoses(new Pose2d(2, 4, Rotation2d.kZero), new Pose2d(5, 5.5, Rotation2d.fromDegrees(60)),
                        new Pose2d(7, 6, Rotation2d.kZero)),
                new PathConstraints(maxV, maxA, 6, 6), new IdealStartingState(0, Rotation2d.kZero), new GoalEndState(endVel, Rotation2d.kZero));
        p.name = "test";
        return p;
    }

    @Test
    public void reviewPathEndingWhileMovingFinishes() throws Exception {
        ReactivePathing.followByProgress();
        double t = run(ReactivePathing.followPath(path(1.0, 2, 2)), 20);
        assertTrue(t < 19, "path with end speed 1 m/s never finished; robot at " + drive.pose);
        assertTrue(drive.pose.getX() < 7.6, "drove past the end: " + drive.pose);
    }

    @Test
    public void reviewSlowRobotPathEndingWhileMovingFinishes() throws Exception {
        ReactivePathing.followByProgress();
        drive.speedScale = 0.6;
        double t = run(ReactivePathing.followPath(path(1.0, 2, 2)), 30);
        assertTrue(t < 29, "path with end speed 1 m/s never finished; robot at " + drive.pose);
        assertTrue(drive.pose.getX() < 7.6, "drove past the end: " + drive.pose);
    }

    // speed never goes over the path's constraint when the robot starts on the path
    @Test
    public void reviewSlowPathStaysUnderItsConstraint() throws Exception {
        ReactivePathing.followByProgress();
        double[] max = {0};
        PathPlannerPath p = path(0, 0.2, 0.2);
        edu.wpi.first.wpilibj2.command.Command c = ReactivePathing.followPath(p);
        edu.wpi.first.wpilibj2.command.CommandScheduler.getInstance().schedule(c);
        for (int i = 0; i < 4000 && c.isScheduled(); i++) {
            drive.step(0.02);
            edu.wpi.first.wpilibj.simulation.SimHooks.stepTiming(0.02);
            edu.wpi.first.wpilibj2.command.CommandScheduler.getInstance().run();
            max[0] = Math.max(max[0], Math.hypot(drive.speeds.vxMetersPerSecond, drive.speeds.vyMetersPerSecond));
        }
        assertTrue(max[0] <= 0.25, "0.2 m/s path commanded " + max[0]);
    }
}
