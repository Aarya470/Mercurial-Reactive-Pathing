package com.mercury1089.reactivepathing;

import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.system.plant.DCMotor;
import org.junit.jupiter.api.Test;

public class ReviewPathToolsTest extends WpilibTest {
    static RobotConfig config() {
        ModuleConfig module = new ModuleConfig(0.048, 4.5, 1.2, DCMotor.getKrakenX60(1).withReduction(6.14), 60, 1);
        return new RobotConfig(50, 6, module, new Translation2d(0.3, 0.3), new Translation2d(0.3, -0.3), new Translation2d(-0.3, 0.3),
                new Translation2d(-0.3, -0.3));
    }

    // cut right before an interior waypoint, at every path-point pos the command could hand it
    @Test
    public void reviewCuttingAtEveryPathPointGivesAFiniteTrajectory() {
        PathPlannerPath path = PathToolsTest.curvyPath();
        StringBuilder bad = new StringBuilder();
        double[] cuts = {0.99, 0.995, 0.999, 0.9999};
        java.util.List<Double> all = new java.util.ArrayList<>();
        for (double c : cuts) all.add(c);
        for (PathPoint p : path.getAllPathPoints()) all.add(p.waypointRelativePos);
        for (double cut : all) {
            PathPlannerPath rest = PathTools.restOfPath(path, cut);
            if (rest == null) continue;
            PathPlannerTrajectory t = rest.generateTrajectory(new ChassisSpeeds(), Rotation2d.kZero, config());
            boolean ok = Double.isFinite(t.getTotalTimeSeconds());
            double maxV = 0;
            for (PathPlannerTrajectoryState s : t.getStates()) {
                if (!Double.isFinite(s.pose.getX()) || !Double.isFinite(s.linearVelocity)) ok = false;
                maxV = Math.max(maxV, Math.abs(s.linearVelocity));
            }
            if (maxV > 3.01) ok = false;
            if (!ok) bad.append(cut).append(" (time ").append(t.getTotalTimeSeconds()).append(", maxV ").append(maxV).append(") ");
        }
        assertTrue(bad.length() == 0, "bad cuts: " + bad);
    }
}
