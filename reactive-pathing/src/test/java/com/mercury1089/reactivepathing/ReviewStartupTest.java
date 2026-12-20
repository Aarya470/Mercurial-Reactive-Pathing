package com.mercury1089.reactivepathing;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.junit.jupiter.api.Test;

/** Review tests: things a team's RobotContainer does at startup. */
public class ReviewStartupTest extends SimulatedRobotTest {

    // README: "swap AutoBuilder.configure(...) for ReactivePathing.configure(...)". configure uses
    // AutoBuilder.configureCustom, which sets pathfindingConfigured = false, so any existing
    // AutoBuilder.pathfindToPose(...) button binding now throws at RobotContainer construction.
    @Test
    public void reviewAutoBuilderPathfindingStillWorksAfterConfigure() {
        assertDoesNotThrow(() -> AutoBuilder.pathfindToPose(new Pose2d(3, 3, Rotation2d.kZero), new PathConstraints(1, 1, 1, 1)));
    }

    // If configure(...) never ran (e.g. RobotConfig.fromGUISettings() threw and was caught), a
    // button binding built in the RobotContainer constructor throws and takes the constructor
    // (and the auto chooser built after it) down with it.
    @Test
    public void reviewButtonCommandsDoNotThrowWhenNotConfigured() {
        ReactivePathing.reset();
        assertDoesNotThrow(() -> ReactivePathing.pathfindToPose(new Pose2d(3, 3, Rotation2d.kZero), new PathConstraints(1, 1, 1, 1)));
    }
}
