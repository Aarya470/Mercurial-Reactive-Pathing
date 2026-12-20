package com.mercury1089.reactivepathing;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.mercury1089.detection.Camera;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import java.io.File;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Independent review: adversarial tests. */
public class TeleopEdgeCaseTest extends SimulatedRobotTest {
    static final PathConstraints C = new PathConstraints(2, 2, 6, 6);
    double stick;
    double closestToRobot;
    final List<ChassisSpeeds> outputs = new ArrayList<>();

    @BeforeEach
    public void teleop() {
        DriverStationSim.setAutonomous(false);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        stick = 0;
        closestToRobot = Double.POSITIVE_INFINITY;
    }

    void red() {
        DriverStationSim.setAllianceStationId(AllianceStationID.Red1);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        ReactivePathing.reset();
        configure(true);
    }

    void loop() {
        drive.step(0.02);
        SimHooks.stepTiming(0.02);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        CommandScheduler.getInstance().run();
        try {
            Thread.sleep(1);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
        for (Translation2d robot : robotsOnField) {
            closestToRobot = Math.min(closestToRobot, drive.pose.getTranslation().getDistance(robot));
        }
    }

    double runFor(Command command, double maxSeconds) throws InterruptedException {
        CommandScheduler.getInstance().schedule(command);
        double time = 0;
        while (time < maxSeconds && command.isScheduled()) {
            loop();
            time += 0.02;
            Thread.sleep(1);
        }
        return time;
    }

    void watchRobots() {
        ReactivePathing.watchForRobots(Camera.simulated(() -> robotsOnField, () -> List.of()));
    }

    static void parkPathfinder() throws InterruptedException {
        Pathfinding.ensureInitialized();
        Pathfinding.setDynamicObstacles(List.of(), new Translation2d(14, 7));
        Pathfinding.setStartPosition(new Translation2d(14, 7.5));
        Pathfinding.setGoalPosition(new Translation2d(15.5, 7.5));
        for (int i = 0; i < 2000 && !Pathfinding.isNewPathAvailable(); i++) Thread.sleep(1);
        Pathfinding.getCurrentPath(C, new GoalEndState(0, Rotation2d.kZero));
    }

    /**
     * A robot 1.05 m in front of the goal is outside the "on the goal" square, so it is made an
     * obstacle. Its box's grid cells include the goal's cell (LocalADStar floors to 0.2 m cells), and
     * the goal was set BEFORE the obstacles, so it isn't moved to a free cell: A* finds nothing and
     * LocalADStar falls back to a straight line through the robot.
     */
    @Test
    public void robotJustOutsideTheGoalSquare() throws Exception {
        parkPathfinder();
        watchRobots();
        robotsOnField.add(new Translation2d(7.05, 4));
        double time = runFor(ReactivePathing.pathfindToPose(new Pose2d(8.1, 4, Rotation2d.kZero), C), 15);
        assertTrue(time < 15, "never got there");
        assertTrue(closestToRobot > 0.85, "came within " + closestToRobot + " m of the robot");
    }

    /** Same, red alliance, pathfindToPoseFlipped. */
    @Test
    public void robotJustOutsideTheGoalSquareRed() throws Exception {
        red();
        parkPathfinder();
        watchRobots();
        drive.pose = FlippingUtil.flipFieldPose(new Pose2d(2, 4, Rotation2d.kZero));
        Translation2d goalBlue = new Translation2d(8.1, 4);
        Translation2d goal = FlippingUtil.flipFieldPosition(goalBlue);
        robotsOnField.add(new Translation2d(goal.getX() + 1.05, goal.getY()));
        double time = runFor(ReactivePathing.pathfindToPoseFlipped(new Pose2d(goalBlue, Rotation2d.kZero), C), 15);
        assertTrue(time < 15, "never got there");
        assertEquals(goal.getX(), drive.pose.getX(), 0.3);
        assertTrue(closestToRobot > 0.85, "came within " + closestToRobot + " m of the robot");
    }

    /** A robot 1.05 m from US (start cell inside its box). */
    @Test
    public void robotJustOutsideOurSquare() throws Exception {
        parkPathfinder();
        watchRobots();
        robotsOnField.add(new Translation2d(3.05, 4));
        double time = runFor(ReactivePathing.pathfindToPose(new Pose2d(8, 4, Rotation2d.kZero), C), 15);
        assertTrue(time < 15, "never got there");
        assertEquals(8, drive.pose.getX(), 0.3);
        assertTrue(closestToRobot > 0.85, "came within " + closestToRobot + " m of the robot");
    }

    /** Control: the plain case after parking the pathfinder (robot in the middle). */
    @Test
    public void robotInTheMiddleAfterParking() throws Exception {
        parkPathfinder();
        watchRobots();
        robotsOnField.add(new Translation2d(5, 4));
        double time = runFor(ReactivePathing.pathfindToPose(new Pose2d(8, 4, Rotation2d.kZero), C), 15);
        assertTrue(time < 15);
        assertTrue(closestToRobot > 0.85, "came within " + closestToRobot + " m of the robot");
    }

    /** Red alliance: robot in the middle of the flipped route. */
    @Test
    public void redAllianceAvoidsTheRobot() throws Exception {
        red();
        parkPathfinder();
        watchRobots();
        drive.pose = FlippingUtil.flipFieldPose(new Pose2d(2, 4, Rotation2d.kZero));
        robotsOnField.add(FlippingUtil.flipFieldPosition(new Translation2d(5, 4)));
        double time = runFor(ReactivePathing.pathfindToPoseFlipped(new Pose2d(8, 4, Rotation2d.kZero), C), 15);
        assertTrue(time < 15);
        Translation2d goal = FlippingUtil.flipFieldPosition(new Translation2d(8, 4));
        assertEquals(goal.getX(), drive.pose.getX(), 0.3);
        assertEquals(goal.getY(), drive.pose.getY(), 0.3);
        assertTrue(closestToRobot > 0.85, "came within " + closestToRobot + " m of the robot");
    }

    @Test
    public void switchingButtonsLeavesNoStaleObstacles() throws Exception {
        TeleopTest.ListeningPathfinder p = new TeleopTest.ListeningPathfinder();
        Pathfinding.ensureInitialized();
        var f = Pathfinding.class.getDeclaredField("pathfinder");
        f.setAccessible(true);
        Object real = f.get(null);
        Pathfinding.setPathfinder(p);
        try {
            watchRobots();
            robotsOnField.add(new Translation2d(5, 4));
            Command a = ReactivePathing.pathfindToPose(new Pose2d(8, 4, Rotation2d.kZero), C);
            Command b = ReactivePathing.pathfindToPose(new Pose2d(8, 6, Rotation2d.kZero), C);
            CommandScheduler.getInstance().schedule(a);
            for (int i = 0; i < 5; i++) loop();
            CommandScheduler.getInstance().schedule(b);
            for (int i = 0; i < 5; i++) loop();
            assertFalse(a.isScheduled());
            assertEquals(1, p.sent.get(p.sent.size() - 1).size(), "b should have the robot");
            robotsOnField.clear();
            CommandScheduler.getInstance().cancel(b);
            assertTrue(p.sent.get(p.sent.size() - 1).isEmpty(), "obstacles left after b");
            robotsOnField.add(new Translation2d(5, 4));
            CommandScheduler.getInstance().schedule(a);
            loop();
            robotsOnField.clear();
            for (int i = 0; i < 50; i++) loop();
            CommandScheduler.getInstance().cancel(a);
            assertTrue(p.sent.get(p.sent.size() - 1).isEmpty());
        } finally {
            Pathfinding.setPathfinder((com.pathplanner.lib.pathfinding.Pathfinder) real);
        }
    }

    /** In auto, a user's pathfindToPose(...) cut short by .until/.withTimeout now outputs a stop. */
    @Test
    public void inAutoCutShortNowStops() throws Exception {
        DriverStationSim.setAutonomous(true);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        Command go = ReactivePathing.pathfindToPose(new Pose2d(8, 4, Rotation2d.kZero), C).withTimeout(1.5);
        CommandScheduler.getInstance().schedule(go);
        for (int i = 0; i < 74; i++) loop();
        assertTrue(Math.abs(drive.speeds.vxMetersPerSecond) > 0.2, "driving");
        for (int i = 0; i < 3 && go.isScheduled(); i++) loop();
        assertFalse(go.isScheduled());
        System.out.println("REVIEW auto cut-short final vx = " + drive.speeds.vxMetersPerSecond);
    }

    /** endSpeed > 0 into a follow in auto: not stopped in between. */
    @Test
    public void endSpeedIsKeptWhenFinishingNormally() throws Exception {
        DriverStationSim.setAutonomous(true);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        double[] atHandoff = {Double.NaN};
        Command go =
                ReactivePathing.pathfindToPose(new Pose2d(6, 4, Rotation2d.kZero), C, 1.0)
                        .andThen(Commands.runOnce(() -> atHandoff[0] = drive.speeds.vxMetersPerSecond));
        runFor(go, 10);
        assertTrue(atHandoff[0] > 0.5, "speed at handoff " + atHandoff[0]);
    }

    @Test
    public void takeOverThenPressAgainWithStickStillPushed() throws Exception {
        ReactivePathing.stopWhenDriverMoves(() -> stick);
        Command go = ReactivePathing.pathfindToPose(new Pose2d(8, 4, Rotation2d.kZero), C);
        CommandScheduler.getInstance().schedule(go);
        for (int i = 0; i < 20; i++) loop();
        stick = 0.9;
        loop();
        assertFalse(go.isScheduled());
        CommandScheduler.getInstance().schedule(go);
        for (int i = 0; i < 10; i++) loop();
        assertTrue(go.isScheduled(), "must not end at once");
        stick = 0;
        loop();
        stick = 0.2;
        loop();
        assertFalse(go.isScheduled());
    }

    @Test
    public void overrideWorksInsideAComposition() throws Exception {
        ReactivePathing.stopWhenDriverMoves(() -> stick);
        boolean[] after = {false};
        Command go =
                ReactivePathing.pathfindToPose(new Pose2d(8, 4, Rotation2d.kZero), C)
                        .andThen(Commands.runOnce(() -> after[0] = true));
        CommandScheduler.getInstance().schedule(go);
        for (int i = 0; i < 20; i++) loop();
        stick = 0.9;
        loop();
        loop();
        System.out.println("REVIEW composition after takeover: next step ran = " + after[0] + ", sequence scheduled = " + go.isScheduled());
    }

    @Test
    public void pickUpTakeOver() throws Exception {
        ReactivePathing.stopWhenDriverMoves(() -> stick);
        ReactivePathing.pickUpGamePieces(
                Camera.simulated(() -> List.of(), () -> piecesOnField),
                () -> Commands.run(() -> intakeRan = true, intake),
                () -> false);
        piecesOnField.add(new Translation2d(5, 4));
        Command go = ReactivePathing.pickUpClosestGamePiece(2.0);
        CommandScheduler.getInstance().schedule(go);
        for (int i = 0; i < 10; i++) loop();
        assertTrue(intakeRan);
        stick = 0.5;
        loop();
        assertFalse(go.isScheduled());
        assertEquals(0, drive.speeds.vxMetersPerSecond, 1e-9);
        assertTrue(CommandScheduler.getInstance().requiring(intake) == null, "intake left running");
    }

    @Test
    public void pickUpWithoutBeamBreakEndsAfterOneTry() throws Exception {
        ReactivePathing.pickUpGamePieces(
                Camera.simulated(() -> List.of(), () -> piecesOnField),
                () -> Commands.run(() -> intakeRan = true, intake),
                null);
        piecesOnField.add(new Translation2d(4, 4));
        Command go = ReactivePathing.pickUpClosestGamePiece(2.0);
        double t = 0;
        CommandScheduler.getInstance().schedule(go);
        while (t < 10 && go.isScheduled()) {
            loop();
            t += 0.02;
            if (drive.pose.getTranslation().getDistance(new Translation2d(4, 4)) < 0.5) {
                piecesOnField.clear();
            }
        }
        assertFalse(go.isScheduled(), "should end after one try");
        assertTrue(intakeRan);
    }

    @Test
    public void pickUpWithIntakeOnBackOnRed() throws Exception {
        red();
        ReactivePathing.intakeIsOnBack();
        boolean[] has = {false};
        ReactivePathing.pickUpGamePieces(
                Camera.simulated(() -> List.of(), () -> piecesOnField),
                () -> Commands.run(() -> intakeRan = true, intake),
                () -> has[0]);
        drive.pose = new Pose2d(12, 4, Rotation2d.kZero);
        piecesOnField.add(new Translation2d(10, 4.5));
        Command go = ReactivePathing.pickUpClosestGamePiece(2.0);
        CommandScheduler.getInstance().schedule(go);
        for (int i = 0; i < 400 && go.isScheduled(); i++) {
            loop();
            Translation2d rel = piecesOnField.get(0).minus(drive.pose.getTranslation()).rotateBy(drive.pose.getRotation().unaryMinus());
            if (rel.getNorm() < 0.6 && rel.getX() < 0) has[0] = true;
        }
        assertFalse(go.isScheduled());
        assertTrue(intakeRan);
    }

    @Test
    public void pickUpWhenIntakeIsBusy() throws Exception {
        boolean[] has = {false};
        ReactivePathing.pickUpGamePieces(
                Camera.simulated(() -> List.of(), () -> piecesOnField),
                () -> Commands.run(() -> intakeRan = true, intake),
                () -> has[0]);
        Command other = Commands.idle(intake).withName("OtherIntake");
        CommandScheduler.getInstance().schedule(other);
        piecesOnField.add(new Translation2d(4, 4));
        Command go = ReactivePathing.pickUpClosestGamePiece(2.0);
        CommandScheduler.getInstance().schedule(go);
        for (int i = 0; i < 300 && go.isScheduled(); i++) {
            loop();
            if (drive.pose.getTranslation().getDistance(new Translation2d(4, 4)) < 0.6) has[0] = true;
        }
        assertFalse(go.isScheduled());
        assertTrue(other.isScheduled(), "other intake command was cancelled");
        assertFalse(intakeRan);
    }

    @Test
    public void pickUpSameIntakeInstanceTwice() throws Exception {
        Command shared = Commands.run(() -> intakeRan = true, intake);
        ReactivePathing.pickUpGamePieces(Camera.simulated(() -> List.of(), () -> piecesOnField), () -> shared, () -> false);
        piecesOnField.add(new Translation2d(4, 4));
        Command go = ReactivePathing.pickUpClosestGamePiece(2.0);
        for (int press = 0; press < 2; press++) {
            intakeRan = false;
            CommandScheduler.getInstance().schedule(go);
            for (int i = 0; i < 10; i++) loop();
            assertTrue(intakeRan, "press " + press);
            CommandScheduler.getInstance().cancel(go);
            loop();
            assertFalse(shared.isScheduled());
        }
    }

    @Test
    public void defaultArriveDistance() {
        ReactivePathing.pickUpGamePieces(Camera.simulated(List::of, List::of), null, null);
        Command c = ReactivePathing.pickUpClosestGamePiece(2.0);
        assertNotNull(c);
    }

    @Test
    public void startOfFlipsOnRedAndRespectsPreventFlipping() {
        red();
        PathPlannerPath path =
                new PathPlannerPath(
                        PathPlannerPath.waypointsFromPoses(
                                new Pose2d(2, 4, Rotation2d.kZero), new Pose2d(8, 4, Rotation2d.kZero)),
                        C,
                        new IdealStartingState(0, Rotation2d.fromDegrees(90)),
                        new GoalEndState(0, Rotation2d.kZero));
        Pose2d s = ReactivePathing.startOf(path);
        assertEquals(16.54 - 2, s.getX(), 1e-6);
        assertEquals(8.07 - 4, s.getY(), 1e-6);
        assertEquals(-90, s.getRotation().getDegrees(), 1e-6);
        path.preventFlipping = true;
        s = ReactivePathing.startOf(path);
        assertEquals(2, s.getX(), 1e-6);
        assertEquals(90, s.getRotation().getDegrees(), 1e-6);
        PathPlannerPath rev =
                new PathPlannerPath(
                        PathPlannerPath.waypointsFromPoses(
                                new Pose2d(2, 4, Rotation2d.kZero), new Pose2d(8, 4, Rotation2d.kZero)),
                        C,
                        null,
                        new GoalEndState(0, Rotation2d.kZero));
        rev.preventFlipping = true;
        assertEquals(0, ReactivePathing.startOf(rev).getRotation().getDegrees(), 1e-6);
    }

    @Test
    public void pathfindThenFollowPathOnRed() throws Exception {
        File file = TeleopTest.writePathFile("ReviewRedPath");
        try {
            red();
            parkPathfinder();
            drive.pose = FlippingUtil.flipFieldPose(new Pose2d(1, 6, Rotation2d.kZero));
            Command go = ReactivePathing.pathfindThenFollowPath("ReviewRedPath", C);
            double t = runFor(go, 25);
            assertTrue(t < 25, "never finished");
            Translation2d end = FlippingUtil.flipFieldPosition(new Translation2d(8, 4));
            assertEquals(end.getX(), drive.pose.getX(), 0.25);
            assertEquals(end.getY(), drive.pose.getY(), 0.25);
        } finally {
            file.delete();
        }
    }

    @Test
    public void allianceChangeBetweenBuildAndPress() throws Exception {
        File file = TeleopTest.writePathFile("ReviewAlliancePath");
        boolean[] onRed = {false};
        try {
            ReactivePathing.reset();
            ModuleConfigHolder.configure(this, () -> onRed[0]);
            Command go = ReactivePathing.pathfindThenFollowPath("ReviewAlliancePath", C);
            onRed[0] = true;
            drive.pose = FlippingUtil.flipFieldPose(new Pose2d(1, 6, Rotation2d.kZero));
            parkPathfinder();
            double t = runFor(go, 25);
            assertTrue(t < 25, "never finished");
            Translation2d end = FlippingUtil.flipFieldPosition(new Translation2d(8, 4));
            assertEquals(end.getX(), drive.pose.getX(), 0.25);
        } finally {
            file.delete();
        }
    }

    @Test
    public void stringOverloadBeforeConfigure() {
        ReactivePathing.reset();
        // not configured: reports an error and gives back a command that does nothing (no crash)
        Command go = assertDoesNotThrow(() -> ReactivePathing.pathfindThenFollowPath("NoSuchPath", C));
        assertNotNull(go);
    }

    @Test
    public void stringOverloadNotConfiguredExistingFileThrows() throws Exception {
        File file = TeleopTest.writePathFile("ReviewUnconfigured");
        try {
            ReactivePathing.reset();
            Command go = assertDoesNotThrow(() -> ReactivePathing.pathfindThenFollowPath("ReviewUnconfigured", C));
            assertNotNull(go);
        } finally {
            file.delete();
        }
    }

    static class ModuleConfigHolder {
        static void configure(TeleopEdgeCaseTest t, java.util.function.BooleanSupplier flip) {
            var module =
                    new com.pathplanner.lib.config.ModuleConfig(
                            0.048, 4.5, 1.2,
                            edu.wpi.first.math.system.plant.DCMotor.getKrakenX60(1).withReduction(6.14), 60, 1);
            var config =
                    new com.pathplanner.lib.config.RobotConfig(
                            50, 6, module,
                            new Translation2d(0.3, 0.3), new Translation2d(0.3, -0.3),
                            new Translation2d(-0.3, 0.3), new Translation2d(-0.3, -0.3));
            ReactivePathing.configure(
                    () -> t.drive.pose,
                    (pose) -> t.drive.pose = pose,
                    () -> t.drive.speeds,
                    (speeds) -> t.drive.drive(speeds),
                    new com.pathplanner.lib.controllers.PPHolonomicDriveController(
                            new com.pathplanner.lib.config.PIDConstants(5, 0, 0),
                            new com.pathplanner.lib.config.PIDConstants(5, 0, 0)),
                    config,
                    flip,
                    t.drive);
        }
    }

    /** README: "For an exact line-up, follow it with your own alignment command". */
    @Test
    public void takingOverMustNotRunTheNextStep() throws Exception {
        ReactivePathing.stopWhenDriverMoves(() -> stick);
        boolean[] aligned = {false};
        Command align = Commands.run(() -> { aligned[0] = true; drive.drive(new ChassisSpeeds(1, 0, 0)); }, drive);
        Command go = ReactivePathing.pathfindToPose(new Pose2d(8, 4, Rotation2d.kZero), C).andThen(align);
        CommandScheduler.getInstance().schedule(go);
        for (int i = 0; i < 20; i++) loop();
        stick = 0.9;
        loop();
        loop();
        assertFalse(aligned[0], "the alignment ran after the driver took over");
        assertFalse(go.isScheduled(), "the composition kept the drivetrain from the driver");
    }

    /** Two robots side by side (middles 0.95 m apart, bumpers touching) are both obstacles. */
    @Test
    public void twoRobotsSideBySideAreTwoObstacles() throws Exception {
        TeleopTest.ListeningPathfinder p = new TeleopTest.ListeningPathfinder();
        Pathfinding.ensureInitialized();
        var f = Pathfinding.class.getDeclaredField("pathfinder");
        f.setAccessible(true);
        Object real = f.get(null);
        Pathfinding.setPathfinder(p);
        try {
            watchRobots();
            robotsOnField.add(new Translation2d(5, 3.4));
            robotsOnField.add(new Translation2d(5, 4.35));
            CommandScheduler.getInstance().schedule(ReactivePathing.pathfindToPose(new Pose2d(8, 4, Rotation2d.kZero), C));
            for (int i = 0; i < 10; i++) loop();
            assertEquals(2, p.sent.get(p.sent.size() - 1).size(), "sent " + p.sent.get(p.sent.size() - 1));
        } finally {
            Pathfinding.setPathfinder((com.pathplanner.lib.pathfinding.Pathfinder) real);
        }
    }

    /** The same, driving: it must not pass between/through the pair. */
    @Test
    public void drivesAroundTwoRobotsSideBySide() throws Exception {
        parkPathfinder();
        watchRobots();
        robotsOnField.add(new Translation2d(5, 3.4));
        robotsOnField.add(new Translation2d(5, 4.35));
        double time = runFor(ReactivePathing.pathfindToPose(new Pose2d(8, 4, Rotation2d.kZero), C), 15);
        assertTrue(time < 15);
        assertTrue(closestToRobot > 0.85, "came within " + closestToRobot + " m of a robot");
    }

    @Test
    public void alreadyHoldingDoesNotFlickTheIntake() throws Exception {
        int[] starts = {0};
        ReactivePathing.pickUpGamePieces(
                Camera.simulated(() -> List.of(), () -> piecesOnField),
                () -> Commands.startEnd(() -> starts[0]++, () -> {}, intake),
                () -> true);
        piecesOnField.add(new Translation2d(4, 4));
        Command go = ReactivePathing.pickUpClosestGamePiece(2.0);
        CommandScheduler.getInstance().schedule(go);
        loop();
        loop();
        assertFalse(go.isScheduled());
        assertEquals(0, starts[0], "intake was started although we already hold a piece");
    }
}
