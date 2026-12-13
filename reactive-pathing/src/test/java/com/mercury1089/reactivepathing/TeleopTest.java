package com.mercury1089.reactivepathing;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.mercury1089.detection.Camera;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.pathfinding.Pathfinder;
import com.pathplanner.lib.pathfinding.Pathfinding;
import edu.wpi.first.math.Pair;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import java.io.File;
import java.lang.reflect.Field;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** The teleop calls: driving to a spot around robots, following a path, picking up, taking over. */
public class TeleopTest extends SimulatedRobotTest {
    static final PathConstraints CONSTRAINTS = new PathConstraints(2, 2, 6, 6);
    double stick;
    double closestToRobot;

    @BeforeEach
    public void teleop() {
        DriverStationSim.setAutonomous(false);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        stick = 0;
        closestToRobot = Double.POSITIVE_INFINITY;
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

    static class ListeningPathfinder implements Pathfinder {
        final List<List<Pair<Translation2d, Translation2d>>> sent = new ArrayList<>();

        public boolean isNewPathAvailable() {
            return false;
        }

        public PathPlannerPath getCurrentPath(PathConstraints constraints, GoalEndState goalEndState) {
            return null;
        }

        public void setStartPosition(Translation2d startPosition) {}

        public void setGoalPosition(Translation2d goalPosition) {}

        public void setDynamicObstacles(List<Pair<Translation2d, Translation2d>> obs, Translation2d currentRobotPos) {
            sent.add(new ArrayList<>(obs));
        }
    }

    Pathfinder realPathfinder;

    ListeningPathfinder listen() throws Exception {
        Pathfinding.ensureInitialized();
        Field f = Pathfinding.class.getDeclaredField("pathfinder");
        f.setAccessible(true);
        realPathfinder = (Pathfinder) f.get(null);
        ListeningPathfinder listener = new ListeningPathfinder();
        Pathfinding.setPathfinder(listener);
        return listener;
    }

    @AfterEach
    public void restorePathfinder() {
        if (realPathfinder != null) {
            Pathfinding.setPathfinder(realPathfinder);
            realPathfinder = null;
        }
    }

    void watchRobots() {
        ReactivePathing.watchForRobots(Camera.simulated(() -> robotsOnField, () -> List.of()));
    }

    AvoidRobotsCommand avoider() {
        return new AvoidRobotsCommand(Commands.idle(), new Translation2d(8, 4));
    }

    @Test
    public void aSeenRobotBecomesASquareObstacle() throws Exception {
        ListeningPathfinder pathfinder = listen();
        watchRobots();
        robotsOnField.add(new Translation2d(5, 4));
        CommandScheduler.getInstance().schedule(avoider());
        loop();
        var last = pathfinder.sent.get(pathfinder.sent.size() - 1);
        assertEquals(1, last.size());
        assertEquals(4.0, last.get(0).getFirst().getX(), 1e-9);
        assertEquals(3.0, last.get(0).getFirst().getY(), 1e-9);
        assertEquals(6.0, last.get(0).getSecond().getX(), 1e-9);
        assertEquals(5.0, last.get(0).getSecond().getY(), 1e-9);
    }

    @Test
    public void aRobotOnTheGoalOrOnUsIsNotAnObstacle() throws Exception {
        ListeningPathfinder pathfinder = listen();
        watchRobots();
        robotsOnField.add(new Translation2d(8.3, 4.2));
        robotsOnField.add(new Translation2d(2.2, 4.1));
        CommandScheduler.getInstance().schedule(avoider());
        for (int i = 0; i < 20; i++) loop();
        for (var sent : pathfinder.sent) {
            assertTrue(sent.isEmpty(), "sent " + sent);
        }
    }

    @Test
    public void aRobotNextToUsIsStillAnObstacle() throws Exception {
        ListeningPathfinder pathfinder = listen();
        watchRobots();
        robotsOnField.add(new Translation2d(2.5, 4.9));
        CommandScheduler.getInstance().schedule(avoider());
        loop();
        var last = pathfinder.sent.get(pathfinder.sent.size() - 1);
        assertEquals(1, last.size());
    }

    @Test
    public void obstaclesAreOnlySentWhenTheyChange() throws Exception {
        ListeningPathfinder pathfinder = listen();
        watchRobots();
        robotsOnField.add(new Translation2d(5, 4));
        CommandScheduler.getInstance().schedule(avoider());
        for (int i = 0; i < 50; i++) loop();
        int sends = pathfinder.sent.size();
        assertTrue(sends <= 2, "sent " + sends + " times for a robot standing still");

        robotsOnField.set(0, new Translation2d(5.1, 4));
        for (int i = 0; i < 25; i++) loop();
        assertEquals(sends, pathfinder.sent.size());

        robotsOnField.set(0, new Translation2d(5.6, 4));
        for (int i = 0; i < 25; i++) loop();
        assertEquals(sends + 1, pathfinder.sent.size());
    }

    @Test
    public void aMovingRobotIsOneObstacleNotAWall() throws Exception {
        ListeningPathfinder pathfinder = listen();
        watchRobots();
        robotsOnField.add(new Translation2d(4, 2));
        CommandScheduler.getInstance().schedule(avoider());
        for (int i = 0; i < 50; i++) {
            robotsOnField.set(0, new Translation2d(4, 2 + 3.0 * 0.02 * i));
            loop();
        }
        for (var sent : pathfinder.sent) {
            assertTrue(sent.size() <= 1, "a moving robot became " + sent.size() + " obstacles");
        }
    }

    @Test
    public void obstaclesAreTakenAwayAtTheEnd() throws Exception {
        ListeningPathfinder pathfinder = listen();
        watchRobots();
        robotsOnField.add(new Translation2d(5, 4));
        Command avoid = avoider();
        CommandScheduler.getInstance().schedule(avoid);
        loop();
        CommandScheduler.getInstance().cancel(avoid);
        var last = pathfinder.sent.get(pathfinder.sent.size() - 1);
        assertTrue(last.isEmpty());
    }

    @Test
    public void noObstaclesWithTheSwitchOffOrNoCamera() throws Exception {
        ListeningPathfinder pathfinder = listen();
        robotsOnField.add(new Translation2d(5, 4));
        CommandScheduler.getInstance().schedule(avoider());
        for (int i = 0; i < 20; i++) loop();
        assertTrue(pathfinder.sent.isEmpty());

        CommandScheduler.getInstance().cancelAll();
        watchRobots();
        ReactivePathing.reactOnlyWhen(() -> false);
        CommandScheduler.getInstance().schedule(avoider());
        for (int i = 0; i < 20; i++) loop();
        assertTrue(pathfinder.sent.isEmpty());
    }

    @Test
    public void drivesToASpotAroundARobotInTheWay() throws Exception {
        watchRobots();
        robotsOnField.add(new Translation2d(5, 4));
        double time = runFor(ReactivePathing.pathfindToPose(new Pose2d(8, 4, Rotation2d.kZero), CONSTRAINTS), 15);
        assertTrue(time < 15, "never got there");
        assertEquals(8, drive.pose.getX(), 0.3);
        assertEquals(4, drive.pose.getY(), 0.3);
        assertTrue(closestToRobot > 0.85, "came within " + closestToRobot + " m of the robot");
    }

    @Test
    public void withoutACameraItDrivesStraightThrough() throws Exception {
        robotsOnField.add(new Translation2d(5, 4));
        runFor(ReactivePathing.pathfindToPose(new Pose2d(8, 4, Rotation2d.kZero), CONSTRAINTS), 15);
        assertEquals(8, drive.pose.getX(), 0.3);
        assertTrue(closestToRobot < 0.5, "should have gone straight (closest " + closestToRobot + ")");
    }

    @Test
    public void aRobotParkedOnTheSpotStillGetsThere() throws Exception {
        watchRobots();
        robotsOnField.add(new Translation2d(8.2, 4.1));
        double time = runFor(ReactivePathing.pathfindToPose(new Pose2d(8, 4, Rotation2d.kZero), CONSTRAINTS), 15);
        assertTrue(time < 15, "never ended");
        assertEquals(8, drive.pose.getX(), 0.3);
    }

    @Test
    public void movingAStickEndsIt() throws Exception {
        ReactivePathing.stopWhenDriverMoves(() -> stick);
        Command go = ReactivePathing.pathfindToPose(new Pose2d(8, 4, Rotation2d.kZero), CONSTRAINTS);
        CommandScheduler.getInstance().schedule(go);
        for (int i = 0; i < 40; i++) loop();
        assertTrue(go.isScheduled());
        assertTrue(drive.pose.getX() > 2.1, "should be driving");
        stick = 0.5;
        loop();
        assertFalse(go.isScheduled());
        assertEquals(0, drive.speeds.vxMetersPerSecond, 1e-9, "should be stopped");
    }

    @Test
    public void aStickAlreadyPushedWhenItStartsDoesNotEndIt() throws Exception {
        ReactivePathing.stopWhenDriverMoves(() -> stick);
        stick = 0.8;
        Command go = ReactivePathing.pathfindToPose(new Pose2d(8, 4, Rotation2d.kZero), CONSTRAINTS);
        CommandScheduler.getInstance().schedule(go);
        for (int i = 0; i < 20; i++) loop();
        assertTrue(go.isScheduled());
        stick = 0;
        for (int i = 0; i < 5; i++) loop();
        assertTrue(go.isScheduled());
        stick = -0.6;
        loop();
        assertFalse(go.isScheduled());
    }

    @Test
    public void sticksDontEndItInAuto() throws Exception {
        DriverStationSim.setAutonomous(true);
        DriverStationSim.notifyNewData();
        ReactivePathing.stopWhenDriverMoves(() -> stick);
        Command go = ReactivePathing.pathfindToPose(new Pose2d(8, 4, Rotation2d.kZero), CONSTRAINTS);
        CommandScheduler.getInstance().schedule(go);
        for (int i = 0; i < 10; i++) loop();
        stick = 1;
        for (int i = 0; i < 10; i++) loop();
        assertTrue(go.isScheduled());
    }

    @Test
    public void lettingGoOfTheButtonStopsTheRobot() throws Exception {
        Command go = ReactivePathing.pathfindToPose(new Pose2d(8, 4, Rotation2d.kZero), CONSTRAINTS);
        CommandScheduler.getInstance().schedule(go);
        for (int i = 0; i < 60; i++) loop();
        assertTrue(Math.abs(drive.speeds.vxMetersPerSecond) > 0.2, "should be driving");
        CommandScheduler.getInstance().cancel(go);
        assertEquals(0, drive.speeds.vxMetersPerSecond, 1e-9);
    }

    @Test
    public void itStartsByStoppingTheRobot() throws Exception {
        drive.speeds = new ChassisSpeeds(1.5, 0, 0);
        CommandScheduler.getInstance().schedule(ReactivePathing.pathfindToPose(new Pose2d(8, 4, Rotation2d.kZero), CONSTRAINTS));
        CommandScheduler.getInstance().run();
        assertEquals(0, drive.speeds.vxMetersPerSecond, 1e-9);
    }

    static File writePathFile(String name) throws Exception {
        File dir = new File(Filesystem.getDeployDirectory(), "pathplanner/paths");
        dir.mkdirs();
        File file = new File(dir, name + ".path");
        Files.writeString(file.toPath(), """
                {"version": "2025.0",
                  "waypoints": [
                    {"anchor": {"x": 2.0, "y": 4.0}, "prevControl": null, "nextControl": {"x": 4.0, "y": 4.0}, "isLocked": false, "linkedName": null},
                    {"anchor": {"x": 8.0, "y": 4.0}, "prevControl": {"x": 6.0, "y": 4.0}, "nextControl": null, "isLocked": false, "linkedName": null}],
                  "rotationTargets": [], "constraintZones": [], "pointTowardsZones": [], "eventMarkers": [],
                  "obstacleRegions": [{"startPos": 0.3, "endPos": 0.5, "obstacleTeam": "any", "blockTimeoutSec": 1.5,
                                                            "action": "continue", "trigger": "robot"}],
                  "globalConstraints": {"maxVelocity": 2, "maxAcceleration": 2, "maxAngularVelocity": 540,
                                                              "maxAngularAcceleration": 720, "nominalVoltage": 12.0, "unlimited": false},
                  "goalEndState": {"velocity": 0, "rotation": 0.0}, "reversed": false, "folder": null,
                  "idealStartingState": {"velocity": 0, "rotation": 0.0}, "useDefaultConstraints": false}
                """);
        return file;
    }

    @Test
    public void drivesToAPathThenFollowsItWithItsRegions() throws Exception {
        File file = writePathFile("TeleopTestPath");
        try {
            drive.pose = new Pose2d(1, 6, Rotation2d.kZero);
            watchRobots();
            robotsOnField.add(new Translation2d(4.2, 4.1));
            Command go = ReactivePathing.pathfindThenFollowPath("TeleopTestPath", CONSTRAINTS);
            double stoppedNearRegionEnd = 0;
            CommandScheduler.getInstance().schedule(go);
            for (int i = 0; i < 20 * 50 && go.isScheduled(); i++) {
                loop();
                Thread.sleep(1);
                if (Math.abs(drive.speeds.vxMetersPerSecond) < 0.01 && drive.pose.getTranslation().getDistance(new Translation2d(5, 4)) < 0.3) {
                    stoppedNearRegionEnd += 0.02;
                }
            }
            assertFalse(go.isScheduled(), "never finished");
            assertEquals(8, drive.pose.getX(), 0.25);
            assertEquals(4, drive.pose.getY(), 0.25);
            assertTrue(stoppedNearRegionEnd >= 1.4, "should have waited for the robot, waited " + stoppedNearRegionEnd);
        } finally {
            file.delete();
        }
    }

    @Test
    public void aMissingPathFileDoesNothingInsteadOfCrashing() {
        Command go = ReactivePathing.pathfindThenFollowPath("NoSuchPath", CONSTRAINTS);
        CommandScheduler.getInstance().schedule(go);
        loop();
        assertFalse(go.isScheduled());
    }

    boolean hasPiece;

    void pickUpSetup() {
        hasPiece = false;
        ReactivePathing.pickUpGamePieces(
                Camera.simulated(() -> List.of(), () -> piecesOnField),
                () -> Commands.run(() -> intakeRan = true, intake),
                () -> hasPiece);
    }

    @Test
    public void picksUpTheClosestPiece() throws Exception {
        pickUpSetup();
        piecesOnField.add(new Translation2d(4.5, 4.6));
        piecesOnField.add(new Translation2d(7.5, 1.0));
        Command pickUp = ReactivePathing.pickUpClosestGamePiece(2.0);
        CommandScheduler.getInstance().schedule(pickUp);
        for (int i = 0; i < 300 && pickUp.isScheduled(); i++) {
            loop();
            if (drive.pose.getTranslation().getDistance(new Translation2d(4.5, 4.6)) < 0.6) {
                hasPiece = true;
            }
        }
        assertFalse(pickUp.isScheduled(), "should end once the piece is in");
        assertTrue(intakeRan);
        assertTrue(drive.pose.getTranslation().getDistance(new Translation2d(4.5, 4.6)) < 0.7);
        assertEquals(0, drive.speeds.vxMetersPerSecond, 1e-9);
    }

    @Test
    public void withNoPieceInSightItHoldsStillAndKeepsLooking() throws Exception {
        pickUpSetup();
        Command pickUp = ReactivePathing.pickUpClosestGamePiece(2.0);
        CommandScheduler.getInstance().schedule(pickUp);
        for (int i = 0; i < 100; i++) loop();
        assertTrue(pickUp.isScheduled());
        assertEquals(2, drive.pose.getX(), 1e-6);
        piecesOnField.add(new Translation2d(3.5, 4));
        for (int i = 0; i < 100 && pickUp.isScheduled(); i++) {
            loop();
            if (drive.pose.getTranslation().getDistance(new Translation2d(3.5, 4)) < 0.6) hasPiece = true;
        }
        assertFalse(pickUp.isScheduled());
    }

    @Test
    public void alreadyHoldingAPieceEndsAtOnce() throws Exception {
        pickUpSetup();
        hasPiece = true;
        piecesOnField.add(new Translation2d(4, 4));
        Command pickUp = ReactivePathing.pickUpClosestGamePiece(2.0);
        CommandScheduler.getInstance().schedule(pickUp);
        loop();
        assertFalse(pickUp.isScheduled());
        assertFalse(intakeRan);
    }

    @Test
    public void withoutPickUpSetupItDoesNothing() {
        assertNull(ReactivePathing.gamePieceCamera);
        Command pickUp = ReactivePathing.pickUpClosestGamePiece(2.0);
        CommandScheduler.getInstance().schedule(pickUp);
        loop();
        assertFalse(pickUp.isScheduled());
    }

    @Test
    public void theIntakeCanBeStartedAgainEachPress() throws Exception {
        pickUpSetup();
        piecesOnField.add(new Translation2d(3.5, 4));
        Command pickUp = ReactivePathing.pickUpClosestGamePiece(2.0);
        for (int press = 0; press < 3; press++) {
            intakeRan = false;
            CommandScheduler.getInstance().schedule(pickUp);
            for (int i = 0; i < 10; i++) loop();
            assertTrue(intakeRan, "press " + press);
            CommandScheduler.getInstance().cancel(pickUp);
            loop();
        }
    }

    @Test
    public void aBrokenStickDoesNotCrashAnything() throws Exception {
        ReactivePathing.stopWhenDriverMoves(null, () -> { throw new RuntimeException("unplugged"); }, () -> stick);
        Command go = ReactivePathing.pathfindToPose(new Pose2d(8, 4, Rotation2d.kZero), CONSTRAINTS);
        CommandScheduler.getInstance().schedule(go);
        for (int i = 0; i < 20; i++) loop();
        assertTrue(go.isScheduled());
        stick = 0.7;
        loop();
        assertFalse(go.isScheduled());
    }

    @Test
    public void theIntakeStartsAgainIfSomethingElseStoppedIt() throws Exception {
        pickUpSetup();
        piecesOnField.add(new Translation2d(6.5, 4));
        Command pickUp = ReactivePathing.pickUpClosestGamePiece(1.0);
        CommandScheduler.getInstance().schedule(pickUp);
        for (int i = 0; i < 10; i++) loop();
        assertTrue(intakeRan);
        Command operator = Commands.run(() -> {}, intake);
        CommandScheduler.getInstance().schedule(operator);
        loop();
        CommandScheduler.getInstance().cancel(operator);
        piecesOnField.clear();
        for (int i = 0; i < 40; i++) loop();
        intakeRan = false;
        piecesOnField.add(new Translation2d(6.5, 4));
        for (int i = 0; i < 20; i++) loop();
        assertTrue(pickUp.isScheduled());
        assertTrue(intakeRan, "the intake should be running again");
    }

    @Test
    public void anIntakeOnTheBackStopsByTheBackBumper() throws Exception {
        pickUpSetup();
        ReactivePathing.intakeIsOnBack();
        piecesOnField.add(new Translation2d(0.5, 4));
        Command pickUp = ReactivePathing.pickUpClosestGamePiece(2.0);
        CommandScheduler.getInstance().schedule(pickUp);
        for (int i = 0; i < 300 && pickUp.isScheduled(); i++) {
            loop();
            if (drive.pose.getTranslation().getDistance(new Translation2d(0.5, 4)) < 0.6) hasPiece = true;
        }
        assertFalse(pickUp.isScheduled());
        assertTrue(drive.pose.getX() > 0.5, "should back onto it, not drive over it");
    }

    @Test
    public void aSpotCloserThanHalfAMeterStillGetsDrivenTo() throws Exception {
        double time = runFor(ReactivePathing.pathfindToPose(new Pose2d(2.4, 4.1, Rotation2d.kZero), CONSTRAINTS), 5);
        assertTrue(time < 5);
        assertEquals(2.4, drive.pose.getX(), 0.05);
        assertEquals(4.1, drive.pose.getY(), 0.05);
    }

    @Test
    public void ifThePathfinderFindsNoRouteItDrivesStraightThere() throws Exception {
        listen();
        double time = runFor(ReactivePathing.pathfindToPose(new Pose2d(4, 5, Rotation2d.kZero), CONSTRAINTS), 10);
        assertTrue(time < 10, "never got there");
        assertEquals(4, drive.pose.getX(), 0.1);
        assertEquals(5, drive.pose.getY(), 0.1);
    }

    @Test
    public void aPathStartNextToTheWallIsReachedFromAnywhereNearIt() throws Exception {
        File file = writePathFile("CornerPath");
        String json = Files.readString(file.toPath())
                .replace("\"x\": 2.0, \"y\": 4.0", "\"x\": 0.42, \"y\": 0.42")
                .replace("\"x\": 4.0, \"y\": 4.0", "\"x\": 1.0, \"y\": 0.42")
                .replace("\"x\": 8.0, \"y\": 4.0", "\"x\": 1.74, \"y\": 0.42")
                .replace("\"x\": 6.0, \"y\": 4.0", "\"x\": 1.3, \"y\": 0.42");
        Files.writeString(file.toPath(), json);
        int stuck = 0;
        try {
            for (double y = 0.2; y <= 1.41; y += 0.2) {
                for (double x = 0.2; x <= 1.61; x += 0.2) {
                    CommandScheduler.getInstance().cancelAll();
                    drive.pose = new Pose2d(x, y, Rotation2d.kZero);
                    drive.speeds = new ChassisSpeeds();
                    Command go = ReactivePathing.pathfindThenFollowPath("CornerPath", CONSTRAINTS);
                    runFor(go, 12);
                    if (go.isScheduled() || drive.pose.getTranslation().getDistance(new Translation2d(1.74, 0.42)) > 0.25) {
                        stuck++;
                        System.out.printf("stuck from (%.1f, %.1f): ended at (%.2f, %.2f)%n", x, y, drive.pose.getX(), drive.pose.getY());
                    }
                }
            }
        } finally {
            file.delete();
        }
        assertEquals(0, stuck);
    }
}
