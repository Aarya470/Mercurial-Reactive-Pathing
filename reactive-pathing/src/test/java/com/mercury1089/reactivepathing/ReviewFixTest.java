package com.mercury1089.reactivepathing;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.ConstraintsZone;
import com.pathplanner.lib.path.EventMarker;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PointTowardsZone;
import com.pathplanner.lib.path.RotationTarget;
import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import java.io.File;
import java.nio.file.Files;
import java.util.List;
import org.json.simple.JSONObject;
import org.junit.jupiter.api.Test;

/** Tests for the review fixes that the other Review tests don't cover. */
public class ReviewFixTest extends SimulatedRobotTest {

    String step() {
        return SmartDashboard.getString("Reactive Pathing/Step", "");
    }

    void loop() {
        drive.step(0.02);
        SimHooks.stepTiming(0.02);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        CommandScheduler.getInstance().run();
    }

    static PathPlannerPath pathWithZones(List<ConstraintsZone> zones) {
        PathPlannerPath path = new PathPlannerPath(
                PathPlannerPath.waypointsFromPoses(new Pose2d(2, 4, Rotation2d.kZero), new Pose2d(8, 4, Rotation2d.kZero)),
                List.<RotationTarget>of(), List.<PointTowardsZone>of(), zones, List.<EventMarker>of(), new PathConstraints(2, 2, 6, 6), null,
                new GoalEndState(0, Rotation2d.kZero), false);
        path.name = "test";
        return path;
    }

    // ---------------------------------------------------------------- 11: pickup speed zones

    @Test
    public void slowestConstraintsUsesTheSlowestZoneThatTouchesTheStretch() {
        PathPlannerPath path = pathWithZones(List.of(
                new ConstraintsZone(0.1, 0.4, new PathConstraints(1.0, 3, 6, 6)),
                new ConstraintsZone(0.35, 0.6, new PathConstraints(1.5, 0.5, 2, 6)),
                new ConstraintsZone(0.8, 0.9, new PathConstraints(0.1, 0.1, 0.1, 0.1))));
        PathConstraints c = PathTools.slowestConstraints(path, 0.3, 0.5);
        assertEquals(1.0, c.maxVelocityMPS(), 1e-9);
        assertEquals(0.5, c.maxAccelerationMPSSq(), 1e-9);
        assertEquals(2.0, c.maxAngularVelocityRadPerSec(), 1e-9);
        // no zone touches it: the path's own limits
        assertEquals(2.0, PathTools.slowestConstraints(path, 0.65, 0.75).maxVelocityMPS(), 1e-9);
    }

    @Test
    public void pickupAndGoingBackStayUnderTheSpeedZoneOfTheRegion() throws Exception {
        useCameras();
        piecesOnField.add(new Translation2d(4.5, 5));
        PathPlannerPath path = pathWithZones(List.of(new ConstraintsZone(0.15, 0.65, new PathConstraints(0.5, 1, 6, 6))));
        Command auto = new ReactivePathCommand(path, List.of(pieceRegion(zoneAroundPiece())));
        CommandScheduler.getInstance().schedule(auto);
        double fastest = 0;
        boolean pickedUp = false;
        for (int i = 0; i < 40 * 50 && auto.isScheduled(); i++) {
            loop();
            String step = step();
            if (step.equals("PICKING_UP") || step.equals("GOING_BACK")) {
                pickedUp = true;
                fastest = Math.max(fastest, Math.hypot(drive.speeds.vxMetersPerSecond, drive.speeds.vyMetersPerSecond));
            }
        }
        assertTrue(pickedUp, "never picked up");
        assertTrue(fastest <= 0.6, "the zone allows 0.5 m/s but the pickup went " + fastest);
        assertEndsAt(8, 4);
    }

    // ---------------------------------------------------------------- 12: paths on the middle line

    // a straight path right on the middle line of the field looks the same mirrored
    static PathPlannerPath middlePath(double endDegrees) {
        double middleY = FlippingUtil.fieldSizeY / 2;
        PathPlannerPath path = new PathPlannerPath(
                PathPlannerPath.waypointsFromPoses(new Pose2d(2, middleY, Rotation2d.kZero), new Pose2d(8, middleY, Rotation2d.kZero)),
                new PathConstraints(2, 2, 6, 6), null, new GoalEndState(0, Rotation2d.fromDegrees(endDegrees)));
        path.name = "middle";
        return path;
    }

    @SuppressWarnings("unchecked")
    static JSONObject fileWithEndRotation(PathPlannerPath path, double endDegrees) {
        JSONObject file = RegionTest.fileWithWaypoints(path);
        JSONObject end = new JSONObject();
        end.put("velocity", 0.0);
        end.put("rotation", endDegrees);
        file.put("goalEndState", end);
        return file;
    }

    @Test
    public void aMirroredPathOnTheMiddleLineIsSeenByItsRotation() {
        PathPlannerPath drawn = middlePath(30);
        JSONObject file = fileWithEndRotation(drawn, 30);
        assertFalse(Region.isMirrored(drawn, file, () -> null));
        assertTrue(Region.isMirrored(drawn.mirrorPath(), file, () -> null));
    }

    @Test
    public void aPathThatLooksTheSameMirroredIsMirroredOnlyIfItIsACopy() {
        PathPlannerPath loaded = middlePath(0);
        JSONObject file = fileWithEndRotation(loaded, 0);
        // the auto uses the path PathPlanner loaded: not mirrored
        assertFalse(Region.isMirrored(loaded, file, () -> loaded));
        // a mirrored auto drives a copy made by mirrorPath()
        assertTrue(Region.isMirrored(loaded.mirrorPath(), file, () -> loaded));
        // can't load the file: keep it as drawn
        assertFalse(Region.isMirrored(loaded.mirrorPath(), file, () -> null));
    }

    @Test
    public void regionsOfAMirroredMiddleLinePathFileGetMirrored() throws Exception {
        String name = "ReviewMiddleLine";
        double middleY = FlippingUtil.fieldSizeY / 2;
        File dir = new File(Filesystem.getDeployDirectory(), "pathplanner/paths");
        dir.mkdirs();
        File file = new File(dir, name + ".path");
        String y = String.valueOf(middleY);
        Files.writeString(file.toPath(), """
                {"version": "2025.0",
                  "waypoints": [
                    {"anchor": {"x": 2.0, "y": Y}, "prevControl": null, "nextControl": {"x": 4.0, "y": Y}, "isLocked": false, "linkedName": null},
                    {"anchor": {"x": 8.0, "y": Y}, "prevControl": {"x": 6.0, "y": Y}, "nextControl": null, "isLocked": false, "linkedName": null}],
                  "rotationTargets": [], "constraintZones": [], "pointTowardsZones": [], "eventMarkers": [],
                  "obstacleRegions": [{"startPos": 0.2, "endPos": 0.6, "trigger": "gamePiece", "action": "continue",
                                       "pickupZone": [{"x": 4.0, "y": 6.0}, {"x": 5.0, "y": 6.0}, {"x": 5.0, "y": 7.0}]}],
                  "globalConstraints": {"maxVelocity": 2, "maxAcceleration": 2, "maxAngularVelocity": 540,
                                        "maxAngularAcceleration": 720, "nominalVoltage": 12.0, "unlimited": false},
                  "goalEndState": {"velocity": 0, "rotation": 0.0}, "reversed": false, "folder": null,
                  "idealStartingState": {"velocity": 0, "rotation": 0.0}, "useDefaultConstraints": false}
                """.replace("Y", y));
        try {
            PathPlannerPath loaded = PathPlannerPath.fromPathFile(name);
            assertEquals(6.0, Region.forPath(loaded).get(0).pickupZone.get(0).getY(), 1e-6);
            assertEquals(FlippingUtil.fieldSizeY - 6.0, Region.forPath(loaded.mirrorPath()).get(0).pickupZone.get(0).getY(), 1e-6);
        } finally {
            file.delete();
        }
    }

    // ---------------------------------------------------------------- 8: preventFlipping on divert paths

    @Test
    public void divertPathsFlipLikeTheirPath() {
        PathPlannerPath main = straightPath();
        main.preventFlipping = true;
        Region region = robotRegion(1.0, Region.Action.DIVERT, Region.Team.ANY, divertPath());
        new ReactivePathCommand(main, List.of(region));
        assertTrue(region.divertPath.preventFlipping);
        // and mirroring keeps it
        assertTrue(Region.mirror(List.of(region)).get(0).divertPath.preventFlipping);
    }

    // ---------------------------------------------------------------- 2: the speed limit

    @Test
    public void speedsAreKeptUnderThePathsLimit() {
        PathConstraints slow = new PathConstraints(0.2, 0.2, 1.0, 1.0);
        ChassisSpeeds limited = ReactivePathing.limitSpeeds(new ChassisSpeeds(3, 4, -5), slow);
        assertEquals(0.22, Math.hypot(limited.vxMetersPerSecond, limited.vyMetersPerSecond), 1e-9);
        assertEquals(0.75, limited.vxMetersPerSecond / limited.vyMetersPerSecond, 1e-9); // same direction (3:4)
        assertEquals(-1.1, limited.omegaRadiansPerSecond, 1e-9);
        // under the limit: not touched
        ChassisSpeeds fine = ReactivePathing.limitSpeeds(new ChassisSpeeds(0.1, 0.1, 0.5), slow);
        assertEquals(0.1, fine.vxMetersPerSecond, 1e-9);
        assertEquals(0.5, fine.omegaRadiansPerSecond, 1e-9);
        // unlimited paths are only held to the robot's own top speed (plus the 10%)
        ChassisSpeeds fast = ReactivePathing.limitSpeeds(new ChassisSpeeds(9, 0, 0), PathConstraints.unlimitedConstraints(12));
        assertEquals(ReactivePathing.withRoom(configForTests().moduleConfig.maxDriveVelocityMPS), fast.vxMetersPerSecond, 1e-9);
    }

    @Test
    public void aFasterSpeedZoneRaisesThePathsLimit() {
        PathPlannerPath path = pathWithZones(List.of(new ConstraintsZone(0.2, 0.4, new PathConstraints(3, 2, 8, 6))));
        assertEquals(3, ReactivePathing.fastestOf(path).maxVelocityMPS(), 1e-9);
        assertEquals(8, ReactivePathing.fastestOf(path).maxAngularVelocityRadPerSec(), 1e-9);
    }

    // a robot pushed far off a slow path: the PID wants to go fast, but the drive never gets more
    // than the path's limit plus a little
    @Test
    public void aPushedRobotStaysUnderASlowPathsLimit() throws Exception {
        PathPlannerPath slow = new PathPlannerPath(
                PathPlannerPath.waypointsFromPoses(new Pose2d(2, 4, Rotation2d.kZero), new Pose2d(4, 4, Rotation2d.kZero)),
                new PathConstraints(0.3, 0.3, 6, 6), null, new GoalEndState(0, Rotation2d.kZero));
        Command follow = ReactivePathing.followPath(slow);
        CommandScheduler.getInstance().schedule(follow);
        double fastest = 0;
        for (int i = 0; i < 100; i++) {
            if (i == 20) {
                drive.pose = new Pose2d(2.5, 5, Rotation2d.kZero); // shoved a meter sideways
            }
            loop();
            fastest = Math.max(fastest, Math.hypot(drive.speeds.vxMetersPerSecond, drive.speeds.vyMetersPerSecond));
        }
        assertTrue(fastest <= ReactivePathing.withRoom(0.3) + 1e-9, "0.3 m/s path drove " + fastest);
    }

    // a 0.1 m/s path followed by progress: the creep speed and the path correction together
    // must never send more than 0.11 m/s, even starting a little off the path
    @Test
    public void aVerySlowPathNeverGoesFasterThanItsLimit() throws Exception {
        ReactivePathing.followByProgress();
        PathPlannerPath slow = new PathPlannerPath(
                PathPlannerPath.waypointsFromPoses(new Pose2d(2, 4, Rotation2d.kZero), new Pose2d(3, 4, Rotation2d.kZero)),
                new PathConstraints(0.1, 0.1, 0.1, 0.1), null, new GoalEndState(0, Rotation2d.kZero));
        drive.pose = new Pose2d(2.0, 4.1, Rotation2d.kZero);
        Command follow = ReactivePathing.followPath(slow);
        CommandScheduler.getInstance().schedule(follow);
        double fastest = 0;
        for (int i = 0; i < 300; i++) {
            loop();
            fastest = Math.max(fastest, Math.hypot(drive.speeds.vxMetersPerSecond, drive.speeds.vyMetersPerSecond));
        }
        CommandScheduler.getInstance().cancelAll();
        ReactivePathing.followByTime();
        assertTrue(fastest <= 0.11 + 1e-9, "0.1 m/s path drove " + fastest);
    }

    // ---------------------------------------------------------------- 1: stopping can't hang

    // a drivetrain whose measured speed never reads 0: we still stop trying after a while and divert
    @Test
    public void stoppingGivesUpIfTheSpeedNeverReadsZero() throws Exception {
        ReactivePathing.reset();
        ReactivePathing.configure(() -> drive.pose, (pose) -> drive.pose = pose, () -> new ChassisSpeeds(0.5, 0, 0), (speeds) -> drive.drive(speeds),
                new PPHolonomicDriveController(new PIDConstants(5, 0, 0), new PIDConstants(5, 0, 0)), configForTests(), () -> false, drive);
        useCameras();
        robotsOnField.add(new Translation2d(4.2, 4.1));
        Command auto = new ReactivePathCommand(straightPath(), List.of(robotRegion(0.0, Region.Action.DIVERT, Region.Team.ANY, divertPath())));
        CommandScheduler.getInstance().schedule(auto);
        double stopping = 0;
        boolean diverted = false;
        for (int i = 0; i < 15 * 50 && auto.isScheduled() && !diverted; i++) {
            loop();
            if (step().equals("STOPPING")) {
                stopping += 0.02;
                assertEquals(0, drive.speeds.vxMetersPerSecond, 1e-9);
            }
            diverted = step().equals("DIVERTING");
        }
        assertTrue(diverted, "never diverted");
        assertTrue(stopping > 1.0 && stopping < 1.7, "stopping took " + stopping + " s");
    }

    static com.pathplanner.lib.config.RobotConfig configForTests() {
        return ReviewPathToolsTest.config();
    }

    // ---------------------------------------------------------------- 6 and 7: setup

    @Test
    public void autoBuilderStillUsesOurPathCommands() {
        ReactivePathing.followByProgress();
        // only our path builder makes these
        assertTrue(AutoBuilder.followPath(straightPath()) instanceof FollowPathByProgressCommand);
        assertTrue(AutoBuilder.isPathfindingConfigured());
    }

    @Test
    public void configureWithNoRobotConfigDoesNotCrashOrHalfConfigure() {
        ReactivePathing.reset();
        assertDoesNotThrow(() -> ReactivePathing.configure(() -> drive.pose, (pose) -> drive.pose = pose, () -> drive.speeds,
                (speeds) -> drive.drive(speeds), new PPHolonomicDriveController(new PIDConstants(5, 0, 0), new PIDConstants(5, 0, 0)), null,
                () -> false, drive));
        assertFalse(ReactivePathing.isConfigured());
        assertTrue(ReactivePathing.robotPose == null, "half the setup was saved");
        assertFalse(AutoBuilder.isConfigured());
    }

    @Test
    public void buttonCommandsWhenNotConfiguredRunAndDoNothing() throws Exception {
        ReactivePathing.reset();
        List<Command> commands = List.of(
                ReactivePathing.pathfindToPose(new Pose2d(3, 3, Rotation2d.kZero), new PathConstraints(1, 1, 1, 1)),
                ReactivePathing.pathfindToPoseFlipped(new Pose2d(3, 3, Rotation2d.kZero), new PathConstraints(1, 1, 1, 1)),
                ReactivePathing.pathfindThenFollowPath(straightPath(), new PathConstraints(1, 1, 1, 1)),
                ReactivePathing.pickUpClosestGamePiece(2.0),
                ReactivePathing.pickUpClosestGamePiece(2.0, 0.5));
        for (Command command : commands) {
            CommandScheduler.getInstance().schedule(command);
        }
        for (int i = 0; i < 3; i++) {
            assertDoesNotThrow(() -> loop());
        }
        for (Command command : commands) {
            assertFalse(command.isScheduled());
        }
        assertEquals(0, drive.speeds.vxMetersPerSecond, 1e-9);
    }

    // ---------------------------------------------------------------- second review

    // when a robot the camera lost counts as gone (we're at (5, 4) facing +x)
    @Test
    public void aLostRobotOnlyCountsAsGoneWhenTheCameraShouldStillSeeIt() {
        Pose2d here = new Pose2d(5, 4, Rotation2d.kZero);
        Translation2d farAhead = new Translation2d(7, 4.2);
        // far, near the middle of the picture, missing over a second: gone
        assertTrue(ReactivePathCommand.isGone(farAhead, 0.0, 2.0, 5.0, here, 1.2, 0.0));
        // missing only 0.6 s (dropped frames): still there
        assertFalse(ReactivePathCommand.isGone(farAhead, 0.0, 2.0, 5.0, here, 0.6, 0.0));
        // last seen close (the camera loses robots that close): still there
        Translation2d close = new Translation2d(5.6, 4.0);
        assertFalse(ReactivePathCommand.isGone(close, 0.0, 0.9, 0.0, here, 10.0, 0.0));
        // last seen near the edge of the picture (could have slid out of view): still there
        assertFalse(ReactivePathCommand.isGone(farAhead, 0.0, 2.0, 28.0, here, 10.0, 0.0));
        // its spot is now behind us, out of the camera's view: still there
        assertFalse(ReactivePathCommand.isGone(new Translation2d(3, 4), 0.0, 2.0, 0.0, here, 10.0, 0.0));
        // we drove right through its spot: it wasn't there
        assertTrue(ReactivePathCommand.isGone(new Translation2d(5.2, 4.1), 0.0, 1.0, 0.0, here, 0.1, 0.0));
    }

    @Test
    public void unlimitedLimitsUseTheRobotsTopSpeed() {
        PathConstraints unlimited = new PathConstraints(1.0, 2.0, 3.0, 4.0, 12.0, true);
        PathConstraints real = ReactivePathing.realLimits(unlimited);
        double topSpeed = configForTests().moduleConfig.maxDriveVelocityMPS;
        assertEquals(topSpeed, real.maxVelocityMPS(), 1e-9);
        assertEquals(topSpeed / Math.hypot(0.3, 0.3), real.maxAngularVelocityRadPerSec(), 1e-9);
        assertFalse(real.unlimited());
        // the cap and the pickup limits use it too
        PathPlannerPath path = new PathPlannerPath(
                PathPlannerPath.waypointsFromPoses(new Pose2d(2, 4, Rotation2d.kZero), new Pose2d(8, 4, Rotation2d.kZero)), unlimited, null,
                new GoalEndState(0, Rotation2d.kZero));
        assertEquals(topSpeed, ReactivePathing.fastestOf(path).maxVelocityMPS(), 1e-9);
        assertEquals(topSpeed, PathTools.slowestConstraints(path, 0.2, 0.4).maxVelocityMPS(), 1e-9);
        ChassisSpeeds fast = ReactivePathing.limitSpeeds(new ChassisSpeeds(4.0, 0, 0), unlimited);
        assertEquals(4.0, fast.vxMetersPerSecond, 1e-9);
        // limited paths keep their own numbers
        assertEquals(1.0, ReactivePathing.realLimits(new PathConstraints(1.0, 2.0, 3.0, 4.0, 12.0, false)).maxVelocityMPS(), 1e-9);
    }

    @SuppressWarnings("unchecked")
    @Test
    public void aDivertPathWithARotationTargetAtTheStartKeepsItsStartRotation() throws Exception {
        JSONObject json = (JSONObject) new org.json.simple.parser.JSONParser().parse("""
                {"version": "2025.0",
                  "waypoints": [
                    {"anchor": {"x": 5.5, "y": 4.5}, "prevControl": null, "nextControl": {"x": 5.5, "y": 5.5}, "isLocked": false, "linkedName": null},
                    {"anchor": {"x": 5.5, "y": 7.0}, "prevControl": {"x": 5.5, "y": 6.0}, "nextControl": null, "isLocked": false, "linkedName": null}],
                  "rotationTargets": [{"waypointRelativePos": 0.0, "rotationDegrees": 93.7}, {"waypointRelativePos": 0.5, "rotationDegrees": 120.0}],
                  "constraintZones": [], "pointTowardsZones": [], "eventMarkers": [],
                  "globalConstraints": {"maxVelocity": 2, "maxAcceleration": 2, "maxAngularVelocity": 540,
                                        "maxAngularAcceleration": 720, "nominalVoltage": 12.0, "unlimited": false},
                  "goalEndState": {"velocity": 0, "rotation": 150.0}, "reversed": false, "folder": null,
                  "idealStartingState": {"velocity": 0, "rotation": 93.7}, "useDefaultConstraints": false}
                """);
        PathPlannerPath divert = Region.pathFromJson(json);
        assertEquals(1, divert.getRotationTargets().size());
        var states = divert.getIdealTrajectory(configForTests()).orElseThrow().getStates();
        assertEquals(93.7, states.get(0).pose.getRotation().getDegrees(), 0.5);
        assertEquals(93.7, states.get(1).pose.getRotation().getDegrees(), 2.0);
    }

    @Test
    public void aMainPathWithARotationTargetAtTheStartIsCleanedUp() {
        PathPlannerPath path = new PathPlannerPath(
                PathPlannerPath.waypointsFromPoses(new Pose2d(2, 4, Rotation2d.kZero), new Pose2d(8, 4, Rotation2d.kZero)),
                List.of(new RotationTarget(0.0, Rotation2d.fromDegrees(45)), new RotationTarget(0.5, Rotation2d.fromDegrees(90))),
                List.<PointTowardsZone>of(), List.<ConstraintsZone>of(), List.<EventMarker>of(), new PathConstraints(2, 2, 6, 6),
                new com.pathplanner.lib.path.IdealStartingState(0, Rotation2d.fromDegrees(45)), new GoalEndState(0, Rotation2d.kZero), false);
        path.name = "test";
        path.preventFlipping = true;
        PathPlannerPath cleaned = PathTools.withoutStartRotationTarget(path);
        assertEquals(1, cleaned.getRotationTargets().size());
        assertEquals("test", cleaned.name);
        assertTrue(cleaned.preventFlipping);
        var states = cleaned.getIdealTrajectory(configForTests()).orElseThrow().getStates();
        assertEquals(45, states.get(0).pose.getRotation().getDegrees(), 0.5);
        // nothing to clean: the same path
        PathPlannerPath plain = straightPath();
        assertTrue(PathTools.withoutStartRotationTarget(plain) == plain);
    }
}
