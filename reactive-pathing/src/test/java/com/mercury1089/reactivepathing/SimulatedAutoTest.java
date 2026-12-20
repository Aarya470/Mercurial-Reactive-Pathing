package com.mercury1089.reactivepathing;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.mercury1089.detection.Camera;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.pathplanner.lib.util.FlippingUtil;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Runs whole autos on a simulated robot: real PathPlanner paths, followed by PathPlanner's real
 * path follower, with fake cameras that "see" robots and game pieces where the test puts them.
 */
public class SimulatedAutoTest extends SimulatedRobotTest {

    @Test
    public void aPathWithNoRegionsIsAPlainPathPlannerPath() {
        Command command = ReactivePathing.commandForPath(straightPath());
        assertTrue(command instanceof FollowPathCommand);
    }

    @Test
    public void withNothingInTheWayItJustDrivesThePath() throws Exception {
        useCameras();
        double plainTime = run(ReactivePathing.followPath(straightPath()), 20);
        drive.pose = new Pose2d(2, 4, Rotation2d.kZero);

        List<Region> regions = List.of(robotRegion(1.5, Region.Action.CONTINUE, Region.Team.ANY, null));
        double time = run(new ReactivePathCommand(straightPath(), regions), 20);
        assertEndsAt(8, 4);
        assertEquals(plainTime, time, 0.2);
    }

    @Test
    public void waitsForARobotThenGoesOn() throws Exception {
        useCameras();
        robotsOnField.add(new Translation2d(4.2, 4.1));

        List<Region> regions = List.of(robotRegion(1.5, Region.Action.CONTINUE, Region.Team.ANY, null));
        run(new ReactivePathCommand(straightPath(), regions), 20);
        assertEndsAt(8, 4);
        assertTrue(timeStoppedInRegion >= 1.4, "stopped " + timeStoppedInRegion + " s at the region end");
    }

    @Test
    public void divertsIfTheRobotIsStillThereAfterWaiting() throws Exception {
        useCameras();
        robotsOnField.add(new Translation2d(4.2, 4.1));

        List<Region> regions = List.of(robotRegion(1.0, Region.Action.DIVERT, Region.Team.ANY, divertPath()));
        run(new ReactivePathCommand(straightPath(), regions), 25);
        assertEndsAt(5.5, 7);
    }

    @Test
    public void goesOnInsteadOfDivertingIfTheRobotLeaves() throws Exception {
        useCameras();
        robotsOnField.add(new Translation2d(4.2, 4.1));
        List<Region> regions = List.of(robotRegion(1.0, Region.Action.DIVERT, Region.Team.ANY, divertPath()));
        Command auto = new ReactivePathCommand(straightPath(), regions);

        CommandScheduler.getInstance().schedule(auto);
        for (int i = 0; i < 400 && timeStoppedInRegion < 0.2; i++) {
            drive.step(0.02);
            SimHooks.stepTiming(0.02);
            DriverStationSim.notifyNewData();
            DriverStation.refreshData();
            CommandScheduler.getInstance().run();
            boolean standingStill = Math.abs(drive.speeds.vxMetersPerSecond) < 0.01;
            if (standingStill && Math.abs(drive.pose.getX() - 5) < 0.3) {
                timeStoppedInRegion += 0.02;
            }
        }
        assertTrue(timeStoppedInRegion >= 0.2, "should have stopped at the region end");
        // the robot drives off to the side where the camera can see it go (a robot that just
        // vanishes 0.8 m away may only be lost by the camera, so that one would still count)
        for (int i = 0; i < 30; i++) {
            robotsOnField.set(0, new Translation2d(4.2, 4.1 + 0.05 * (i + 1)));
            drive.step(0.02);
            SimHooks.stepTiming(0.02);
            DriverStationSim.notifyNewData();
            DriverStation.refreshData();
            CommandScheduler.getInstance().run();
        }
        robotsOnField.clear();
        run(auto, 20);
        assertEndsAt(8, 4);
    }

    @Test
    public void opponentRegionsIgnoreRobotsOfUnknownColor() throws Exception {
        useCameras();
        robotsOnField.add(new Translation2d(4.2, 4.1));

        List<Region> regions = List.of(robotRegion(1.5, Region.Action.CONTINUE, Region.Team.OPPONENT, null));
        run(new ReactivePathCommand(straightPath(), regions), 20);
        assertEndsAt(8, 4);
        assertTrue(timeStoppedInRegion < 0.2, "should not have stopped");
    }

    @Test
    public void picksUpAGamePieceInTheZoneThenFinishesThePath() throws Exception {
        useCameras();
        piecesOnField.add(new Translation2d(4.5, 5));

        run(new ReactivePathCommand(straightPath(), List.of(pieceRegion(zoneAroundPiece()))), 30);
        assertTrue(intakeRan, "the intake should have run");
        assertTrue(closestToPiece < 0.3, "drove to the piece, closest " + closestToPiece);
        assertEndsAt(8, 4);
    }

    @Test
    public void ignoresAGamePieceOutsideTheZone() throws Exception {
        useCameras();
        piecesOnField.add(new Translation2d(4.5, 7.5));

        run(new ReactivePathCommand(straightPath(), List.of(pieceRegion(zoneAroundPiece()))), 20);
        assertFalse(intakeRan);
        assertEndsAt(8, 4);
    }

    static PathPlannerPath outAndBackPath() {
        PathPlannerPath path =
                new PathPlannerPath(
                        PathPlannerPath.waypointsFromPoses(
                                new Pose2d(2, 4, Rotation2d.kZero),
                                new Pose2d(5.5, 5.5, Rotation2d.fromDegrees(90)),
                                new Pose2d(2, 4.1, Rotation2d.k180deg)),
                        new PathConstraints(2, 2, 6, 6),
                        null,
                        new GoalEndState(0, Rotation2d.kZero));
        path.name = "test";
        return path;
    }

    @Test
    public void anOutAndBackPathDoesNotJumpToTheWayBack() throws Exception {
        useCameras();
        drive.pose = new Pose2d(2, 4.07, Rotation2d.kZero);
        piecesOnField.add(new Translation2d(4.5, 5));
        Region onTheWayOut = new Region(0.1, 0.9, Region.Trigger.GAME_PIECE, Region.Team.ANY, 0, Region.Action.CONTINUE, null, zoneAroundPiece());

        run(new ReactivePathCommand(outAndBackPath(), List.of(onTheWayOut)), 40);
        assertTrue(intakeRan, "should have picked up the piece on the way out");
        assertEndsAt(2, 4.1);
    }

    @Test
    public void aRegionAtTheVeryEndOfThePathStillWorks() throws Exception {
        useCameras();
        robotsOnField.add(new Translation2d(7.8, 4.3));
        PathPlannerPath divert =
                new PathPlannerPath(
                        PathPlannerPath.waypointsFromPoses(
                                new Pose2d(8, 4.5, Rotation2d.fromDegrees(90)), new Pose2d(8, 6.5, Rotation2d.fromDegrees(90))),
                        new PathConstraints(2, 2, 6, 6),
                        null,
                        new GoalEndState(0, Rotation2d.kZero));
        Region atTheEnd = new Region(0.8, 1.0, Region.Trigger.ROBOT, Region.Team.ANY, 0, Region.Action.DIVERT, divert, List.of());

        run(new ReactivePathCommand(straightPath(), List.of(atTheEnd)), 30);
        assertEndsAt(8, 6.5);
    }

    @Test
    public void anAutoCanRunTheIntakeAlongsideTheReactivePath() throws Exception {
        useCameras();
        piecesOnField.add(new Translation2d(4.5, 5));
        boolean[] autoIntakeRan = {false};
        Command path = new ReactivePathCommand(straightPath(), List.of(pieceRegion(zoneAroundPiece())));

        Command auto = Commands.deadline(path, Commands.run(() -> autoIntakeRan[0] = true, intake));

        run(auto, 30);
        assertTrue(autoIntakeRan[0], "the auto's own intake command ran");
        assertTrue(intakeRan, "ours ran too, run by the path command because the auto owns the intake");
        assertTrue(closestToPiece < 0.3, "drove to the piece, closest " + closestToPiece);
        assertEndsAt(8, 4);
    }

    @Test
    public void anIntakeMethodThatReturnsTheSameCommandEachTimeWorks() throws Exception {
        Command sharedIntake = Commands.run(() -> intakeRan = true, intake);
        ReactivePathing.watchForRobots(Camera.simulated(() -> robotsOnField, () -> List.of()));
        ReactivePathing.pickUpGamePieces(
                Camera.simulated(() -> List.of(), () -> piecesOnField),
                () -> sharedIntake,
                () -> drive.pose.getTranslation().getDistance(new Translation2d(4.5, 5)) < 0.3);

        for (int i = 0; i < 2; i++) {
            drive.pose = new Pose2d(2, 4, Rotation2d.kZero);
            piecesOnField.add(new Translation2d(4.5, 5));
            closestToPiece = Double.POSITIVE_INFINITY;
            intakeRan = false;
            run(new ReactivePathCommand(straightPath(), List.of(pieceRegion(zoneAroundPiece()))), 30);
            assertTrue(intakeRan, "the intake ran in run " + (i + 1));
            assertFalse(sharedIntake.isScheduled(), "the intake was stopped after the pickup");
            assertEndsAt(8, 4);
        }
    }

    @Test
    public void worksOnTheRedAlliance() throws Exception {
        DriverStationSim.setAllianceStationId(AllianceStationID.Red1);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        ReactivePathing.reset();
        configure(true);
        useCameras();

        drive.pose = new Pose2d(FlippingUtil.flipFieldPosition(new Translation2d(2, 4)), Rotation2d.k180deg);
        robotsOnField.add(FlippingUtil.flipFieldPosition(new Translation2d(4.2, 4.1)));
        regionEnd = FlippingUtil.flipFieldPosition(new Translation2d(5, 4));

        List<Region> regions = List.of(robotRegion(1.5, Region.Action.CONTINUE, Region.Team.ANY, null));
        run(new ReactivePathCommand(straightPath(), regions), 20);
        Translation2d end = FlippingUtil.flipFieldPosition(new Translation2d(8, 4));
        assertEndsAt(end.getX(), end.getY());
        assertTrue(timeStoppedInRegion >= 1.4, "stopped " + timeStoppedInRegion + " s at the region end");
    }

    @Test
    public void canDivertAfterAPickup() throws Exception {
        useCameras();
        piecesOnField.add(new Translation2d(4.5, 5));
        Region pickupThenDivert =
                new Region(0.2, 0.6, Region.Trigger.GAME_PIECE, Region.Team.ANY, 0, Region.Action.DIVERT,
                        divertPath(), zoneAroundPiece());

        run(new ReactivePathCommand(straightPath(), List.of(pickupThenDivert)), 30);
        assertTrue(intakeRan);
        assertEndsAt(5.5, 7);
    }

    @Test
    public void mirroredRegionsMirrorTheirZonesAndDivertPaths() {
        Region region = pieceRegion(zoneAroundPiece());
        Region withDivert = robotRegion(0, Region.Action.DIVERT, Region.Team.ANY, divertPath());
        List<Region> mirrored = Region.mirror(List.of(region, withDivert));
        double fieldY = FlippingUtil.fieldSizeY;
        assertEquals(fieldY - 4.2, mirrored.get(0).pickupZone.get(0).getY(), 1e-9);
        assertEquals(fieldY - 7, mirrored.get(1).divertPath.getWaypoints().get(1).anchor().getY(), 1e-9);
    }

    @Test
    public void theIntakeRunsWhenTheAutoUsesTheIntakeLater() throws Exception {
        useCameras();
        piecesOnField.add(new Translation2d(4.5, 5));
        Command path = new ReactivePathCommand(straightPath(), List.of(pieceRegion(zoneAroundPiece())));

        Command auto = Commands.sequence(path, Commands.runOnce(() -> {}, intake));

        run(auto, 30);
        assertTrue(intakeRan, "the intake ran during the pickup");
        assertEndsAt(8, 4);
    }

    @Test
    public void aPickupNeverCancelsTheAuto() throws Exception {
        ReactivePathing.watchForRobots(Camera.simulated(() -> robotsOnField, () -> List.of()));
        ReactivePathing.pickUpGamePieces(
                Camera.simulated(() -> List.of(), () -> piecesOnField),
                () -> Commands.run(() -> intakeRan = true, intake, drive),
                () -> drive.pose.getTranslation().getDistance(new Translation2d(4.5, 5)) < 0.3);
        piecesOnField.add(new Translation2d(4.5, 5));

        Command auto = new ReactivePathCommand(straightPath(), List.of(pieceRegion(zoneAroundPiece())));
        run(auto, 30);
        assertEndsAt(8, 4);
    }

    // the robot drops out of the picture just before the region's end, 0.6 m from us. the camera may
    // just have lost it (too close to see), so it still counts and we wait the full time
    @Test
    public void aRobotThatDropsOutOfThePictureJustBeforeTheRegionEndStillCounts() throws Exception {
        useCameras();
        robotsOnField.add(new Translation2d(4.2, 4.1));
        List<Region> regions = List.of(robotRegion(1.5, Region.Action.CONTINUE, Region.Team.ANY, null));
        Command auto = new ReactivePathCommand(straightPath(), regions);
        CommandScheduler.getInstance().schedule(auto);
        for (int i = 0; i < 500 && drive.pose.getX() < 4.8; i++) {
            drive.step(0.02);
            SimHooks.stepTiming(0.02);
            DriverStationSim.notifyNewData();
            DriverStation.refreshData();
            CommandScheduler.getInstance().run();
        }
        robotsOnField.clear();
        run(auto, 20);
        assertTrue(timeStoppedInRegion >= 1.4, "should wait, but stopped " + timeStoppedInRegion + " s");
        assertEndsAt(8, 4);
    }

    @Test
    public void aRobotLongGoneBeforeTheRegionDoesNotCount() throws Exception {
        useCameras();
        robotsOnField.add(new Translation2d(4.2, 4.1));
        List<Region> regions = List.of(robotRegion(1.5, Region.Action.CONTINUE, Region.Team.ANY, null));
        Command auto = new ReactivePathCommand(straightPath(), regions);
        CommandScheduler.getInstance().schedule(auto);
        for (int i = 0; i < 500 && drive.pose.getX() < 2.3; i++) {
            drive.step(0.02);
            SimHooks.stepTiming(0.02);
            DriverStationSim.notifyNewData();
            DriverStation.refreshData();
            CommandScheduler.getInstance().run();
        }
        robotsOnField.clear();
        run(auto, 20);
        assertTrue(timeStoppedInRegion < 0.5, "shouldn't wait, but stopped " + timeStoppedInRegion + " s");
    }

    @Test
    public void aRobotBesideThePathCloseEnoughToHitCounts() throws Exception {
        useCameras();
        robotsOnField.add(new Translation2d(4.2, 4.8));

        List<Region> regions = List.of(robotRegion(1.5, Region.Action.CONTINUE, Region.Team.ANY, null));
        run(new ReactivePathCommand(straightPath(), regions), 20);
        assertTrue(timeStoppedInRegion >= 1.4, "should wait, but stopped " + timeStoppedInRegion + " s");
    }

    @Test
    public void aRobotBesideThePathWithRoomToPassDoesNotCount() throws Exception {
        useCameras();
        robotsOnField.add(new Translation2d(4.2, 5.2));

        List<Region> regions = List.of(robotRegion(1.5, Region.Action.CONTINUE, Region.Team.ANY, null));
        run(new ReactivePathCommand(straightPath(), regions), 20);
        assertTrue(timeStoppedInRegion < 0.5, "shouldn't wait, but stopped " + timeStoppedInRegion + " s");
    }

    @Test
    public void aRobotAwayFromTheRegionDoesNotCount() throws Exception {
        useCameras();
        robotsOnField.add(new Translation2d(4.2, 6.5));

        List<Region> regions = List.of(robotRegion(1.5, Region.Action.CONTINUE, Region.Team.ANY, null));
        run(new ReactivePathCommand(straightPath(), regions), 20);
        assertEndsAt(8, 4);
        assertTrue(timeStoppedInRegion < 0.5, "didn't stop, but stopped " + timeStoppedInRegion + " s");
    }

    @Test
    public void theSwitchTurnsReactingOff() throws Exception {
        useCameras();
        robotsOnField.add(new Translation2d(4.2, 4.1));
        boolean[] on = {false};
        ReactivePathing.reactOnlyWhen(() -> on[0]);

        List<Region> regions = List.of(robotRegion(1.5, Region.Action.CONTINUE, Region.Team.ANY, null));
        Command auto = new ReactivePathCommand(straightPath(), regions);
        run(auto, 20);
        assertEndsAt(8, 4);
        assertTrue(timeStoppedInRegion < 0.5, "switched off, so it shouldn't wait, but waited " + timeStoppedInRegion + " s");

        on[0] = true;
        drive.pose = new Pose2d(2, 4, Rotation2d.kZero);
        timeStoppedInRegion = 0;
        run(auto, 20);
        assertTrue(timeStoppedInRegion >= 1.4, "switched on, so it should wait, but waited " + timeStoppedInRegion + " s");
    }

    @Test
    public void aMissingSwitchMeansAlwaysOn() throws Exception {
        useCameras();
        robotsOnField.add(new Translation2d(4.2, 4.1));
        ReactivePathing.reactOnlyWhen(null);
        run(new ReactivePathCommand(straightPath(), List.of(robotRegion(1.5, Region.Action.CONTINUE, Region.Team.ANY, null))), 20);
        assertEndsAt(8, 4);
        assertTrue(timeStoppedInRegion >= 1.4, "no switch, so it should wait, but waited " + timeStoppedInRegion + " s");
    }

    @Test
    public void aBrokenSwitchDoesNotStopTheAuto() throws Exception {
        useCameras();
        ReactivePathing.reactOnlyWhen(() -> { throw new RuntimeException("dashboard gone"); });
        run(new ReactivePathCommand(straightPath(), List.of(robotRegion(1.5, Region.Action.CONTINUE, Region.Team.ANY, null))), 20);
        assertEndsAt(8, 4);
    }

    @Test
    public void aPathThatIsNeverFlippedKeepsItsRegionsInPlaceOnRed() throws Exception {
        configure(true);
        useCameras();
        robotsOnField.add(new Translation2d(4.2, 4.1));
        PathPlannerPath path = straightPath();
        path.preventFlipping = true;
        List<Region> regions = List.of(robotRegion(1.5, Region.Action.CONTINUE, Region.Team.ANY, null));
        run(new ReactivePathCommand(path, regions), 20);
        assertTrue(timeStoppedInRegion >= 1.4, "should wait, but stopped " + timeStoppedInRegion + " s");
        assertEndsAt(8, 4);
    }
}
