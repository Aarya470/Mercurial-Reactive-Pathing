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

/** A simulated robot for tests: a perfect drivetrain, fake cameras and an intake. */
public abstract class SimulatedRobotTest extends WpilibTest {
    static class SimDrive extends SubsystemBase {
        Pose2d pose = new Pose2d(2, 4, Rotation2d.kZero);
        ChassisSpeeds speeds = new ChassisSpeeds();

        void drive(ChassisSpeeds robotRelative) {
            speeds = robotRelative;
        }

        void step(double seconds) {
            pose =
                    pose.exp(
                            new Twist2d(
                                    speeds.vxMetersPerSecond * seconds,
                                    speeds.vyMetersPerSecond * seconds,
                                    speeds.omegaRadiansPerSecond * seconds));
        }
    }

    static class SimIntake extends SubsystemBase {}

    SimDrive drive;
    SimIntake intake;
    List<Translation2d> robotsOnField;
    List<Translation2d> piecesOnField;
    boolean intakeRan;
    double closestToPiece;
    double timeStoppedInRegion;
    Translation2d regionEnd;

    @BeforeEach
    public void setUp() {
        ReactivePathing.reset();
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        SimHooks.pauseTiming();
        DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
        DriverStationSim.setAutonomous(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.setDsAttached(true);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();

        drive = new SimDrive();
        intake = new SimIntake();
        robotsOnField = new ArrayList<>();
        piecesOnField = new ArrayList<>();
        intakeRan = false;
        closestToPiece = Double.POSITIVE_INFINITY;
        timeStoppedInRegion = 0;
        regionEnd = new Translation2d(5, 4);

        configure(false);
    }

    void configure(boolean onRed) {
        ModuleConfig module = new ModuleConfig(0.048, 4.5, 1.2, DCMotor.getKrakenX60(1).withReduction(6.14), 60, 1);
        RobotConfig config =
                new RobotConfig(
                        50,
                        6,
                        module,
                        new Translation2d(0.3, 0.3),
                        new Translation2d(0.3, -0.3),
                        new Translation2d(-0.3, 0.3),
                        new Translation2d(-0.3, -0.3));
        ReactivePathing.configure(
                () -> drive.pose,
                (pose) -> drive.pose = pose,
                () -> drive.speeds,
                (speeds) -> drive.drive(speeds),
                new PPHolonomicDriveController(new PIDConstants(5, 0, 0), new PIDConstants(5, 0, 0)),
                config,
                () -> onRed,
                drive);
    }

    @AfterEach
    public void tearDown() {
        CommandScheduler.getInstance().cancelAll();
        SimHooks.resumeTiming();
    }

    static PathPlannerPath straightPath() {
        PathPlannerPath path =
                new PathPlannerPath(
                        PathPlannerPath.waypointsFromPoses(
                                new Pose2d(2, 4, Rotation2d.kZero), new Pose2d(8, 4, Rotation2d.kZero)),
                        new PathConstraints(2, 2, 6, 6),
                        null,
                        new GoalEndState(0, Rotation2d.kZero));
        path.name = "test";
        return path;
    }

    static PathPlannerPath divertPath() {
        return new PathPlannerPath(
                PathPlannerPath.waypointsFromPoses(
                        new Pose2d(5.5, 4.5, Rotation2d.fromDegrees(90)), new Pose2d(5.5, 7, Rotation2d.fromDegrees(90))),
                new PathConstraints(2, 2, 6, 6),
                null,
                new GoalEndState(0, Rotation2d.kZero));
    }

    static Region robotRegion(double waitSeconds, Region.Action action, Region.Team team, PathPlannerPath divert) {
        return new Region(0.3, 0.5, Region.Trigger.ROBOT, team, waitSeconds, action, divert, List.of());
    }

    static Region pieceRegion(List<Translation2d> zone) {
        return new Region(0.2, 0.6, Region.Trigger.GAME_PIECE, Region.Team.ANY, 0, Region.Action.CONTINUE, null, zone);
    }

    static List<Translation2d> zoneAroundPiece() {
        return List.of(new Translation2d(3.7, 4.2), new Translation2d(5.3, 4.2), new Translation2d(5.3, 5.8), new Translation2d(3.7, 5.8));
    }

    void useCameras() {
        Camera robots = Camera.simulated(() -> robotsOnField, () -> List.of());
        Camera pieces = Camera.simulated(() -> List.of(), () -> piecesOnField);
        ReactivePathing.watchForRobots(robots);
        ReactivePathing.pickUpGamePieces(
                pieces,
                () -> Commands.run(() -> intakeRan = true, intake),
                () -> drive.pose.getTranslation().getDistance(new Translation2d(4.5, 5)) < 0.3);
    }

    double run(Command command, double maxSeconds) throws InterruptedException {
        CommandScheduler.getInstance().schedule(command);
        double time = 0;
        while (time < maxSeconds) {
            drive.step(0.02);
            SimHooks.stepTiming(0.02);
            DriverStationSim.notifyNewData();
            DriverStation.refreshData();
            CommandScheduler.getInstance().run();
            time += 0.02;

            if (!piecesOnField.isEmpty()) {
                closestToPiece = Math.min(closestToPiece, drive.pose.getTranslation().getDistance(piecesOnField.get(0)));
                if (closestToPiece < 0.3) {
                    piecesOnField.clear();
                }
            }
            boolean standingStill = Math.abs(drive.speeds.vxMetersPerSecond) < 0.01;
            boolean atRegionEnd = drive.pose.getTranslation().getDistance(regionEnd) < 0.3;
            if (standingStill && atRegionEnd) {
                timeStoppedInRegion += 0.02;
            }

            if (!command.isScheduled()) {
                return time;
            }
            Thread.sleep(1);
        }
        return time;
    }

    void assertEndsAt(double x, double y) {
        assertEquals(x, drive.pose.getX(), 0.25, "x at the end");
        assertEquals(y, drive.pose.getY(), 0.25, "y at the end");
    }

}
