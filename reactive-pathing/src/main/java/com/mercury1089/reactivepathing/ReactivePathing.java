package com.mercury1089.reactivepathing;

import com.mercury1089.detection.Camera;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.commands.PathfindThenFollowPath;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PathFollowingController;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.DeferredCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.util.List;
import java.util.Set;
import java.util.function.BiConsumer;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Reactive Autonomous Pathing: makes PathPlanner autos react to what the cameras see, using the
 * regions you draw in the Mercurial app.
 *
 * <p>Setup, in RobotContainer:
 *
 * <ol>
 *   <li>Replace {@code AutoBuilder.configure(...)} with {@code ReactivePathing.configure(...)}, with
 *       the same arguments.
 *   <li>Give it cameras: {@code ReactivePathing.watchForRobots(camera)} and {@code
 *       ReactivePathing.pickUpGamePieces(camera, intake::intakeCommand, intake::hasPiece)}.
 *   <li>Build autos the normal PathPlanner way, for example with {@code
 *       AutoBuilder.buildAutoChooser()}.
 * </ol>
 */
public class ReactivePathing {
    static Supplier<Pose2d> robotPose = null;
    static Supplier<ChassisSpeeds> robotSpeeds = null;
    static BiConsumer<ChassisSpeeds, DriveFeedforwards> drive = null;
    static PathFollowingController controller = null;
    static RobotConfig robotConfig = null;
    static BooleanSupplier shouldFlip = () -> false;
    static Subsystem[] driveSubsystems = new Subsystem[0];
    static Camera robotCamera = null;
    static Camera gamePieceCamera = null;
    static Supplier<Command> intakeCommand = null;
    static BooleanSupplier hasGamePiece = null;
    static boolean intakeOnBack = false;
    static BooleanSupplier reactingOn = () -> true;
    static DoubleSupplier[] driverSticks = null;
    static boolean byProgress = false;
    static double progressPositionTolerance = 0.05;
    static double progressRotationTolerance = 3.0;
    static double progressStuckSeconds = 2.0;

    private ReactivePathing() {}

    /**
     * Set up path following. Use this instead of {@code AutoBuilder.configure(...)}, with the same
     * arguments. Paths with regions then react to the cameras, and all other paths run like normal.
     */
    public static void configure(
            Supplier<Pose2d> poseSupplier,
            Consumer<Pose2d> resetPose,
            Supplier<ChassisSpeeds> robotRelativeSpeedsSupplier,
            BiConsumer<ChassisSpeeds, DriveFeedforwards> output,
            PathFollowingController controller,
            RobotConfig robotConfig,
            BooleanSupplier shouldFlipPath,
            Subsystem... driveRequirements) {
        ReactivePathing.robotPose = poseSupplier;
        ReactivePathing.robotSpeeds = robotRelativeSpeedsSupplier;
        ReactivePathing.drive = output;
        ReactivePathing.controller = controller;
        ReactivePathing.robotConfig = robotConfig;
        ReactivePathing.shouldFlip = shouldFlipPath;
        ReactivePathing.driveSubsystems = driveRequirements;
        giveCamerasThePose();

        Pathfinding.ensureInitialized();

        AutoBuilder.configureCustom((path) -> commandForPath(path), poseSupplier, resetPose, shouldFlipPath, robotConfig.isHolonomic);
    }

    /** The same as the other configure(...), for drivetrains that don't use feedforwards. */
    public static void configure(
            Supplier<Pose2d> poseSupplier,
            Consumer<Pose2d> resetPose,
            Supplier<ChassisSpeeds> robotRelativeSpeedsSupplier,
            Consumer<ChassisSpeeds> output,
            PathFollowingController controller,
            RobotConfig robotConfig,
            BooleanSupplier shouldFlipPath,
            Subsystem... driveRequirements) {
        configure(poseSupplier, resetPose, robotRelativeSpeedsSupplier, (speeds, feedforwards) -> output.accept(speeds),
                controller, robotConfig, shouldFlipPath, driveRequirements);
    }

    /** Use this camera for "robot in the way" regions. */
    public static void watchForRobots(Camera camera) {
        robotCamera = camera;
        warnIfNoClasses(camera);
        giveCamerasThePose();
    }

    /**
     * Use this camera and intake for "game piece" regions. In a region, the robot drives to a game
     * piece seen inside the orange zone with the intake running, then goes back to the path.
     *
     * @param camera the camera that sees game pieces (it can be the same camera as for robots)
     * @param intakeCommand makes the command that runs the intake, such as {@code
     *     intake::intakeCommand}
     * @param hasGamePiece true once the piece is in, such as a beam break. Can be null: then the
     *     intake runs for half a second after reaching the piece.
     */
    public static void pickUpGamePieces(Camera camera, Supplier<Command> intakeCommand, BooleanSupplier hasGamePiece) {
        gamePieceCamera = camera;
        ReactivePathing.intakeCommand = intakeCommand;
        ReactivePathing.hasGamePiece = hasGamePiece;
        warnIfNoClasses(camera);
        giveCamerasThePose();
    }

    /** Call this if the intake is on the back of the robot, so the robot backs onto pieces. */
    public static void intakeIsOnBack() {
        intakeOnBack = true;
    }

    /**
     * A switch for reacting. It is checked once, when each path starts: if it is false, that path
     * runs like a normal path and ignores its regions. Without a switch (or with null), paths always
     * react. For example, a dashboard switch:
     *
     * <pre>{@code
     * SmartDashboard.putBoolean("React to cameras", true);
     * ReactivePathing.reactOnlyWhen(() -> SmartDashboard.getBoolean("React to cameras", true));
     * }</pre>
     */
    public static void reactOnlyWhen(BooleanSupplier on) {
        if (on == null) {
            reactingOn = () -> true;
        } else {
            reactingOn = on;
        }
    }

    /**
     * Follow every path by how far along it the robot is, instead of by time. Normally (like
     * PathPlanner) a path is a schedule: each moment the robot aims for where the schedule says it
     * should be, and the path ends when the time is up. If the robot is bumped or slowed down, it
     * chases a point that has moved on, and it can end the path short of its end.
     *
     * <p>With this on, the robot aims for the part of the path it has actually reached, event
     * markers run when the robot passes them, and a path only ends when the robot is at its end
     * (within 5 cm and 3 degrees). A slow robot just takes longer. If the robot stops moving before
     * the end for 2 seconds, for example it is pinned, the path gives up so the auto doesn't freeze.
     * Your PID values and paths stay the same. Call it once, next to configure(...).
     */
    public static void followByProgress() {
        followByProgress(0.05, 3.0, 2.0);
    }

    /**
     * The same, with your own tolerances.
     *
     * @param positionToleranceMeters how close to the end the robot must be for the path to end
     * @param rotationToleranceDegrees how close to the end rotation it must be (swerve only)
     * @param stuckSeconds give up on a path if the robot hasn't moved for this long before its end
     */
    public static void followByProgress(double positionToleranceMeters, double rotationToleranceDegrees, double stuckSeconds) {
        byProgress = true;
        progressPositionTolerance = positionToleranceMeters;
        progressRotationTolerance = rotationToleranceDegrees;
        progressStuckSeconds = stuckSeconds;
    }

    /** Follow paths by time again, like PathPlanner does. This is the default. */
    public static void followByTime() {
        byProgress = false;
    }

    /**
     * In teleop, end the automatic commands below as soon as the driver moves one of these sticks, so
     * the driver can always take over. Give it the sticks your drive command uses:
     *
     * <pre>{@code
     * ReactivePathing.stopWhenDriverMoves(driver::getLeftX, driver::getLeftY, driver::getRightX);
     * }</pre>
     *
     * A stick counts as moved past 0.15. It only starts counting once the sticks have been in the
     * middle, so pushing a stick while pressing the button doesn't end it at once. To start again
     * after taking over, let go of the button and press it again.
     */
    public static void stopWhenDriverMoves(DoubleSupplier... sticks) {
        driverSticks = sticks;
    }

    /**
     * Drive to a pose, going around the field's obstacles and around robots the camera sees (see
     * {@link #watchForRobots}). Use this instead of {@code AutoBuilder.pathfindToPose(...)}, which
     * doesn't work after {@link #configure}. For a button: {@code
     * driver.a().whileTrue(ReactivePathing.pathfindToPose(pose, constraints))}.
     */
    public static Command pathfindToPose(Pose2d pose, PathConstraints constraints) {
        return pathfindToPose(pose, constraints, 0.0);
    }

    /** The same, arriving at this speed, in meters per second. */
    public static Command pathfindToPose(Pose2d pose, PathConstraints constraints, double endSpeed) {
        checkConfigured();
        return new DriverCommand(driveAroundRobots(pose, constraints, endSpeed));
    }

    /** Drive to a pose drawn on the blue side. On the red alliance, it is flipped to red. */
    public static Command pathfindToPoseFlipped(Pose2d bluePose, PathConstraints constraints) {
        return pathfindToPoseFlipped(bluePose, constraints, 0.0);
    }

    /** The same, arriving at this speed, in meters per second. */
    public static Command pathfindToPoseFlipped(Pose2d bluePose, PathConstraints constraints, double endSpeed) {
        checkConfigured();
        return new DriverCommand(new DeferredCommand(() -> driveAroundRobots(flipIfRed(bluePose), constraints, endSpeed), Set.of(driveSubsystems)));
    }

    /**
     * Drive to the start of a path, going around the field's obstacles and robots the camera sees,
     * then follow the path. The path's regions work like in an auto: wait for a robot, divert, pick
     * up a game piece. The robot stops at the start of the path before following it.
     */
    public static Command pathfindThenFollowPath(PathPlannerPath path, PathConstraints constraints) {
        checkConfigured();
        Command getToTheStart = new DeferredCommand(() -> driveAroundRobots(startOf(path), constraints, 0.0), Set.of(driveSubsystems));
        return new DriverCommand(new SequentialCommandGroup(getToTheStart, commandForPath(path)));
    }

    /** The same, with the name of a path file from the app, such as "Score". */
    public static Command pathfindThenFollowPath(String pathName, PathConstraints constraints) {
        checkConfigured();
        try {
            return pathfindThenFollowPath(PathPlannerPath.fromPathFile(pathName), constraints);
        } catch (Exception e) {
            DriverStation.reportError("Reactive Pathing: couldn't load the path \"" + pathName + "\": " + e.getMessage(), false);
            return new InstantCommand();
        }
    }

    /**
     * Drive to the closest game piece the camera sees, with the intake running, until the piece is
     * in. If the camera sees no piece, the robot holds still and keeps looking. It uses the camera
     * and intake from {@link #pickUpGamePieces}. For a button: {@code
     * driver.x().whileTrue(ReactivePathing.pickUpClosestGamePiece(2.0))}.
     *
     * <p>It ends when your beam break says the piece is in (so it ends at once if you already hold
     * one). Without a beam break, it ends after one try.
     *
     * @param maxSpeed the fastest it drives, in meters per second
     */
    public static Command pickUpClosestGamePiece(double maxSpeed) {
        checkConfigured();
        double farthest = 0;
        for (Translation2d module : robotConfig.moduleLocations) {
            double forward = module.getX();
            if (intakeOnBack) {
                forward = -forward;
            }
            farthest = Math.max(farthest, forward);
        }
        return pickUpClosestGamePiece(maxSpeed, farthest + 0.2);
    }

    /**
     * The same, saying how close the piece must be to the middle of the robot to count as reached,
     * in meters (about where your intake grabs it).
     */
    public static Command pickUpClosestGamePiece(double maxSpeed, double arriveDistance) {
        checkConfigured();
        if (gamePieceCamera == null) {
            DriverStation.reportError("Reactive Pathing: call pickUpGamePieces(...) before pickUpClosestGamePiece(...)", false);
            return new InstantCommand();
        }
        return new DriverCommand(new PickUpClosestCommand(maxSpeed, arriveDistance));
    }

    static Command plainPathfindToPose(Pose2d pose, PathConstraints constraints, double endSpeed) {
        checkConfigured();
        return new PathfindingCommand(pose, constraints, endSpeed, robotPose, robotSpeeds, drive, controller, robotConfig, driveSubsystems);
    }

    static Command plainPathfindToPoseFlipped(Pose2d bluePose, PathConstraints constraints) {
        return new DeferredCommand(() -> plainPathfindToPose(flipIfRed(bluePose), constraints, 0.0), Set.of(driveSubsystems));
    }

    private static Command driveAroundRobots(Pose2d pose, PathConstraints constraints, double endSpeed) {
        return new AvoidRobotsCommand(new PathfindOrStraightCommand(pose, constraints, endSpeed), pose.getTranslation());
    }

    static Command plainPathfindThenFollowPath(PathPlannerPath path, PathConstraints constraints) {
        checkConfigured();
        if (byProgress) {
            Command getToTheStart = new PathfindingCommand(path, constraints, robotPose, robotSpeeds, drive, controller, robotConfig, shouldFlip, driveSubsystems);
            return new SequentialCommandGroup(getToTheStart, followPath(path));
        }
        return new PathfindThenFollowPath(path, constraints, robotPose, robotSpeeds, drive, controller, robotConfig, shouldFlip, driveSubsystems);
    }

    private static Pose2d flipIfRed(Pose2d bluePose) {
        if (shouldFlip.getAsBoolean()) {
            return FlippingUtil.flipFieldPose(bluePose);
        }
        return bluePose;
    }

    static Pose2d startOf(PathPlannerPath path) {
        Pose2d start;
        if (path.getIdealStartingState() != null) {
            start = new Pose2d(path.getPoint(0).position, path.getIdealStartingState().rotation());
        } else {
            start = path.getStartingDifferentialPose();
        }
        if (shouldFlip.getAsBoolean() && !path.preventFlipping) {
            start = FlippingUtil.flipFieldPose(start);
        }
        return start;
    }

    static boolean isReactingOn() {
        try {
            return reactingOn.getAsBoolean();
        } catch (RuntimeException e) {
            DriverStation.reportError("Reactive Pathing: the reactOnlyWhen switch threw " + e, false);
            return true;
        }
    }

    static Command commandForPath(PathPlannerPath path) {
        boolean hasFile = path.name != null && !path.name.isEmpty() && !path.isChoreoPath();
        if (!hasFile) {
            return followPath(path);
        }
        List<Region> regions = Region.forPath(path);
        if (regions.isEmpty()) {
            return followPath(path);
        }
        for (Region region : regions) {
            if (region.divertPath != null) {
                region.divertPath.getIdealTrajectory(robotConfig);
            }
        }
        return new ReactivePathCommand(path, regions);
    }

    static Command followPath(PathPlannerPath path) {
        checkConfigured();
        if (byProgress) {
            return new FollowPathByProgressCommand(path);
        }
        return new FollowPathCommand(path, robotPose, robotSpeeds, drive, controller, robotConfig, shouldFlip, driveSubsystems);
    }

    static void stopDriving() {
        drive.accept(new ChassisSpeeds(), DriveFeedforwards.zeros(robotConfig.numModules));
    }

    private static void checkConfigured() {
        if (robotConfig == null) {
            throw new IllegalStateException("Call ReactivePathing.configure(...) in RobotContainer before building any autos.");
        }
    }

    private static void warnIfNoClasses(Camera camera) {
        if (camera != null && !camera.hasClassesSet()) {
            DriverStation.reportWarning("Reactive Pathing: a camera has no classes set, so it will never see robots or game pieces. "
                    + "Add robotClasses(...) or gamePieceClasses(...) to it.", false);
        }
    }

    private static void giveCamerasThePose() {
        if (robotPose == null) {
            return;
        }
        if (robotCamera != null) {
            robotCamera.usePose(robotPose);
        }
        if (gamePieceCamera != null) {
            gamePieceCamera.usePose(robotPose);
        }
    }

    static void reset() {
        robotPose = null;
        robotSpeeds = null;
        drive = null;
        controller = null;
        robotConfig = null;
        shouldFlip = () -> false;
        driveSubsystems = new Subsystem[0];
        robotCamera = null;
        gamePieceCamera = null;
        intakeCommand = null;
        hasGamePiece = null;
        intakeOnBack = false;
        reactingOn = () -> true;
        driverSticks = null;
        byProgress = false;
        progressPositionTolerance = 0.05;
        progressRotationTolerance = 3.0;
        progressStuckSeconds = 2.0;
        AutoBuilder.resetForTesting();
    }
}
