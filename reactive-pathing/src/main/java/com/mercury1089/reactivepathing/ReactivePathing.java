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
 * <p>Setup, in RobotContainer: swap {@code AutoBuilder.configure(...)} for {@code
 * ReactivePathing.configure(...)} (same arguments), give it your cameras with {@code
 * watchForRobots(...)} and {@code pickUpGamePieces(...)}, then build autos like normal.
 */
// This is the "front door". Everything a team calls is in here.
// It just saves the team's setup in the static fields below, and the other files read them.
public class ReactivePathing {
    // the drivetrain stuff, from configure(...)
    static Supplier<Pose2d> robotPose = null;
    static Supplier<ChassisSpeeds> robotSpeeds = null;
    static BiConsumer<ChassisSpeeds, DriveFeedforwards> drive = null;
    static PathFollowingController controller = null;
    static RobotConfig robotConfig = null;
    static BooleanSupplier shouldFlip = () -> false; // true on red alliance
    static Subsystem[] driveSubsystems = new Subsystem[0];

    // cameras and intake
    static Camera robotCamera = null;
    static Camera gamePieceCamera = null;
    static Supplier<Command> intakeCommand = null;
    static BooleanSupplier hasGamePiece = null; // the beam break (can be null)
    static boolean intakeOnBack = false;

    // switches
    static BooleanSupplier reactingOn = () -> true;
    static DoubleSupplier[] driverSticks = null;

    // follow by progress (the checkbox) and its settings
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

        // tell PathPlanner to ask us for every path command. paths with regions get our
        // ReactivePathCommand, everything else gets a normal path follower
        AutoBuilder.configureCustom((path) -> commandForPath(path), poseSupplier, resetPose, shouldFlipPath, robotConfig.isHolonomic);
    }

    /** Same thing, for drivetrains that don't use feedforwards. */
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
     * Use this camera and intake for "game piece" regions. The robot drives to a piece in the
     * orange zone with the intake on, then goes back to the path.
     *
     * @param camera the camera that sees pieces (can be the same one as for robots)
     * @param intakeCommand makes the intake command, like {@code intake::intakeCommand}
     * @param hasGamePiece true once the piece is in (a beam break). Can be null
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
     * An on/off switch for reacting, like a dashboard checkbox. It's checked when each path starts.
     * Off means the path ignores its regions and runs like normal.
     */
    public static void reactOnlyWhen(BooleanSupplier on) {
        if (on == null) {
            reactingOn = () -> true;
        } else {
            reactingOn = on;
        }
    }

    /**
     * Follow paths by how far the robot has gotten, not by time (the "task based" checkbox). A
     * bumped or slow robot just carries on from where it is, markers fire when it passes them, and
     * the path ends when the robot is actually at the end. Call it once, next to configure(...).
     */
    public static void followByProgress() {
        followByProgress(0.05, 3.0, 2.0);
    }

    /**
     * Same thing, with your own numbers.
     *
     * @param positionToleranceMeters how close to the end counts as "there"
     * @param rotationToleranceDegrees how close the rotation has to be (swerve only)
     * @param stuckSeconds give up if the robot hasn't moved for this long
     */
    public static void followByProgress(double positionToleranceMeters, double rotationToleranceDegrees, double stuckSeconds) {
        byProgress = true;
        progressPositionTolerance = positionToleranceMeters;
        progressRotationTolerance = rotationToleranceDegrees;
        progressStuckSeconds = stuckSeconds;
    }

    /** Back to following by time, like normal PathPlanner. This is the default. */
    public static void followByTime() {
        byProgress = false;
    }

    /**
     * In teleop, the button commands below stop as soon as the driver moves one of these sticks,
     * so the driver can always take over. Like {@code stopWhenDriverMoves(driver::getLeftX,
     * driver::getLeftY, driver::getRightX)}.
     */
    public static void stopWhenDriverMoves(DoubleSupplier... sticks) {
        driverSticks = sticks;
    }

    /**
     * Drive to a spot, going around field obstacles and robots the camera sees. Use it instead of
     * {@code AutoBuilder.pathfindToPose(...)}. Like {@code
     * driver.a().whileTrue(ReactivePathing.pathfindToPose(pose, constraints))}.
     */
    public static Command pathfindToPose(Pose2d pose, PathConstraints constraints) {
        return pathfindToPose(pose, constraints, 0.0);
    }

    /** Same thing, but arriving at this speed (m/s). */
    public static Command pathfindToPose(Pose2d pose, PathConstraints constraints, double endSpeed) {
        checkConfigured();
        return new DriverCommand(driveAroundRobots(pose, constraints, endSpeed));
    }

    /** Drive to a spot given on the blue side. On red it gets flipped over to red. */
    public static Command pathfindToPoseFlipped(Pose2d bluePose, PathConstraints constraints) {
        return pathfindToPoseFlipped(bluePose, constraints, 0.0);
    }

    /** Same thing, but arriving at this speed (m/s). */
    public static Command pathfindToPoseFlipped(Pose2d bluePose, PathConstraints constraints, double endSpeed) {
        checkConfigured();
        return new DriverCommand(new DeferredCommand(() -> driveAroundRobots(flipIfRed(bluePose), constraints, endSpeed), Set.of(driveSubsystems)));
    }

    /**
     * Drive to the start of a path (around robots), then drive the path. Its regions work just
     * like in auto.
     */
    public static Command pathfindThenFollowPath(PathPlannerPath path, PathConstraints constraints) {
        checkConfigured();
        Command getToTheStart = new DeferredCommand(() -> driveAroundRobots(startOf(path), constraints, 0.0), Set.of(driveSubsystems));
        return new DriverCommand(new SequentialCommandGroup(getToTheStart, commandForPath(path)));
    }

    /** Same thing, using the path's name from the app, like "Score". */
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
     * Drive to the closest game piece the camera sees with the intake on, until the beam break says
     * it's in. Like {@code driver.x().whileTrue(ReactivePathing.pickUpClosestGamePiece(2.0))}.
     *
     * @param maxSpeed top speed, in m/s
     */
    public static Command pickUpClosestGamePiece(double maxSpeed) {
        checkConfigured();
        // guess where the intake is: the edge of the robot (farthest wheel) plus 20 cm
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

    /** Same thing, saying how far from the middle of the robot the intake grabs (meters). */
    public static Command pickUpClosestGamePiece(double maxSpeed, double arriveDistance) {
        checkConfigured();
        if (gamePieceCamera == null) {
            DriverStation.reportError("Reactive Pathing: call pickUpGamePieces(...) before pickUpClosestGamePiece(...)", false);
            return new InstantCommand();
        }
        return new DriverCommand(new PickUpClosestCommand(maxSpeed, arriveDistance));
    }

    // ---------------------------------------------------------------- used by the other files

    // pathfind with no robot dodging (used inside ReactivePathCommand)
    static Command plainPathfindToPose(Pose2d pose, PathConstraints constraints, double endSpeed) {
        checkConfigured();
        return new PathfindingCommand(pose, constraints, endSpeed, robotPose, robotSpeeds, drive, controller, robotConfig, driveSubsystems);
    }

    static Command plainPathfindToPoseFlipped(Pose2d bluePose, PathConstraints constraints) {
        return new DeferredCommand(() -> plainPathfindToPose(flipIfRed(bluePose), constraints, 0.0), Set.of(driveSubsystems));
    }

    // pathfind that also dodges robots the camera sees
    private static Command driveAroundRobots(Pose2d pose, PathConstraints constraints, double endSpeed) {
        return new AvoidRobotsCommand(new PathfindOrStraightCommand(pose, constraints, endSpeed), pose.getTranslation());
    }

    // get to the start of a path, then drive it (used for backup paths)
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

    // where a path starts (flipped for red if needed)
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

    // reads the on/off switch. if the team's switch crashes, just keep reacting
    static boolean isReactingOn() {
        try {
            return reactingOn.getAsBoolean();
        } catch (RuntimeException e) {
            DriverStation.reportError("Reactive Pathing: the reactOnlyWhen switch threw " + e, false);
            return true;
        }
    }

    // PathPlanner calls this for every path in an auto
    static Command commandForPath(PathPlannerPath path) {
        boolean hasFile = path.name != null && !path.name.isEmpty() && !path.isChoreoPath();
        if (!hasFile) {
            return followPath(path);
        }
        List<Region> regions = Region.forPath(path);
        if (regions.isEmpty()) {
            return followPath(path);
        }
        // build the backup paths now so it's not slow later in the match
        for (Region region : regions) {
            if (region.divertPath != null) {
                region.divertPath.getIdealTrajectory(robotConfig);
            }
        }
        return new ReactivePathCommand(path, regions);
    }

    // a plain path follower, by time or by progress depending on the checkbox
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

    // puts everything back to the start (only the tests use this)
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
