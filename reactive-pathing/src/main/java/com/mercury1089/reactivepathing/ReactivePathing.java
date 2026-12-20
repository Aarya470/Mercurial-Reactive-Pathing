package com.mercury1089.reactivepathing;

import com.mercury1089.detection.Camera;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PathFollowingController;
import com.pathplanner.lib.path.ConstraintsZone;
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
import java.lang.reflect.Field;
import java.util.List;
import java.util.Set;
import java.util.function.BiConsumer;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.BiFunction;
import java.util.function.Function;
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
    static final String NOT_CONFIGURED = "Reactive Pathing: ReactivePathing.configure(...) was not called or failed "
            + "(check the robot config in PathPlanner settings). This command will do nothing.";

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
        // without a robot config nothing can drive, so stop before saving half the setup
        if (robotConfig == null) {
            DriverStation.reportError("Reactive Pathing: configure(...) got no RobotConfig, so paths won't run. "
                    + "Check the robot config in PathPlanner settings (RobotConfig.fromGUISettings() probably failed).", false);
            return;
        }
        ReactivePathing.robotPose = poseSupplier;
        ReactivePathing.robotSpeeds = robotRelativeSpeedsSupplier;
        ReactivePathing.drive = output;
        ReactivePathing.controller = controller;
        ReactivePathing.robotConfig = robotConfig;
        ReactivePathing.shouldFlip = shouldFlipPath;
        ReactivePathing.driveSubsystems = driveRequirements;
        giveCamerasThePose();

        Pathfinding.ensureInitialized();

        // set up AutoBuilder normally first, so AutoBuilder.pathfindToPose(...) and friends keep working
        AutoBuilder.configure(poseSupplier, resetPose, robotRelativeSpeedsSupplier, output, controller, robotConfig, shouldFlipPath,
                driveRequirements);
        // then tell PathPlanner to ask us for every path command. paths with regions get our
        // ReactivePathCommand, everything else gets a normal path follower
        if (!useOurPathCommands()) {
            // couldn't swap it in (a newer PathPlannerLib?), so do it the official way. that turns
            // off AutoBuilder's pathfinding, but ReactivePathing.pathfindToPose(...) still works
            AutoBuilder.resetForTesting();
            AutoBuilder.configureCustom((path) -> commandForPath(path), poseSupplier, resetPose, shouldFlipPath, robotConfig.isHolonomic);
            DriverStation.reportWarning("Reactive Pathing: AutoBuilder.pathfindToPose(...) won't work, use ReactivePathing.pathfindToPose(...) instead", false);
        }
    }

    // AutoBuilder has no way to change its commands after configure(...), and configureCustom(...)
    // turns pathfinding off. so we set its 3 command makers ourselves, so paths keep their regions
    // and everything gets the speed limit. (checked against PathPlannerLib 2026.1.2:
    // AutoBuilder.globals.pathFollowingCommandBuilder / pathfindToPoseCommandBuilder /
    // pathfindThenFollowPathCommandBuilder)
    private static boolean useOurPathCommands() {
        try {
            Field globalsField = AutoBuilder.class.getDeclaredField("globals");
            globalsField.setAccessible(true);
            Object globals = globalsField.get(null);

            Function<PathPlannerPath, Command> followPath = (path) -> commandForPath(path);
            AutoBuilder.TriFunction<Pose2d, PathConstraints, Double, Command> pathfindToPose =
                    (pose, constraints, endSpeed) -> plainPathfindToPose(pose, constraints, endSpeed);
            BiFunction<PathPlannerPath, PathConstraints, Command> pathfindThenFollowPath =
                    (path, constraints) -> pathfindThenFollowWithRegions(path, constraints);

            setField(globals, "pathFollowingCommandBuilder", followPath);
            setField(globals, "pathfindToPoseCommandBuilder", pathfindToPose);
            setField(globals, "pathfindThenFollowPathCommandBuilder", pathfindThenFollowPath);
            return true;
        } catch (ReflectiveOperationException | RuntimeException e) {
            return false;
        }
    }

    private static void setField(Object object, String name, Object value) throws ReflectiveOperationException {
        Field field = object.getClass().getDeclaredField(name);
        field.setAccessible(true);
        field.set(object, value);
    }

    // AutoBuilder.pathfindThenFollowPath(...): drive to the start of the path (stopping there),
    // then drive the path with its regions. the start is worked out when it runs, for the alliance
    static Command pathfindThenFollowWithRegions(PathPlannerPath path, PathConstraints constraints) {
        Command getToTheStart = new DeferredCommand(() -> new PathfindOrStraightCommand(startOf(path), constraints, 0.0), Set.of(driveSubsystems));
        return new SequentialCommandGroup(getToTheStart, commandForPath(path));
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
        if (!isConfigured()) {
            return notConfiguredCommand();
        }
        return new DriverCommand(driveAroundRobots(pose, constraints, endSpeed));
    }

    /** Drive to a spot given on the blue side. On red it gets flipped over to red. */
    public static Command pathfindToPoseFlipped(Pose2d bluePose, PathConstraints constraints) {
        return pathfindToPoseFlipped(bluePose, constraints, 0.0);
    }

    /** Same thing, but arriving at this speed (m/s). */
    public static Command pathfindToPoseFlipped(Pose2d bluePose, PathConstraints constraints, double endSpeed) {
        if (!isConfigured()) {
            return notConfiguredCommand();
        }
        return new DriverCommand(new DeferredCommand(() -> driveAroundRobots(flipIfRed(bluePose), constraints, endSpeed), Set.of(driveSubsystems)));
    }

    /**
     * Drive to the start of a path (around robots), then drive the path. Its regions work just
     * like in auto.
     */
    public static Command pathfindThenFollowPath(PathPlannerPath path, PathConstraints constraints) {
        if (!isConfigured()) {
            return notConfiguredCommand();
        }
        Command getToTheStart = new DeferredCommand(() -> driveAroundRobots(startOf(path), constraints, 0.0), Set.of(driveSubsystems));
        return new DriverCommand(new SequentialCommandGroup(getToTheStart, commandForPath(path)));
    }

    /** Same thing, using the path's name from the app, like "Score". */
    public static Command pathfindThenFollowPath(String pathName, PathConstraints constraints) {
        if (!isConfigured()) {
            return notConfiguredCommand();
        }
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
        if (!isConfigured()) {
            return notConfiguredCommand();
        }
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
        if (!isConfigured()) {
            return notConfiguredCommand();
        }
        if (gamePieceCamera == null) {
            DriverStation.reportError("Reactive Pathing: call pickUpGamePieces(...) before pickUpClosestGamePiece(...)", false);
            return new InstantCommand();
        }
        return new DriverCommand(new PickUpClosestCommand(maxSpeed, arriveDistance));
    }

    // ---------------------------------------------------------------- used by the other files

    // pathfind with no robot dodging (used inside ReactivePathCommand)
    static Command plainPathfindToPose(Pose2d pose, PathConstraints constraints, double endSpeed) {
        if (!isConfigured()) {
            return notConfiguredCommand();
        }
        return new PathfindingCommand(pose, constraints, endSpeed, robotPose, robotSpeeds, driveLimitedTo(constraints), controller, robotConfig,
                driveSubsystems);
    }

    // pathfind that also dodges robots the camera sees
    private static Command driveAroundRobots(Pose2d pose, PathConstraints constraints, double endSpeed) {
        return new AvoidRobotsCommand(new PathfindOrStraightCommand(pose, constraints, endSpeed), pose.getTranslation());
    }

    // get to the start of a path, then drive it (used for backup paths). we drive to where the path
    // starts, facing the way it starts, and stop there, so the path starts like it was drawn.
    // (PathPlanner's own version aims at the path's END rotation and skips the drive when it's
    // within 0.5 m, so the follower would start off the path)
    static Command plainPathfindThenFollowPath(PathPlannerPath path, PathConstraints constraints) {
        if (!isConfigured()) {
            return notConfiguredCommand();
        }
        Command getToTheStart = new PathfindOrStraightCommand(startOf(path), constraints, 0.0);
        return new SequentialCommandGroup(getToTheStart, followPath(path));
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
        return new ReactivePathCommand(PathTools.withoutStartRotationTarget(path), regions);
    }

    // a plain path follower, by time or by progress depending on the checkbox
    static Command followPath(PathPlannerPath path) {
        if (!isConfigured()) {
            return notConfiguredCommand();
        }
        if (byProgress) {
            return new FollowPathByProgressCommand(path);
        }
        return new FollowPathCommand(path, robotPose, robotSpeeds, driveLimitedToPath(path), controller, robotConfig, shouldFlip,
                driveSubsystems);
    }

    static void stopDriving() {
        if (drive == null || robotConfig == null) {
            return;
        }
        drive.accept(new ChassisSpeeds(), DriveFeedforwards.zeros(robotConfig.numModules));
    }

    // ---------------------------------------------------------------- the speed limit

    // the team's drive, but never faster than these limits (plus a little room for the PID to
    // correct). every path and pathfind this library runs drives through one of these, so a slow
    // path stays slow even if the robot gets pushed off it
    //
    // the feedforwards are passed on as they are: they come from the planned trajectory, which
    // already stays inside the limits. the limit only trims the PID's extra push, so there's
    // nothing in them to scale down
    static BiConsumer<ChassisSpeeds, DriveFeedforwards> driveLimitedTo(PathConstraints limits) {
        return (speeds, feedforwards) -> drive.accept(limitSpeeds(speeds, limits), feedforwards);
    }

    // same, for following a path. the limit is read from the path every loop, because
    // PathPlanner's hot reload changes the path while the robot code runs
    static BiConsumer<ChassisSpeeds, DriveFeedforwards> driveLimitedToPath(PathPlannerPath path) {
        return (speeds, feedforwards) -> drive.accept(limitSpeeds(speeds, fastestOf(path)), feedforwards);
    }

    static ChassisSpeeds limitSpeeds(ChassisSpeeds speeds, PathConstraints limits) {
        limits = realLimits(limits);
        double maxSpeed = withRoom(limits.maxVelocityMPS());
        double maxTurn = withRoom(limits.maxAngularVelocityRadPerSec());
        double vx = speeds.vxMetersPerSecond;
        double vy = speeds.vyMetersPerSecond;
        double omega = speeds.omegaRadiansPerSecond;
        double speed = Math.hypot(vx, vy);
        if (speed > maxSpeed) {
            vx = vx * maxSpeed / speed;
            vy = vy * maxSpeed / speed;
        }
        if (Math.abs(omega) > maxTurn) {
            omega = Math.copySign(maxTurn, omega);
        }
        return new ChassisSpeeds(vx, vy, omega);
    }

    // 10% over the limit, but at least 0.05 over (so really slow paths can still correct)
    static double withRoom(double max) {
        return Math.max(max * 1.1, max + 0.05);
    }

    // the fastest a path is allowed to go anywhere: its own limits, or a faster speed zone
    static PathConstraints fastestOf(PathPlannerPath path) {
        PathConstraints global = realLimits(path.getGlobalConstraints());
        double maxSpeed = global.maxVelocityMPS();
        double maxTurn = global.maxAngularVelocityRadPerSec();
        for (ConstraintsZone zone : path.getConstraintZones()) {
            PathConstraints zoneLimits = realLimits(zone.constraints());
            maxSpeed = Math.max(maxSpeed, zoneLimits.maxVelocityMPS());
            maxTurn = Math.max(maxTurn, zoneLimits.maxAngularVelocityRadPerSec());
        }
        return new PathConstraints(maxSpeed, global.maxAccelerationMPSSq(), maxTurn, global.maxAngularAccelerationRadPerSecSq());
    }

    // "Unlimited" limits (the box in PathPlanner) keep the numbers that were typed in before, but
    // PathPlanner ignores them and goes as fast as the robot can. so swap in the robot's real top
    // speed and turn rate (and no acceleration limit, like PathPlanner)
    static PathConstraints realLimits(PathConstraints limits) {
        if (!limits.unlimited() || robotConfig == null) {
            return limits;
        }
        double topSpeed = robotConfig.moduleConfig.maxDriveVelocityMPS;
        double farthestModule = 0;
        for (Translation2d module : robotConfig.moduleLocations) {
            farthestModule = Math.max(farthestModule, module.getNorm());
        }
        double topTurn = Double.POSITIVE_INFINITY;
        if (farthestModule > 1e-6) {
            topTurn = topSpeed / farthestModule;
        }
        return new PathConstraints(topSpeed, Double.POSITIVE_INFINITY, topTurn, Double.POSITIVE_INFINITY, limits.nominalVoltageVolts(), false);
    }

    // ---------------------------------------------------------------- not configured

    static boolean isConfigured() {
        return robotConfig != null;
    }

    // says what's wrong now (when the button or auto is made) and again every time it runs.
    // it does nothing else, so a missing robot config can't crash RobotContainer
    private static Command notConfiguredCommand() {
        DriverStation.reportError(NOT_CONFIGURED, false);
        return new InstantCommand(() -> DriverStation.reportError(NOT_CONFIGURED, false));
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
