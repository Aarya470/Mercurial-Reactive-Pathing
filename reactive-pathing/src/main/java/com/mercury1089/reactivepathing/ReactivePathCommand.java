package com.mercury1089.reactivepathing;

import com.mercury1089.detection.Sighting;
import com.pathplanner.lib.events.EventScheduler;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.ParallelRaceGroup;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import java.util.ArrayList;
import java.util.List;

/**
 * Follows a path that has regions, reacting to what the cameras see. ReactivePathing makes one of
 * these for each path with regions in an auto.
 *
 * <p>It works in steps:
 *
 * <ol>
 *   <li>FOLLOWING_PATH: follow the path, checking each region every loop.
 *   <li>WAITING_FOR_ROBOT: a robot blocked a region that has a wait time. Stand still until the
 *       wait is over, then go on (or divert, if the robot is still there).
 *   <li>PICKING_UP: a game piece is in a region's zone. Drive to it with the intake running.
 *   <li>GOING_BACK_TO_PATH: after a pickup, drive back to where the region ends, then follow the
 *       rest of the path.
 *   <li>DIVERTING: follow the region's divert path instead of the rest of the path.
 *   <li>FINISHED
 * </ol>
 *
 * <p>Each step has its own command (a path follower or a pathfinder). This command runs it by hand,
 * calling its initialize(), execute(), isFinished() and end(). That way the auto sees one command
 * from start to end, and nothing else can take the drivetrain in between.
 *
 * <p>When the robot leaves the path and comes back, it follows the rest of the path from where it
 * joins. Event markers on the part it skipped don't run.
 */
public class ReactivePathCommand extends Command {
    static final double BLOCKING_DISTANCE = 0.9;
    static final double SEARCH_AHEAD_METERS = 1.0;
    static final double ROBOT_MEMORY_SECONDS = 0.5;
    static final double HOLD_STILL_SECONDS = 0.5;
    static final double MAX_PICKUP_SECONDS = 3.0;

    private static class SeenRobot {
        final Translation2d position;
        final Sighting.Color color;
        final double time;

        SeenRobot(Translation2d position, Sighting.Color color, double time) {
            this.position = position;
            this.color = color;
            this.time = time;
        }
    }

    private enum Step {
        FOLLOWING_PATH,
        WAITING_FOR_ROBOT,
        PICKING_UP,
        GOING_BACK_TO_PATH,
        DIVERTING,
        FINISHED
    }

    private static class RegionState {
        final Region region;
        boolean done = false;
        boolean robotSeen = false;

        RegionState(Region region) {
            this.region = region;
        }
    }

    private final PathPlannerPath path;
    private final List<Region> regions;
    private final List<SeenRobot> seenRobots = new ArrayList<>();
    private final List<RegionState> regionStates = new ArrayList<>();
    private final List<Translation2d> points = new ArrayList<>();
    private final List<Double> pointPositions = new ArrayList<>();
    private final List<Double> pointDistances = new ArrayList<>();
    private Step step;
    private Command current;
    private boolean currentFinished;
    private int lastPointIndex;
    private RegionState activeRegion;
    private double waitStartTime;
    private double rejoinPos;
    private boolean finishAfterGoingBack;
    private Command intake;
    private boolean intakeRunByHand;
    private boolean reacting;

    public ReactivePathCommand(PathPlannerPath path, List<Region> regions) {
        this.path = path;
        this.regions = regions;
        for (PathPoint point : path.getAllPathPoints()) {
            points.add(point.position);
            pointPositions.add(point.waypointRelativePos);
            pointDistances.add(point.distanceAlongPath);
        }

        addRequirements(ReactivePathing.driveSubsystems);
        addRequirements(EventScheduler.getSchedulerRequirements(path));
        for (Region region : regions) {
            if (region.divertPath != null) {
                addRequirements(EventScheduler.getSchedulerRequirements(region.divertPath));
            }
        }
    }

    @Override
    public void initialize() {
        current = null;
        currentFinished = true;
        activeRegion = null;
        intake = null;
        finishAfterGoingBack = false;
        try {
            reacting = ReactivePathing.reactingOn.getAsBoolean();
        } catch (RuntimeException e) {
            reacting = true;
            DriverStation.reportError("Reactive Pathing: the reactOnlyWhen switch threw " + e, false);
        }
        seenRobots.clear();
        regionStates.clear();
        for (Region region : regions) {
            regionStates.add(new RegionState(region));
        }
        startFollowing(0.0);
    }

    @Override
    public void execute() {
        rememberRobots();
        if (step == Step.FOLLOWING_PATH) {
            if (checkRegions()) {
                return;
            }
            runCurrent();
            if (currentFinished) {
                if (!checkRegions()) {
                    setStep(Step.FINISHED);
                }
            }

        } else if (step == Step.WAITING_FOR_ROBOT) {
            ReactivePathing.stopDriving();
            Region region = activeRegion.region;
            double waited = Timer.getFPGATimestamp() - waitStartTime;
            if (waited < region.waitSeconds) {
                return;
            }
            boolean stillBlocked = isBlocked(region);
            if (stillBlocked && region.action == Region.Action.DIVERT && startDiverting(region)) {
                return;
            }
            startFollowing(currentPathPosition());

        } else if (step == Step.PICKING_UP) {
            runCurrent();
            runIntakeByHand();
            if (currentFinished) {
                stopIntake();
                Region region = activeRegion.region;
                if (region.action == Region.Action.DIVERT && startDiverting(region)) {
                    return;
                }
                startGoingBack(region);
            }

        } else if (step == Step.GOING_BACK_TO_PATH) {
            runCurrent();
            if (currentFinished) {
                if (finishAfterGoingBack) {
                    setStep(Step.FINISHED);
                } else {
                    startFollowing(rejoinPos);
                }
            }

        } else if (step == Step.DIVERTING) {
            runCurrent();
            if (currentFinished) {
                setStep(Step.FINISHED);
            }
        }
    }

    @Override
    public boolean isFinished() {
        return step == Step.FINISHED;
    }

    @Override
    public void end(boolean interrupted) {
        stopCurrent();
        stopIntake();
        if (interrupted) {
            ReactivePathing.stopDriving();
        }
    }

    private boolean checkRegions() {
        if (!reacting) {
            return false;
        }
        double pos = currentPathPosition();
        for (RegionState state : regionStates) {
            if (state.done) {
                continue;
            }
            boolean reacted;
            if (state.region.trigger == Region.Trigger.GAME_PIECE) {
                reacted = checkGamePieceRegion(state, pos);
            } else {
                reacted = checkRobotRegion(state, pos);
            }
            if (reacted) {
                return true;
            }
        }
        return false;
    }

    private boolean checkRobotRegion(RegionState state, double pos) {
        Region region = state.region;
        if (ReactivePathing.robotCamera == null) {
            return false;
        }
        if (!state.robotSeen) {
            state.robotSeen = region.contains(pos) && isBlocked(region);
        }
        boolean atRegionEnd = pos >= region.endPos;
        if (!state.robotSeen || !atRegionEnd) {
            return false;
        }

        state.done = true;
        if (region.waitSeconds > 0) {
            stopCurrent();
            activeRegion = state;
            waitStartTime = Timer.getFPGATimestamp();
            setStep(Step.WAITING_FOR_ROBOT);
            return true;
        }
        if (region.action == Region.Action.DIVERT) {
            return startDiverting(region);
        }
        return false;
    }

    private boolean checkGamePieceRegion(RegionState state, double pos) {
        Region region = state.region;
        if (pos > region.endPos) {
            state.done = true;
            return false;
        }
        if (!region.contains(pos) || !canPickUp()) {
            return false;
        }
        Translation2d piece = findGamePiece(region);
        if (piece == null) {
            return false;
        }
        state.done = true;
        activeRegion = state;
        startPickup(piece);
        return true;
    }

    private boolean isBlocked(Region region) {
        for (SeenRobot robot : seenRobots) {
            Translation2d robotPosition = robot.position;
            if (!teamCounts(region.team, robot.color)) {
                continue;
            }
            for (int i = 0; i < points.size(); i++) {
                boolean inRegion = region.contains(pointPositions.get(i));
                if (inRegion && onField(points.get(i)).getDistance(robotPosition) <= BLOCKING_DISTANCE) {
                    return true;
                }
            }
        }
        return false;
    }

    private void rememberRobots() {
        double now = Timer.getFPGATimestamp();
        List<SeenRobot> kept = new ArrayList<>();
        for (SeenRobot old : seenRobots) {
            if (now - old.time <= ROBOT_MEMORY_SECONDS) {
                kept.add(old);
            }
        }
        if (ReactivePathing.robotCamera != null && reacting) {
            for (Sighting robot : ReactivePathing.robotCamera.getRobots()) {
                Translation2d position = robot.getFieldPosition();
                if (position == null) {
                    continue;
                }
                List<SeenRobot> notThisOne = new ArrayList<>();
                for (SeenRobot old : kept) {
                    boolean sameRobot = old.color == robot.getColor() && old.position.getDistance(position) < 0.3;
                    if (!sameRobot) {
                        notThisOne.add(old);
                    }
                }
                notThisOne.add(new SeenRobot(position, robot.getColor(), now));
                kept = notThisOne;
            }
        }
        seenRobots.clear();
        seenRobots.addAll(kept);
    }

    static boolean teamCounts(Region.Team team, Sighting.Color robotColor) {
        if (team == Region.Team.ANY) {
            return true;
        }
        Sighting.Color ourColor = Sighting.Color.UNKNOWN;
        if (DriverStation.getAlliance().isPresent()) {
            boolean red = DriverStation.getAlliance().get() == DriverStation.Alliance.Red;
            if (red) {
                ourColor = Sighting.Color.RED;
            } else {
                ourColor = Sighting.Color.BLUE;
            }
        }
        if (ourColor == Sighting.Color.UNKNOWN || robotColor == Sighting.Color.UNKNOWN) {
            return false;
        }
        if (team == Region.Team.TEAMMATE) {
            return robotColor == ourColor;
        }
        return robotColor != ourColor;
    }

    private boolean canPickUp() {
        if (ReactivePathing.gamePieceCamera == null) {
            return false;
        }
        return ReactivePathing.hasGamePiece == null || !ReactivePathing.hasGamePiece.getAsBoolean();
    }

    private Translation2d findGamePiece(Region region) {
        Translation2d robot = ReactivePathing.robotPose.get().getTranslation();

        List<Translation2d> zone = new ArrayList<>();
        for (Translation2d corner : region.pickupZone) {
            zone.add(onField(corner));
        }

        Translation2d best = null;
        for (Sighting piece : ReactivePathing.gamePieceCamera.getGamePieces()) {
            Translation2d at = piece.getFieldPosition();
            if (at == null) {
                continue;
            }
            boolean inZone;
            if (zone.size() >= 3) {
                inZone = PathTools.isInside(zone, at);
            } else {
                inZone = at.getDistance(robot) <= Region.NO_ZONE_PIECE_DISTANCE;
            }
            if (inZone && (best == null || at.getDistance(robot) < best.getDistance(robot))) {
                best = at;
            }
        }
        return best;
    }

    private void startFollowing(double fromPos) {
        PathPlannerPath rest = PathTools.restOfPath(path, fromPos);
        if (rest == null) {
            stopCurrent();
            setStep(Step.FINISHED);
            return;
        }
        lastPointIndex = firstPointAtOrAfter(fromPos);
        startCommand(ReactivePathing.followPath(rest));
        setStep(Step.FOLLOWING_PATH);
    }

    private void startPickup(Translation2d piece) {
        Pose2d robot = ReactivePathing.robotPose.get();
        Rotation2d heading = piece.minus(robot.getTranslation()).getAngle();
        if (ReactivePathing.intakeOnBack) {
            heading = heading.plus(Rotation2d.k180deg);
        }

        Command driveToPiece = ReactivePathing.plainPathfindToPose(new Pose2d(piece, heading), path.getGlobalConstraints(), 0.0);
        Command holdStill = new ParallelRaceGroup(new RunCommand(() -> ReactivePathing.stopDriving()), new WaitCommand(HOLD_STILL_SECONDS));
        Command driveThenHold = new SequentialCommandGroup(driveToPiece, holdStill);
        Command pickup;
        if (ReactivePathing.hasGamePiece != null) {
            pickup = new ParallelRaceGroup(driveThenHold, new WaitUntilCommand(ReactivePathing.hasGamePiece), new WaitCommand(MAX_PICKUP_SECONDS));
        } else {
            pickup = new ParallelRaceGroup(driveThenHold, new WaitCommand(MAX_PICKUP_SECONDS));
        }

        ReactivePathing.stopDriving();
        startCommand(pickup);
        startIntake();
        setStep(Step.PICKING_UP);
    }

    private void startGoingBack(Region region) {
        int join = firstPointAtOrAfter(region.endPos);
        boolean atTheEnd = join >= points.size() - 1;

        Pose2d target;
        if (atTheEnd) {
            target = new Pose2d(points.get(points.size() - 1), path.getGoalEndState().rotation());
            finishAfterGoingBack = true;
        } else {
            Translation2d joinPoint = points.get(join);
            Rotation2d heading = points.get(join + 1).minus(joinPoint).getAngle();
            if (path.isReversed()) {
                heading = heading.plus(Rotation2d.k180deg);
            }
            if (ReactivePathing.robotConfig.isHolonomic) {
                Rotation2d pathRotation = PathTools.rotationAt(path, region.endPos);
                if (pathRotation != null) {
                    heading = pathRotation;
                }
            }
            target = new Pose2d(joinPoint, heading);
            rejoinPos = pointPositions.get(join);
            finishAfterGoingBack = false;
        }

        ReactivePathing.stopDriving();
        if (path.preventFlipping) {
            startCommand(ReactivePathing.plainPathfindToPose(target, path.getGlobalConstraints(), 0.0));
        } else {
            startCommand(ReactivePathing.plainPathfindToPoseFlipped(target, path.getGlobalConstraints()));
        }
        setStep(Step.GOING_BACK_TO_PATH);
    }

    private boolean startDiverting(Region region) {
        PathPlannerPath divert = region.divertPath;
        if (divert == null) {
            DriverStation.reportWarning("Reactive Pathing: a region on " + path.name + " is set to divert but has no divert path", false);
            return false;
        }
        ReactivePathing.stopDriving();
        startCommand(ReactivePathing.plainPathfindThenFollowPath(divert, divert.getGlobalConstraints()));
        setStep(Step.DIVERTING);
        return true;
    }

    private void startIntake() {
        intake = null;
        if (ReactivePathing.intakeCommand == null) {
            return;
        }
        Command command = ReactivePathing.intakeCommand.get();
        if (command == null) {
            return;
        }
        CommandScheduler scheduler = CommandScheduler.getInstance();
        if (scheduler.isComposed(command)) {
            DriverStation.reportWarning("Reactive Pathing: can't start the intake. Give pickUpGamePieces(...) a method that makes "
                    + "a new command each time, such as intake::intakeCommand.", false);
            return;
        }

        Command ourAuto = null;
        if (ReactivePathing.driveSubsystems.length > 0) {
            ourAuto = scheduler.requiring(ReactivePathing.driveSubsystems[0]);
        }
        boolean ourAutoHasIt = false;
        for (Subsystem subsystem : command.getRequirements()) {
            Command using = scheduler.requiring(subsystem);
            if (using == null || using == subsystem.getDefaultCommand()) {
                continue;
            }
            if (using == ourAuto) {
                ourAutoHasIt = true;
                continue;
            }
            DriverStation.reportWarning("Reactive Pathing: didn't start the intake, because " + using.getName() + " is using it", false);
            return;
        }

        intake = command;
        intakeRunByHand = ourAutoHasIt;
        if (intakeRunByHand) {
            intake.initialize();
        } else {
            scheduler.schedule(intake);
        }
    }

    private void runIntakeByHand() {
        if (intake == null || !intakeRunByHand) {
            return;
        }
        intake.execute();
        if (intake.isFinished()) {
            intake.end(false);
            intake = null;
        }
    }

    private void stopIntake() {
        if (intake == null) {
            return;
        }
        if (intakeRunByHand) {
            intake.end(true);
        } else {
            CommandScheduler.getInstance().cancel(intake);
        }
        intake = null;
    }

    private void startCommand(Command command) {
        stopCurrent();
        current = command;
        currentFinished = false;
        current.initialize();
    }

    private void runCurrent() {
        if (current == null || currentFinished) {
            return;
        }
        current.execute();
        if (current.isFinished()) {
            current.end(false);
            currentFinished = true;
        }
    }

    private void stopCurrent() {
        if (current != null && !currentFinished) {
            current.end(true);
            ReactivePathing.stopDriving();
        }
        currentFinished = true;
    }

    private void setStep(Step newStep) {
        step = newStep;
        SmartDashboard.putString("Reactive Pathing/Step", newStep.toString());
    }

    private double currentPathPosition() {
        Translation2d robot = ReactivePathing.robotPose.get().getTranslation();
        double lastDistance = pointDistances.get(lastPointIndex);
        double bestDistance = Double.POSITIVE_INFINITY;
        for (int i = lastPointIndex; i < points.size(); i++) {
            if (pointDistances.get(i) > lastDistance + SEARCH_AHEAD_METERS) {
                break;
            }
            double distance = onField(points.get(i)).getDistance(robot);
            if (distance < bestDistance) {
                bestDistance = distance;
                lastPointIndex = i;
            }
        }
        return pointPositions.get(lastPointIndex);
    }

    private int firstPointAtOrAfter(double pos) {
        for (int i = 0; i < pointPositions.size(); i++) {
            if (pointPositions.get(i) >= pos) {
                return i;
            }
        }
        return pointPositions.size() - 1;
    }

    private Translation2d onField(Translation2d bluePosition) {
        if (ReactivePathing.shouldFlip.getAsBoolean() && !path.preventFlipping) {
            return FlippingUtil.flipFieldPosition(bluePosition);
        }
        return bluePosition;
    }
}
