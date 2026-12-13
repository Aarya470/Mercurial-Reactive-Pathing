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
import edu.wpi.first.wpilibj2.command.ParallelRaceGroup;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import java.util.ArrayList;
import java.util.List;

/**
 * Drives a path that has regions on it and reacts to what the cameras see. ReactivePathing makes
 * one of these for every path with regions, so teams never make it themselves.
 */
// The big idea: this command is a little "step machine". It's always in one step:
//   DRIVING_PATH -> just driving the path, checking the regions every loop
//   WAITING      -> a robot was in the way, so we sit still for the region's wait time
//   PICKING_UP   -> we saw a game piece in the zone, so we drive to it with the intake on
//   GOING_BACK   -> got the piece (or gave up), now driving back onto the path
//   DIVERTING    -> driving the backup path instead of the rest of this one
//   DONE         -> all finished
//
// Each step has a "job": a normal PathPlanner command (path follower or pathfinder).
// We run the job ourselves (initialize/execute/isFinished/end) instead of scheduling it.
// That way the auto only ever sees ONE command, and nothing else can grab the drivetrain.
//
// Heads up: "pos" below means a spot on the path the way PathPlanner counts it.
// 0 = first waypoint, 1 = second waypoint, 1.5 = halfway between the 2nd and 3rd, etc.
public class ReactivePathCommand extends Command {
    static final double IN_THE_WAY_METERS = 0.9; // a robot this close to the path counts as in the way
    static final double LOOK_AHEAD_METERS = 1.0; // how far ahead we look when finding where we are on the path
    static final double REMEMBER_ROBOTS_SECONDS = 0.5; // keep a robot around this long after the camera loses it
    static final double HOLD_STILL_SECONDS = 0.5; // sit at the piece this long so the intake can grab it
    static final double MAX_PICKUP_SECONDS = 3.0; // give up on a pickup after this long

    // a robot the camera saw, where, what color and when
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
        DRIVING_PATH,
        WAITING,
        PICKING_UP,
        GOING_BACK,
        DIVERTING,
        DONE
    }

    // keeps track of each region while the path runs
    private static class RegionStatus {
        final Region region;
        boolean done = false; // already reacted (or drove past it), so ignore it now
        boolean sawRobot = false; // a robot was in the way while we were in this region

        RegionStatus(Region region) {
            this.region = region;
        }
    }

    private final PathPlannerPath path;
    private final List<Region> regions;
    private final List<SeenRobot> robotsSeen = new ArrayList<>();
    private final List<RegionStatus> regionStatuses = new ArrayList<>();

    // every little point along the path (PathPlanner makes a lot of them), plus its pos and distance
    private final List<Translation2d> points = new ArrayList<>();
    private final List<Double> pointPos = new ArrayList<>();
    private final List<Double> pointDistance = new ArrayList<>();

    private Step step;
    private Command job; // the command doing the driving right now
    private boolean jobDone;
    private int closestPoint; // the path point we're closest to
    private RegionStatus regionNow; // the region we're reacting to
    private double waitStartTime;
    private double comeBackAt; // the pos we rejoin the path at after a pickup
    private boolean endAfterGoingBack; // true if the pickup was at the very end of the path
    private IntakeRunner intake = new IntakeRunner();
    private boolean reactingOn;

    public ReactivePathCommand(PathPlannerPath path, List<Region> regions) {
        this.path = path;
        this.regions = regions;
        for (PathPoint point : path.getAllPathPoints()) {
            points.add(point.position);
            pointPos.add(point.waypointRelativePos);
            pointDistance.add(point.distanceAlongPath);
        }

        // we need the drivetrain, plus whatever the event markers on this path or the backup paths use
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
        job = null;
        jobDone = true;
        regionNow = null;
        intake = new IntakeRunner();
        endAfterGoingBack = false;
        reactingOn = ReactivePathing.isReactingOn(); // the on/off switch only gets checked once, right here

        robotsSeen.clear();
        regionStatuses.clear();
        for (Region region : regions) {
            regionStatuses.add(new RegionStatus(region));
        }
        startDrivingPath(0.0);
    }

    @Override
    public void execute() {
        updateRobotsSeen();

        if (step == Step.DRIVING_PATH) {
            if (reactToRegions()) {
                return; // a region kicked in and switched steps
            }
            runJob();
            if (jobDone) {
                // one last check right at the end, then we're done
                if (!reactToRegions()) {
                    setStep(Step.DONE);
                }
            }

        } else if (step == Step.WAITING) {
            ReactivePathing.stopDriving();
            Region region = regionNow.region;
            double waited = Timer.getFPGATimestamp() - waitStartTime;
            if (waited < region.waitSeconds) {
                return; // still waiting
            }
            // done waiting. if the robot is STILL there and we're allowed to divert, divert
            if (robotInTheWay(region) && region.action == Region.Action.DIVERT && startDiverting(region)) {
                return;
            }
            // otherwise just keep going on the path from where we are
            startDrivingPath(whereOnPath());

        } else if (step == Step.PICKING_UP) {
            runJob();
            intake.run();
            if (jobDone) {
                intake.stop();
                Region region = regionNow.region;
                if (region.action == Region.Action.DIVERT && startDiverting(region)) {
                    return;
                }
                startGoingBack(region);
            }

        } else if (step == Step.GOING_BACK) {
            runJob();
            if (jobDone) {
                if (endAfterGoingBack) {
                    setStep(Step.DONE);
                } else {
                    startDrivingPath(comeBackAt);
                }
            }

        } else if (step == Step.DIVERTING) {
            runJob();
            if (jobDone) {
                setStep(Step.DONE);
            }
        }
    }

    @Override
    public boolean isFinished() {
        return step == Step.DONE;
    }

    @Override
    public void end(boolean interrupted) {
        stopJob();
        intake.stop();
        if (interrupted) {
            ReactivePathing.stopDriving();
        }
    }

    // ---------------------------------------------------------------- checking the regions

    // goes through every region that hasn't happened yet. returns true if one kicked in
    private boolean reactToRegions() {
        if (!reactingOn) {
            return false;
        }
        double pos = whereOnPath();
        for (RegionStatus status : regionStatuses) {
            if (status.done) {
                continue;
            }
            boolean reacted;
            if (status.region.trigger == Region.Trigger.GAME_PIECE) {
                reacted = checkGamePieceRegion(status, pos);
            } else {
                reacted = checkRobotRegion(status, pos);
            }
            if (reacted) {
                return true;
            }
        }
        return false;
    }

    // robot regions: while we're in the region, watch for a robot in the way.
    // we only react once we hit the END of the region (that's where the wait or divert happens)
    private boolean checkRobotRegion(RegionStatus status, double pos) {
        Region region = status.region;
        if (ReactivePathing.robotCamera == null) {
            return false;
        }
        if (!status.sawRobot) {
            status.sawRobot = region.contains(pos) && robotInTheWay(region);
        }
        boolean atRegionEnd = pos >= region.endPos;
        if (!status.sawRobot || !atRegionEnd) {
            return false;
        }

        status.done = true;
        if (region.waitSeconds > 0) {
            stopJob();
            regionNow = status;
            waitStartTime = Timer.getFPGATimestamp();
            setStep(Step.WAITING);
            return true;
        }
        if (region.action == Region.Action.DIVERT) {
            return startDiverting(region);
        }
        return false; // "keep going" region, so nothing to do
    }

    // game piece regions: while we're in the region, if a piece shows up in the zone, go get it
    private boolean checkGamePieceRegion(RegionStatus status, double pos) {
        Region region = status.region;
        if (pos > region.endPos) {
            status.done = true; // drove past it, too late now
            return false;
        }
        if (!region.contains(pos) || !canPickUp()) {
            return false;
        }
        Translation2d piece = closestPieceInZone(region);
        if (piece == null) {
            return false;
        }
        status.done = true;
        regionNow = status;
        startPickup(piece);
        return true;
    }

    // is any robot (of the team the region cares about) close to the part of the path in this region?
    private boolean robotInTheWay(Region region) {
        for (SeenRobot robot : robotsSeen) {
            if (!teamCounts(region.team, robot.color)) {
                continue;
            }
            for (int i = 0; i < points.size(); i++) {
                boolean inRegion = region.contains(pointPos.get(i));
                if (inRegion && flipIfRed(points.get(i)).getDistance(robot.position) <= IN_THE_WAY_METERS) {
                    return true;
                }
            }
        }
        return false;
    }

    // keeps the list of robots up to date: forget old ones, add what the camera sees now
    private void updateRobotsSeen() {
        double now = Timer.getFPGATimestamp();

        // forget robots we haven't seen in a bit
        List<SeenRobot> kept = new ArrayList<>();
        for (SeenRobot old : robotsSeen) {
            if (now - old.time <= REMEMBER_ROBOTS_SECONDS) {
                kept.add(old);
            }
        }

        if (ReactivePathing.robotCamera != null && reactingOn) {
            for (Sighting robot : ReactivePathing.robotCamera.getRobots()) {
                Translation2d position = robot.getFieldPosition();
                if (position == null) {
                    continue;
                }
                // if we already had this robot (same color, about the same spot), replace it with the new sighting
                List<SeenRobot> others = new ArrayList<>();
                for (SeenRobot old : kept) {
                    boolean sameRobot = old.color == robot.getColor() && old.position.getDistance(position) < 0.3;
                    if (!sameRobot) {
                        others.add(old);
                    }
                }
                others.add(new SeenRobot(position, robot.getColor(), now));
                kept = others;
            }
        }
        robotsSeen.clear();
        robotsSeen.addAll(kept);
    }

    // does a robot of this color count for this region? (any robot, only teammates, or only opponents)
    static boolean teamCounts(Region.Team team, Sighting.Color robotColor) {
        if (team == Region.Team.ANY) {
            return true;
        }
        Sighting.Color ourColor = Sighting.Color.UNKNOWN;
        if (DriverStation.getAlliance().isPresent()) {
            if (DriverStation.getAlliance().get() == DriverStation.Alliance.Red) {
                ourColor = Sighting.Color.RED;
            } else {
                ourColor = Sighting.Color.BLUE;
            }
        }
        // if we don't know either color, we can't tell, so don't count it
        if (ourColor == Sighting.Color.UNKNOWN || robotColor == Sighting.Color.UNKNOWN) {
            return false;
        }
        if (team == Region.Team.TEAMMATE) {
            return robotColor == ourColor;
        }
        return robotColor != ourColor;
    }

    // only pick up if there's a piece camera and we're not already holding a piece
    private boolean canPickUp() {
        if (ReactivePathing.gamePieceCamera == null) {
            return false;
        }
        return ReactivePathing.hasGamePiece == null || !ReactivePathing.hasGamePiece.getAsBoolean();
    }

    // the closest piece inside the region's orange zone (or just close by, if the region has no zone)
    private Translation2d closestPieceInZone(Region region) {
        Translation2d robot = ReactivePathing.robotPose.get().getTranslation();

        List<Translation2d> zone = new ArrayList<>();
        for (Translation2d corner : region.pickupZone) {
            zone.add(flipIfRed(corner));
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

    // ---------------------------------------------------------------- starting each step

    // drive the rest of the path, starting at this pos
    private void startDrivingPath(double fromPos) {
        PathPlannerPath rest = PathTools.restOfPath(path, fromPos);
        if (rest == null) {
            // nothing left of the path, so we're done
            stopJob();
            setStep(Step.DONE);
            return;
        }
        closestPoint = firstPointAt(fromPos);
        startJob(ReactivePathing.followPath(rest));
        setStep(Step.DRIVING_PATH);
    }

    // drive to the piece (facing it, or backing onto it if the intake is on the back)
    private void startPickup(Translation2d piece) {
        Pose2d robot = ReactivePathing.robotPose.get();
        Rotation2d facing = piece.minus(robot.getTranslation()).getAngle();
        if (ReactivePathing.intakeOnBack) {
            facing = facing.plus(Rotation2d.k180deg);
        }

        // drive there, then sit still a moment. stop early if the beam break says we got it,
        // and give up after MAX_PICKUP_SECONDS no matter what
        Command driveThere = ReactivePathing.plainPathfindToPose(new Pose2d(piece, facing), path.getGlobalConstraints(), 0.0);
        Command sitStill = new ParallelRaceGroup(new RunCommand(() -> ReactivePathing.stopDriving()), new WaitCommand(HOLD_STILL_SECONDS));
        Command driveThenSit = new SequentialCommandGroup(driveThere, sitStill);
        Command pickup;
        if (ReactivePathing.hasGamePiece != null) {
            pickup = new ParallelRaceGroup(driveThenSit, new WaitUntilCommand(ReactivePathing.hasGamePiece), new WaitCommand(MAX_PICKUP_SECONDS));
        } else {
            pickup = new ParallelRaceGroup(driveThenSit, new WaitCommand(MAX_PICKUP_SECONDS));
        }

        ReactivePathing.stopDriving();
        startJob(pickup);
        intake.start();
        setStep(Step.PICKING_UP);
    }

    // after a pickup, drive back to where the region ends and get back on the path there
    private void startGoingBack(Region region) {
        int join = firstPointAt(region.endPos);
        boolean pathIsOver = join >= points.size() - 1;

        Pose2d target;
        if (pathIsOver) {
            // the region went to the end of the path, so just go to the end and finish
            target = new Pose2d(points.get(points.size() - 1), path.getGoalEndState().rotation());
            endAfterGoingBack = true;
        } else {
            Translation2d joinPoint = points.get(join);
            // face the way the path goes from there
            Rotation2d facing = points.get(join + 1).minus(joinPoint).getAngle();
            if (path.isReversed()) {
                facing = facing.plus(Rotation2d.k180deg);
            }
            // swerve robots use the rotation the path wants there instead
            if (ReactivePathing.robotConfig.isHolonomic) {
                Rotation2d pathRotation = PathTools.rotationAt(path, region.endPos);
                if (pathRotation != null) {
                    facing = pathRotation;
                }
            }
            target = new Pose2d(joinPoint, facing);
            comeBackAt = pointPos.get(join);
            endAfterGoingBack = false;
        }

        ReactivePathing.stopDriving();
        if (path.preventFlipping) {
            startJob(ReactivePathing.plainPathfindToPose(target, path.getGlobalConstraints(), 0.0));
        } else {
            startJob(ReactivePathing.plainPathfindToPoseFlipped(target, path.getGlobalConstraints()));
        }
        setStep(Step.GOING_BACK);
    }

    // drive to the start of the backup path, then drive it. returns false if there's no backup path
    private boolean startDiverting(Region region) {
        PathPlannerPath backup = region.divertPath;
        if (backup == null) {
            DriverStation.reportWarning("Reactive Pathing: a region on " + path.name + " is set to divert but has no divert path", false);
            return false;
        }
        ReactivePathing.stopDriving();
        startJob(ReactivePathing.plainPathfindThenFollowPath(backup, backup.getGlobalConstraints()));
        setStep(Step.DIVERTING);
        return true;
    }

    // ---------------------------------------------------------------- running the job by hand

    private void startJob(Command command) {
        stopJob();
        job = command;
        jobDone = false;
        job.initialize();
    }

    private void runJob() {
        if (job == null || jobDone) {
            return;
        }
        job.execute();
        if (job.isFinished()) {
            job.end(false);
            jobDone = true;
        }
    }

    private void stopJob() {
        if (job != null && !jobDone) {
            job.end(true);
            ReactivePathing.stopDriving();
        }
        jobDone = true;
    }

    private void setStep(Step newStep) {
        step = newStep;
        SmartDashboard.putString("Reactive Pathing/Step", newStep.toString()); // so you can see it on the dashboard
    }

    // ---------------------------------------------------------------- small helpers

    // finds where we are on the path (as a pos). only looks a little ahead of last time, so it never jumps backwards
    private double whereOnPath() {
        Translation2d robot = ReactivePathing.robotPose.get().getTranslation();
        double lastDistance = pointDistance.get(closestPoint);
        double bestDistance = Double.POSITIVE_INFINITY;
        for (int i = closestPoint; i < points.size(); i++) {
            if (pointDistance.get(i) > lastDistance + LOOK_AHEAD_METERS) {
                break;
            }
            double distance = flipIfRed(points.get(i)).getDistance(robot);
            if (distance < bestDistance) {
                bestDistance = distance;
                closestPoint = i;
            }
        }
        return pointPos.get(closestPoint);
    }

    // the first path point at or after this pos
    private int firstPointAt(double pos) {
        for (int i = 0; i < pointPos.size(); i++) {
            if (pointPos.get(i) >= pos) {
                return i;
            }
        }
        return pointPos.size() - 1;
    }

    // paths are drawn on the blue side. on red, flip the point to the red side
    private Translation2d flipIfRed(Translation2d bluePosition) {
        if (ReactivePathing.shouldFlip.getAsBoolean() && !path.preventFlipping) {
            return FlippingUtil.flipFieldPosition(bluePosition);
        }
        return bluePosition;
    }
}
