package com.mercury1089.reactivepathing;

import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.events.EventScheduler;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.PathPlannerLogging;
import com.pathplanner.lib.util.PPLibTelemetry;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import java.util.List;

/**
 * Follows a path by how far along it the robot is, not by a clock. Each loop it finds the point of
 * the path closest to the robot (never going backwards), aims for that point, and drives at the
 * speed the path has a moment later. Event markers run when the robot passes them. It ends when the
 * robot is at the end of the path.
 *
 * <p>So if the robot is bumped, slowed down or held up, it carries on from where it is instead of
 * chasing a point that has moved on without it, and it never ends before it gets there.
 */
class FollowPathByProgressCommand extends Command {
    static final double LOOKAHEAD_SECONDS = 0.1;
    static final double SEARCH_AHEAD_SECONDS = 1.0;
    static final double END_SECONDS = 0.2;
    static final double MOVED_METERS = 0.05;
    static final double MIN_SPEED = 0.1;

    private final PathPlannerPath originalPath;
    private final EventScheduler eventScheduler = new EventScheduler();
    private PathPlannerPath path;
    private PathPlannerTrajectory trajectory;
    private List<PathPlannerTrajectoryState> states;
    private int closestIndex;
    private double progressTime;
    private Pose2d progressPose;
    private Translation2d lastMovedFrom;
    private double lastMovedTime;
    private boolean gaveUp;

    FollowPathByProgressCommand(PathPlannerPath path) {
        originalPath = path;
        addRequirements(ReactivePathing.driveSubsystems);
        addRequirements(EventScheduler.getSchedulerRequirements(path));
    }

    @Override
    public void initialize() {
        if (ReactivePathing.shouldFlip.getAsBoolean() && !originalPath.preventFlipping) {
            path = originalPath.flipPath();
        } else {
            path = originalPath;
        }

        Pose2d pose = ReactivePathing.robotPose.get();
        ChassisSpeeds speeds = ReactivePathing.robotSpeeds.get();
        ReactivePathing.controller.reset(pose, speeds);
        trajectory = makeTrajectory(pose, speeds);
        states = trajectory.getStates();
        closestIndex = 0;
        progressTime = 0.0;
        progressPose = states.get(0).pose;
        lastMovedFrom = pose.getTranslation();
        lastMovedTime = Timer.getFPGATimestamp();
        gaveUp = false;

        PathPlannerAuto.setCurrentTrajectory(trajectory);
        PathPlannerAuto.currentPathName = originalPath.name;
        PathPlannerLogging.logActivePath(path);
        PPLibTelemetry.setCurrentPath(path);
        eventScheduler.initialize(trajectory);
    }

    @Override
    public void execute() {
        Pose2d pose = ReactivePathing.robotPose.get();
        ChassisSpeeds speeds = ReactivePathing.robotSpeeds.get();
        findClosest(pose.getTranslation());
        if (pose.getTranslation().getDistance(lastMovedFrom) > MOVED_METERS) {
            lastMovedFrom = pose.getTranslation();
            lastMovedTime = Timer.getFPGATimestamp();
        }

        PathPlannerTrajectoryState target;
        boolean nearTheEnd = trajectory.getTotalTimeSeconds() - progressTime <= END_SECONDS;
        if (nearTheEnd && path.getGoalEndState().velocityMPS() < 0.1) {
            target = states.get(states.size() - 1);
        } else {
            PathPlannerTrajectoryState here = trajectory.sample(progressTime);
            PathPlannerTrajectoryState ahead = trajectory.sample(progressTime + LOOKAHEAD_SECONDS);
            target = new PathPlannerTrajectoryState();
            target.timeSeconds = here.timeSeconds;
            target.pose = progressPose;
            target.heading = here.heading;
            target.fieldSpeeds = ahead.fieldSpeeds;
            target.linearVelocity = ahead.linearVelocity;
            target.feedforwards = ahead.feedforwards;
            if (!nearTheEnd && Math.abs(ahead.linearVelocity) < MIN_SPEED) {
                double vx = MIN_SPEED * here.heading.getCos();
                double vy = MIN_SPEED * here.heading.getSin();
                target.fieldSpeeds = new ChassisSpeeds(vx, vy, ahead.fieldSpeeds.omegaRadiansPerSecond);
                target.linearVelocity = MIN_SPEED;
            }
        }
        if (!ReactivePathing.controller.isHolonomic() && path.isReversed()) {
            target = target.reverse();
        }

        ChassisSpeeds targetSpeeds = ReactivePathing.controller.calculateRobotRelativeSpeeds(pose, target);

        double currentSpeed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
        PPLibTelemetry.setCurrentPose(pose);
        PathPlannerLogging.logCurrentPose(pose);
        PPLibTelemetry.setTargetPose(target.pose);
        PathPlannerLogging.logTargetPose(target.pose);
        PPLibTelemetry.setVelocities(currentSpeed, target.linearVelocity, speeds.omegaRadiansPerSecond, targetSpeeds.omegaRadiansPerSecond);

        ReactivePathing.drive.accept(targetSpeeds, target.feedforwards);
        eventScheduler.execute(progressTime);
    }

    @Override
    public boolean isFinished() {
        double totalTime = trajectory.getTotalTimeSeconds();
        if (!Double.isFinite(totalTime)) {
            return true;
        }
        if (atTheEnd()) {
            return true;
        }
        double stuckFor = Timer.getFPGATimestamp() - lastMovedTime;
        if (stuckFor > ReactivePathing.progressStuckSeconds) {
            gaveUp = true;
            return true;
        }
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        if (gaveUp) {
            DriverStation.reportWarning("Reactive Pathing: gave up on " + originalPath.name + " because the robot stopped moving before its end", false);
        }
        PathPlannerAuto.currentPathName = "";
        PathPlannerAuto.setCurrentTrajectory(null);
        if (!interrupted && path.getGoalEndState().velocityMPS() < 0.1) {
            ReactivePathing.drive.accept(new ChassisSpeeds(), DriveFeedforwards.zeros(ReactivePathing.robotConfig.numModules));
        }
        PathPlannerLogging.logActivePath(null);
        eventScheduler.end();
    }

    private PathPlannerTrajectory makeTrajectory(Pose2d pose, ChassisSpeeds speeds) {
        if (path.getIdealStartingState() != null) {
            double speed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
            boolean idealSpeed = Math.abs(speed - path.getIdealStartingState().velocityMPS()) <= 0.25;
            boolean idealRotation = true;
            if (ReactivePathing.robotConfig.isHolonomic) {
                double turn = pose.getRotation().minus(path.getIdealStartingState().rotation()).getDegrees();
                idealRotation = Math.abs(turn) <= 30.0;
            }
            if (idealSpeed && idealRotation) {
                return path.getIdealTrajectory(ReactivePathing.robotConfig).orElseThrow();
            }
        }
        return path.generateTrajectory(speeds, pose.getRotation(), ReactivePathing.robotConfig);
    }

    private void findClosest(Translation2d robot) {
        if (states.size() < 2) {
            closestIndex = states.size() - 1;
            return;
        }
        double searchUntil = progressTime + SEARCH_AHEAD_SECONDS;
        int bestSegment = -1;
        double bestDistance = Double.POSITIVE_INFINITY;
        double bestTime = progressTime;
        Pose2d bestPose = progressPose;
        int first = Math.max(0, Math.min(closestIndex, states.size() - 2));
        for (int i = first; i < states.size() - 1; i++) {
            PathPlannerTrajectoryState a = states.get(i);
            PathPlannerTrajectoryState b = states.get(i + 1);
            if (a.timeSeconds > searchUntil) {
                break;
            }
            Translation2d start = a.pose.getTranslation();
            Translation2d segment = b.pose.getTranslation().minus(start);
            double length = segment.getNorm();
            double fraction = 0.0;
            if (length > 1e-9) {
                Translation2d toRobot = robot.minus(start);
                fraction = (toRobot.getX() * segment.getX() + toRobot.getY() * segment.getY()) / (length * length);
                fraction = Math.max(0.0, Math.min(1.0, fraction));
            }
            Translation2d closest = start.plus(segment.times(fraction));
            double distance = closest.getDistance(robot);
            if (distance <= bestDistance) {
                bestDistance = distance;
                bestSegment = i;
                bestTime = a.timeSeconds + timeAlong(a, b, fraction * length, length);
                bestPose = new Pose2d(closest, a.pose.getRotation().interpolate(b.pose.getRotation(), fraction));
            }
        }
        if (bestSegment >= 0 && bestTime >= progressTime) {
            progressTime = bestTime;
            progressPose = bestPose;
            closestIndex = bestSegment;
            if (progressTime >= states.get(states.size() - 1).timeSeconds - 1e-6) {
                closestIndex = states.size() - 1;
            }
        }
    }

    private static double timeAlong(PathPlannerTrajectoryState a, PathPlannerTrajectoryState b, double distance, double length) {
        double segmentTime = b.timeSeconds - a.timeSeconds;
        if (length < 1e-9 || segmentTime <= 0) {
            return 0.0;
        }
        double startSpeed = Math.abs(a.linearVelocity);
        double endSpeed = Math.abs(b.linearVelocity);
        double acceleration = (endSpeed * endSpeed - startSpeed * startSpeed) / (2 * length);
        double time;
        if (Math.abs(acceleration) < 1e-6) {
            if (startSpeed < 1e-6) {
                return segmentTime * distance / length;
            }
            time = distance / startSpeed;
        } else {
            double underRoot = Math.max(0.0, startSpeed * startSpeed + 2 * acceleration * distance);
            time = (Math.sqrt(underRoot) - startSpeed) / acceleration;
        }
        return Math.max(0.0, Math.min(segmentTime, time));
    }

    private boolean atTheEnd() {
        if (trajectory.getTotalTimeSeconds() - progressTime > END_SECONDS) {
            return false;
        }
        PathPlannerTrajectoryState end = states.get(states.size() - 1);
        if (path.getGoalEndState().velocityMPS() >= 0.1) {
            return closestIndex >= states.size() - 1;
        }
        Pose2d pose = ReactivePathing.robotPose.get();
        if (pose.getTranslation().getDistance(end.pose.getTranslation()) > ReactivePathing.progressPositionTolerance) {
            return false;
        }
        if (ReactivePathing.robotConfig.isHolonomic) {
            double turn = pose.getRotation().minus(end.pose.getRotation()).getDegrees();
            return Math.abs(turn) <= ReactivePathing.progressRotationTolerance;
        }
        return true;
    }
}
