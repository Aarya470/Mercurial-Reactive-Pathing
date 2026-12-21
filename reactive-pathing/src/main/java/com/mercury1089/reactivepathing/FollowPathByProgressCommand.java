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
import java.util.function.BiConsumer;

/** Follows a path by how far the robot has gotten along it, not by a clock. */
// Normal PathPlanner: "it's been 1.2 seconds, so be HERE". If you get bumped you chase a point
// that already left, and the path can end before you get to the end.
//
// This one: every loop, find the spot on the path closest to the robot (never going backwards),
// aim right there, and drive at the speed the path wants a tiny bit ahead. Markers fire when we
// pass them, and we only finish when we're actually at the end.
//
// "progress" is measured in path-seconds: where we are, as in "the spot the path planned to reach
// at 1.2 s". That way we can reuse PathPlanner's speeds and markers, which are all by time.
class FollowPathByProgressCommand extends Command {
    static final double AIM_AHEAD_SECONDS = 0.1; // take the speed from a little ahead of us
    static final double LOOK_AHEAD_SECONDS = 1.0; // only search this far ahead for the closest spot
    static final double END_SECONDS = 0.2; // the last bit of the path counts as "the end"
    static final double MOVED_METERS = 0.05; // moving less than this counts as stuck
    static final double MIN_SPEED = 0.1; // always creep at least this fast (m/s) so we never stall mid-path

    private final PathPlannerPath originalPath;
    private final EventScheduler eventScheduler = new EventScheduler(); // runs the event markers
    private final BiConsumer<ChassisSpeeds, DriveFeedforwards> drive; // the team's drive, kept under the path's speed limit
    private PathPlannerPath path; // flipped for red if needed
    private PathPlannerTrajectory trajectory;
    private List<PathPlannerTrajectoryState> states; // the trajectory as a list of little steps
    private int lastStep; // the step we were closest to last loop
    private double progress; // how far along we are, in path-seconds
    private Pose2d spotOnPath; // the point on the path we're at
    private Translation2d lastMovedFrom;
    private double lastMovedTime;
    private boolean gaveUp;

    FollowPathByProgressCommand(PathPlannerPath path) {
        originalPath = path;
        drive = ReactivePathing.driveLimitedToPath(path);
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
        lastStep = 0;
        progress = 0.0;
        spotOnPath = states.get(0).pose;
        lastMovedFrom = pose.getTranslation();
        lastMovedTime = Timer.getFPGATimestamp();
        gaveUp = false;

        // same logging/telemetry PathPlanner's own follower does, so dashboards still work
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
        updateProgress(pose.getTranslation());

        // keep track of the last time we actually moved (for the "stuck" check)
        if (pose.getTranslation().getDistance(lastMovedFrom) > MOVED_METERS) {
            lastMovedFrom = pose.getTranslation();
            lastMovedTime = Timer.getFPGATimestamp();
        }

        PathPlannerTrajectoryState target = pickTarget();
        if (!ReactivePathing.controller.isHolonomic() && path.isReversed()) {
            target = target.reverse(); // tank drives backwards on reversed paths
        }

        // the team's PID controller turns "where we are" + "where we want to be" into speeds
        ChassisSpeeds targetSpeeds = ReactivePathing.controller.calculateRobotRelativeSpeeds(pose, target);

        double currentSpeed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
        PPLibTelemetry.setCurrentPose(pose);
        PathPlannerLogging.logCurrentPose(pose);
        PPLibTelemetry.setTargetPose(target.pose);
        PathPlannerLogging.logTargetPose(target.pose);
        PPLibTelemetry.setVelocities(currentSpeed, target.linearVelocity, speeds.omegaRadiansPerSecond, targetSpeeds.omegaRadiansPerSecond);

        drive.accept(targetSpeeds, target.feedforwards);
        eventScheduler.execute(progress); // markers we've passed fire now
    }

    @Override
    public boolean isFinished() {
        if (!Double.isFinite(trajectory.getTotalTimeSeconds())) {
            return true; // broken trajectory, don't drive it
        }
        if (atTheEnd()) {
            return true;
        }
        // stuck (pinned, or hit something) for too long? give up so the auto keeps going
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
        // stop, unless the path is supposed to end while still moving
        if (!interrupted && path.getGoalEndState().velocityMPS() < 0.1) {
            drive.accept(new ChassisSpeeds(), DriveFeedforwards.zeros(ReactivePathing.robotConfig.numModules));
        }
        PathPlannerLogging.logActivePath(null);
        eventScheduler.end();
    }

    // what we aim for this loop
    private PathPlannerTrajectoryState pickTarget() {
        boolean nearTheEnd = trajectory.getTotalTimeSeconds() - progress <= END_SECONDS;
        if (nearTheEnd && path.getGoalEndState().velocityMPS() < 0.1) {
            return states.get(states.size() - 1); // almost done, just aim right at the end
        }

        // aim at the spot we're at, with the speed from a little ahead
        PathPlannerTrajectoryState here = trajectory.sample(progress);
        PathPlannerTrajectoryState ahead = trajectory.sample(progress + AIM_AHEAD_SECONDS);
        PathPlannerTrajectoryState target = new PathPlannerTrajectoryState();
        target.timeSeconds = here.timeSeconds;
        target.pose = spotOnPath;
        target.heading = here.heading;
        target.fieldSpeeds = ahead.fieldSpeeds;
        target.linearVelocity = ahead.linearVelocity;
        target.feedforwards = ahead.feedforwards;

        // the path starts at 0 speed, so without this we'd never get going. creep forward instead
        // never creep faster than half the path's own speed limit, so a slow path stays slow
        double creep = Math.min(MIN_SPEED, ReactivePathing.fastestOf(path).maxVelocityMPS() / 2);
        if (!nearTheEnd && Math.abs(ahead.linearVelocity) < creep) {
            double vx = creep * here.heading.getCos();
            double vy = creep * here.heading.getSin();
            target.fieldSpeeds = new ChassisSpeeds(vx, vy, ahead.fieldSpeeds.omegaRadiansPerSecond);
            target.linearVelocity = creep;
        }
        return target;
    }

    // same rules as PathPlanner's follower: use the pre-made trajectory if we're already moving
    // about how the path expects, otherwise make a new one from how we're moving now
    private PathPlannerTrajectory makeTrajectory(Pose2d pose, ChassisSpeeds speeds) {
        if (path.getIdealStartingState() != null) {
            double speed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
            boolean closeEnoughSpeed = Math.abs(speed - path.getIdealStartingState().velocityMPS()) <= 0.25;
            boolean closeEnoughRotation = true;
            if (ReactivePathing.robotConfig.isHolonomic) {
                double turn = pose.getRotation().minus(path.getIdealStartingState().rotation()).getDegrees();
                closeEnoughRotation = Math.abs(turn) <= 30.0;
            }
            if (closeEnoughSpeed && closeEnoughRotation) {
                return path.getIdealTrajectory(ReactivePathing.robotConfig).orElseThrow();
            }
        }
        return path.generateTrajectory(speeds, pose.getRotation(), ReactivePathing.robotConfig);
    }

    // finds the spot on the path closest to the robot and moves "progress" up to it.
    // it checks the little line between each pair of steps (not just the steps themselves),
    // because the steps can be 20 cm apart and we'd get stuck between them
    private void updateProgress(Translation2d robot) {
        if (states.size() < 2) {
            lastStep = states.size() - 1;
            return;
        }
        double searchUntil = progress + LOOK_AHEAD_SECONDS;
        int bestStep = -1;
        double bestDistance = Double.POSITIVE_INFINITY;
        double bestProgress = progress;
        Pose2d bestSpot = spotOnPath;
        int first = Math.max(0, Math.min(lastStep, states.size() - 2));
        for (int i = first; i < states.size() - 1; i++) {
            PathPlannerTrajectoryState a = states.get(i);
            PathPlannerTrajectoryState b = states.get(i + 1);
            if (a.timeSeconds > searchUntil) {
                break;
            }
            // closest point on the line from a to b (fraction 0 = at a, 1 = at b)
            Translation2d start = a.pose.getTranslation();
            Translation2d line = b.pose.getTranslation().minus(start);
            double length = line.getNorm();
            double fraction = 0.0;
            if (length > 1e-9) {
                Translation2d toRobot = robot.minus(start);
                fraction = (toRobot.getX() * line.getX() + toRobot.getY() * line.getY()) / (length * length);
                fraction = Math.max(0.0, Math.min(1.0, fraction));
            }
            Translation2d closest = start.plus(line.times(fraction));
            double distance = closest.getDistance(robot);
            if (distance <= bestDistance) {
                bestDistance = distance;
                bestStep = i;
                bestProgress = a.timeSeconds + secondsToGo(a, b, fraction * length, length);
                bestSpot = new Pose2d(closest, a.pose.getRotation().interpolate(b.pose.getRotation(), fraction));
            }
        }
        // only ever move forward
        if (bestStep >= 0 && bestProgress >= progress) {
            progress = bestProgress;
            spotOnPath = bestSpot;
            lastStep = bestStep;
            if (progress >= states.get(states.size() - 1).timeSeconds - 1e-6) {
                lastStep = states.size() - 1;
            }
        }
    }

    // how many seconds it takes to go "distance" meters into the line from a to b.
    // the robot speeds up or slows down evenly between a and b, so it's the physics class formula
    // d = v*t + a*t^2/2, solved for t. (that matches how PathPlanner itself fills in between steps)
    private static double secondsToGo(PathPlannerTrajectoryState a, PathPlannerTrajectoryState b, double distance, double length) {
        double lineSeconds = b.timeSeconds - a.timeSeconds;
        if (length < 1e-9 || lineSeconds <= 0) {
            return 0.0;
        }
        double startSpeed = Math.abs(a.linearVelocity);
        double endSpeed = Math.abs(b.linearVelocity);
        double accel = (endSpeed * endSpeed - startSpeed * startSpeed) / (2 * length);
        double seconds;
        if (Math.abs(accel) < 1e-6) {
            if (startSpeed < 1e-6) {
                return lineSeconds * distance / length;
            }
            seconds = distance / startSpeed; // constant speed
        } else {
            double underRoot = Math.max(0.0, startSpeed * startSpeed + 2 * accel * distance);
            seconds = (Math.sqrt(underRoot) - startSpeed) / accel;
        }
        return Math.max(0.0, Math.min(lineSeconds, seconds));
    }

    // are we done? we have to be in the last bit of the path, and actually at the end spot
    private boolean atTheEnd() {
        if (trajectory.getTotalTimeSeconds() - progress > END_SECONDS) {
            return false;
        }
        PathPlannerTrajectoryState end = states.get(states.size() - 1);
        if (path.getGoalEndState().velocityMPS() >= 0.1) {
            // the path ends while still moving (it flows into the next one), so just reach the last step
            return lastStep >= states.size() - 1;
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
