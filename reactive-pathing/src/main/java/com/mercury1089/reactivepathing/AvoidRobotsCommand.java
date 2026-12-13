package com.mercury1089.reactivepathing;

import com.mercury1089.detection.Sighting;
import com.pathplanner.lib.pathfinding.Pathfinding;
import edu.wpi.first.math.Pair;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.WrapperCommand;
import java.util.ArrayList;
import java.util.List;

/** Wraps a pathfind so it drives around robots the camera sees. */
// While it runs, every robot the camera saw in the last half second gets handed to PathPlanner's
// pathfinder as a 2 m x 2 m box to avoid. The pathfinder re-plans if a box lands on the route.
// When it ends, the boxes get cleared.
class AvoidRobotsCommand extends WrapperCommand {
    static final double HALF_SIZE = 1.0; // each robot becomes a box 1 m out in every direction
    static final double MEMORY_SECONDS = 0.5; // keep a robot this long after the camera loses it
    static final double SAME_ROBOT_DISTANCE = 1.0; // sightings this close together are the same robot
    static final double SEND_EVERY_SECONDS = 0.25; // don't make the pathfinder re-plan more than 4x a second
    static final double MOVED_DISTANCE = 0.3; // robots that moved less than this don't count as changed
    static final double ON_US_DISTANCE = 0.5; // a "robot" this close to us is probably just us, ignore it

    private static class SeenRobot {
        final Translation2d position;
        final double time;

        SeenRobot(Translation2d position, double time) {
            this.position = position;
            this.time = time;
        }
    }

    private final Translation2d goal;
    private final List<SeenRobot> seenRobots = new ArrayList<>();
    private List<Translation2d> sent = null; // the robots we last gave the pathfinder
    private double sentTime = 0;
    private boolean avoiding; // false if there's no camera or reacting is switched off

    AvoidRobotsCommand(Command pathfinding, Translation2d goal) {
        super(pathfinding);
        this.goal = goal;
    }

    @Override
    public void initialize() {
        seenRobots.clear();
        sent = null;
        avoiding = ReactivePathing.robotCamera != null && ReactivePathing.isReactingOn();
        if (avoiding) {
            sendObstacles(true);
        }
        super.initialize();
    }

    @Override
    public void execute() {
        if (avoiding) {
            sendObstacles(false);
        }
        super.execute();
    }

    @Override
    public void end(boolean interrupted) {
        super.end(interrupted);
        if (sent != null && !sent.isEmpty()) {
            Pathfinding.setDynamicObstacles(List.of(), robotPosition());
        }
        sent = null;
    }

    // update the robots we know about and give them to the pathfinder.
    // now = true sends right away, otherwise only when something changed (so it doesn't re-plan nonstop)
    private void sendObstacles(boolean now) {
        double time = Timer.getFPGATimestamp();

        // forget old robots, add the ones the camera sees right now
        List<SeenRobot> kept = new ArrayList<>();
        for (SeenRobot old : seenRobots) {
            if (time - old.time <= MEMORY_SECONDS) {
                kept.add(old);
            }
        }
        for (Sighting robot : ReactivePathing.robotCamera.getRobots()) {
            Translation2d position = robot.getFieldPosition();
            if (position == null) {
                continue;
            }
            List<SeenRobot> notThisOne = new ArrayList<>();
            for (SeenRobot old : kept) {
                boolean sameRobot = old.time < time && old.position.getDistance(position) < SAME_ROBOT_DISTANCE;
                if (!sameRobot) {
                    notThisOne.add(old);
                }
            }
            notThisOne.add(new SeenRobot(position, time));
            kept = notThisOne;
        }
        seenRobots.clear();
        seenRobots.addAll(kept);

        // skip robots sitting on our goal (we'd never get there) or on top of us
        Translation2d us = robotPosition();
        List<Translation2d> robots = new ArrayList<>();
        for (SeenRobot robot : seenRobots) {
            if (!insideSquare(goal, robot.position) && robot.position.getDistance(us) >= ON_US_DISTANCE) {
                robots.add(robot.position);
            }
        }

        if (!now) {
            if (time - sentTime < SEND_EVERY_SECONDS || sameRobots(robots, sent)) {
                return;
            }
        }
        // turn each robot into a box (two opposite corners)
        List<Pair<Translation2d, Translation2d>> boxes = new ArrayList<>();
        for (Translation2d robot : robots) {
            Translation2d corner = new Translation2d(HALF_SIZE, HALF_SIZE);
            boxes.add(Pair.of(robot.minus(corner), robot.plus(corner)));
        }
        Pathfinding.setDynamicObstacles(boxes, us);
        sent = robots;
        sentTime = time;
    }

    private static boolean insideSquare(Translation2d point, Translation2d center) {
        return Math.abs(point.getX() - center.getX()) <= HALF_SIZE && Math.abs(point.getY() - center.getY()) <= HALF_SIZE;
    }

    // true if both lists have the same robots in about the same spots
    private static boolean sameRobots(List<Translation2d> a, List<Translation2d> b) {
        if (b == null || a.size() != b.size()) {
            return false;
        }
        for (Translation2d robot : a) {
            boolean found = false;
            for (Translation2d other : b) {
                if (robot.getDistance(other) < MOVED_DISTANCE) {
                    found = true;
                }
            }
            if (!found) {
                return false;
            }
        }
        return true;
    }

    private static Translation2d robotPosition() {
        return ReactivePathing.robotPose.get().getTranslation();
    }

    // for the tests
    List<Translation2d> sentRobots() {
        return sent;
    }
}
