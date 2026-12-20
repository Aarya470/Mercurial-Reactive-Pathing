package com.mercury1089.detection;

import edu.wpi.first.math.geometry.Translation2d;
import java.util.List;
import java.util.function.Supplier;

/**
 * A camera for reactive-pathing tests that reports exactly the robot sightings it's given (with
 * their own times and cut-off flags). It lives in Robot Detection's package so it can make Sightings.
 */
public class FakeCamera extends Camera {
    private final Supplier<List<Sighting>> robots;

    public FakeCamera(Supplier<List<Sighting>> robots) {
        this.robots = robots;
        robotClasses(0);
    }

    /** A robot sighting: where it is from our robot, where it is on the field, when the picture was taken. */
    public static Sighting robot(Translation2d robotRelative, Translation2d field, double timestampSeconds, boolean cutOff) {
        return new Sighting(Sighting.Type.ROBOT, Sighting.Color.UNKNOWN, 0, robotRelative, field, timestampSeconds, cutOff);
    }

    @Override
    Frame readFrame() {
        return null;
    }

    @Override
    public List<Sighting> getRobots() {
        return robots.get();
    }
}
