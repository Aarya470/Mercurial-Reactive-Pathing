package com.mercury1089.reactivepathing;

import com.pathplanner.lib.path.ConstraintsZone;
import com.pathplanner.lib.path.EventMarker;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import com.pathplanner.lib.path.PointTowardsZone;
import com.pathplanner.lib.path.RotationTarget;
import com.pathplanner.lib.path.Waypoint;
import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.ArrayList;
import java.util.List;

/** Math helpers for paths and the field. */
class PathTools {
    // Cuts a path at cutPos and gives back just the part after it (null if nothing is left).
    // We use it to get back on a path after waiting or picking up a piece.
    //
    // How it works: between two waypoints a path is a curve shaped by 4 points (2 waypoints and
    // their 2 control handles). There's a trick (de Casteljau) that splits that curve anywhere into
    // 2 smaller curves with the exact same shape. We keep the 2nd one, plus every waypoint after it.
    static PathPlannerPath restOfPath(PathPlannerPath path, double cutPos) {
        List<Waypoint> waypoints = path.getWaypoints();
        int segments = waypoints.size() - 1;
        if (cutPos <= 0.0) {
            return path; // cutting at the start = the whole path
        }
        if (cutPos >= segments - 0.01) {
            return null; // cutting at the end = nothing left
        }

        int seg = (int) Math.floor(cutPos); // which curve we're cutting
        double t = cutPos - seg; // how far along that curve (0 to 1)

        // the 4 points that shape this curve
        Translation2d p0 = waypoints.get(seg).anchor();
        Translation2d p1 = waypoints.get(seg).nextControl();
        Translation2d p2 = waypoints.get(seg + 1).prevControl();
        Translation2d p3 = waypoints.get(seg + 1).anchor();

        // the de Casteljau trick: keep blending neighbors at t until there's one point left
        Translation2d p01 = lerp(p0, p1, t);
        Translation2d p12 = lerp(p1, p2, t);
        Translation2d p23 = lerp(p2, p3, t);
        Translation2d p012 = lerp(p01, p12, t);
        Translation2d p123 = lerp(p12, p23, t);
        Translation2d cutPoint = lerp(p012, p123, t); // this is exactly on the path

        // new path: start at the cut point, then the rest of the waypoints like before
        List<Waypoint> newWaypoints = new ArrayList<>();
        newWaypoints.add(new Waypoint(null, cutPoint, p123));
        newWaypoints.add(new Waypoint(p23, p3, waypoints.get(seg + 1).nextControl()));
        for (int i = seg + 2; i < waypoints.size(); i++) {
            newWaypoints.add(waypoints.get(i));
        }

        // now keep everything that's after the cut (rotations, speed zones, point-at zones,
        // markers) and shift their positions so they line up with the shorter path
        List<RotationTarget> rotations = new ArrayList<>();
        for (RotationTarget target : path.getRotationTargets()) {
            if (target.position() >= cutPos) {
                rotations.add(new RotationTarget(newPosition(target.position(), cutPos), target.rotation()));
            }
        }

        List<ConstraintsZone> constraintZones = new ArrayList<>();
        for (ConstraintsZone zone : path.getConstraintZones()) {
            if (zone.maxPosition() > cutPos) {
                double start = Math.max(zone.minPosition(), cutPos);
                constraintZones.add(new ConstraintsZone(newPosition(start, cutPos), newPosition(zone.maxPosition(), cutPos), zone.constraints()));
            }
        }

        List<PointTowardsZone> pointZones = new ArrayList<>();
        for (PointTowardsZone zone : path.getPointTowardsZones()) {
            if (zone.maxPosition() > cutPos) {
                double start = Math.max(zone.minPosition(), cutPos);
                double end = newPosition(zone.maxPosition(), cutPos);
                pointZones.add(new PointTowardsZone(zone.name(), zone.targetPosition(), zone.rotationOffset(), newPosition(start, cutPos), end));
            }
        }

        List<EventMarker> markers = new ArrayList<>();
        for (EventMarker marker : path.getEventMarkers()) {
            boolean isZone = marker.endPosition() >= 0.0;
            if (!isZone && marker.position() >= cutPos) {
                markers.add(new EventMarker(marker.triggerName(), newPosition(marker.position(), cutPos), -1.0, marker.command()));
            }
            if (isZone && marker.endPosition() > cutPos) {
                double start = Math.max(marker.position(), cutPos);
                double end = newPosition(marker.endPosition(), cutPos);
                markers.add(new EventMarker(marker.triggerName(), newPosition(start, cutPos), end, marker.command()));
            }
        }

        PathPlannerPath rest = new PathPlannerPath(newWaypoints, rotations, pointZones, constraintZones, markers, path.getGlobalConstraints(), null,
                path.getGoalEndState(), path.isReversed());
        rest.name = path.name;
        rest.preventFlipping = path.preventFlipping;
        return rest;
    }

    // where a spot on the old path ends up on the cut path
    static double newPosition(double oldPos, double cutPos) {
        int seg = (int) Math.floor(cutPos);
        double t = cutPos - seg;
        if (oldPos < seg + 1) {
            // it's on the curve we cut, which got shorter, so stretch it to fit
            return (oldPos - cutPos) / (1.0 - t);
        }
        return oldPos - seg; // later curves just slide back
    }

    private static Translation2d lerp(Translation2d a, Translation2d b, double t) {
        return a.interpolate(b, t);
    }

    // flip a point top-to-bottom on the field
    static Translation2d mirror(Translation2d position) {
        return new Translation2d(position.getX(), FlippingUtil.fieldSizeY - position.getY());
    }

    // the rotation the path wants at this spot (blends between its rotation targets)
    static Rotation2d rotationAt(PathPlannerPath path, double pos) {
        List<Double> positions = new ArrayList<>();
        List<Rotation2d> rotations = new ArrayList<>();
        if (path.getIdealStartingState() != null) {
            positions.add(0.0);
            rotations.add(path.getIdealStartingState().rotation());
        }
        List<RotationTarget> targets = new ArrayList<>(path.getRotationTargets());
        targets.sort((a, b) -> Double.compare(a.position(), b.position()));
        for (RotationTarget target : targets) {
            positions.add(target.position());
            rotations.add(target.rotation());
        }
        List<PathPoint> points = path.getAllPathPoints();
        if (path.getGoalEndState() != null && !points.isEmpty()) {
            positions.add(points.get(points.size() - 1).waypointRelativePos);
            rotations.add(path.getGoalEndState().rotation());
        }

        if (positions.isEmpty()) {
            return null;
        }
        if (pos <= positions.get(0)) {
            return rotations.get(0);
        }
        for (int i = 1; i < positions.size(); i++) {
            if (pos <= positions.get(i)) {
                double span = positions.get(i) - positions.get(i - 1);
                double t = 1.0;
                if (span > 1e-9) {
                    t = (pos - positions.get(i - 1)) / span;
                }
                return rotations.get(i - 1).interpolate(rotations.get(i), t);
            }
        }
        return rotations.get(rotations.size() - 1);
    }

    // is the point inside the shape? (shoot a line to the right and count how many edges it
    // crosses. odd = inside, even = outside)
    static boolean isInside(List<Translation2d> polygon, Translation2d point) {
        boolean inside = false;
        int j = polygon.size() - 1;
        for (int i = 0; i < polygon.size(); i++) {
            Translation2d a = polygon.get(i);
            Translation2d b = polygon.get(j);
            boolean crosses = (a.getY() > point.getY()) != (b.getY() > point.getY());
            if (crosses) {
                double slope = (b.getX() - a.getX()) / (b.getY() - a.getY());
                double xAtY = a.getX() + slope * (point.getY() - a.getY());
                if (point.getX() < xAtY) {
                    inside = !inside;
                }
            }
            j = i;
        }
        return inside;
    }
}
