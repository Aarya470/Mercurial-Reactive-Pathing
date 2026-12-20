import 'dart:math';

import 'package:pathplanner/path/constraints_zone.dart';
import 'package:pathplanner/path/event_marker.dart';
import 'package:pathplanner/path/obstacle_region.dart';
import 'package:pathplanner/path/path_constraints.dart';
import 'package:pathplanner/path/pathplanner_path.dart';
import 'package:pathplanner/path/point_towards_zone.dart';
import 'package:pathplanner/path/rotation_target.dart';
import 'package:pathplanner/path/waypoint.dart';
import 'package:pathplanner/trajectory/trajectory.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';

// The whole route a robot drives when it diverts: the main path up to the end of the region,
// then the backup ("pivot") path. The app uses this to draw and preview the divert.
class PivotRoute {
  static PathPlannerPath build(PathPlannerPath main, ObstacleRegion region) {
    PathPlannerPath divert = region.divertPath!;
    int n = main.waypoints.length;
    // the split happens at the end of the region: curve number i, t of the way along it
    int i = min(region.endPos.floor(), n - 2).clamp(0, n - 2);
    double t = (region.endPos - i).clamp(0.0, 1.0).toDouble();

    // the 4 points that shape that curve (2 waypoints + their 2 handles)

    Waypoint a = main.waypoints[i];
    Waypoint b = main.waypoints[i + 1];
    Translation2d p0 = a.anchor;
    Translation2d p1 = a.anchor;
    if (a.nextControl != null) {
      p1 = a.nextControl!;
    }
    Translation2d p2 = b.anchor;
    if (b.prevControl != null) {
      p2 = b.prevControl!;
    }
    Translation2d p3 = b.anchor;

    // cut the curve at t (same de Casteljau trick as PathTools.java on the robot side)
    Translation2d q1 = _lerp(p0, p1, t);
    Translation2d q2 = _lerp(p1, p2, t);
    Translation2d q3 = _lerp(p2, p3, t);
    Translation2d r1 = _lerp(q1, q2, t);
    Translation2d r2 = _lerp(q2, q3, t);
    Translation2d split = _lerp(r1, r2, t);

    // main path waypoints up to the split, then the backup path from where its file says it
    // starts (syncDivertStart keeps that at the split). It is not moved here, so the preview
    // shows what the robot will drive.
    List<Waypoint> route =
        PathPlannerPath.cloneWaypoints(main.waypoints.sublist(0, i + 1));
    route.last.nextControl = q1;
    List<Waypoint> pivot = PathPlannerPath.cloneWaypoints(divert.waypoints);
    if (pivot.isNotEmpty) {
      pivot.first.prevControl = r1 + (pivot.first.anchor - split);
    }

    // glue them together into one path with the main path's settings and the backup's ending
    PathPlannerPath result = PathPlannerPath.defaultPath(
      pathDir: main.pathDir,
      fs: main.fs,
      name: '${main.name} pivot route',
    );
    List<Waypoint> waypoints = [];
    waypoints.addAll(route);
    waypoints.addAll(pivot);
    for (Waypoint w in waypoints) {
      w.prevControl ??= w.anchor;
      w.nextControl ??= w.anchor;
    }
    result.waypoints = waypoints;
    result.globalConstraints = main.globalConstraints.clone();
    result.useDefaultConstraints = main.useDefaultConstraints;
    result.reversed = main.reversed;
    result.idealStartingState = main.idealStartingState;
    result.goalEndState = divert.goalEndState.clone();

    num splitPos = i + t;
    _RouteMath math = _RouteMath(i, t, splitPos);

    // copy over the zones, rotations and markers: the main path's ones before the split,
    // and all the backup path's ones, with their positions moved to fit the new path

    List<ConstraintsZone> constraintZones = [];
    for (ConstraintsZone zone in main.constraintZones) {
      if (zone.minWaypointRelativePos < splitPos) {
        ConstraintsZone copy = zone.clone();
        copy.minWaypointRelativePos =
            math.fromMain(zone.minWaypointRelativePos);
        copy.maxWaypointRelativePos =
            math.fromMain(min(zone.maxWaypointRelativePos, splitPos));
        constraintZones.add(copy);
      }
    }
    for (ConstraintsZone zone in divert.constraintZones) {
      ConstraintsZone copy = zone.clone();
      copy.minWaypointRelativePos = math.fromPivot(zone.minWaypointRelativePos);
      copy.maxWaypointRelativePos = math.fromPivot(zone.maxWaypointRelativePos);
      constraintZones.add(copy);
    }
    // the robot drives the backup path with the backup path's own limits. This zone comes after
    // the backup path's zones, so those still win where they are
    if (pivot.isNotEmpty) {
      constraintZones.add(ConstraintsZone(
        name: 'Diverge path',
        minWaypointRelativePos: math.fromPivot(0),
        maxWaypointRelativePos: waypoints.length - 1,
        constraints: _zoneConstraints(divert.globalConstraints),
      ));
    }
    result.constraintZones = constraintZones;

    List<PointTowardsZone> pointZones = [];
    for (PointTowardsZone zone in main.pointTowardsZones) {
      if (zone.minWaypointRelativePos < splitPos) {
        PointTowardsZone copy = zone.clone();
        copy.minWaypointRelativePos =
            math.fromMain(zone.minWaypointRelativePos);
        copy.maxWaypointRelativePos =
            math.fromMain(min(zone.maxWaypointRelativePos, splitPos));
        pointZones.add(copy);
      }
    }
    for (PointTowardsZone zone in divert.pointTowardsZones) {
      PointTowardsZone copy = zone.clone();
      copy.minWaypointRelativePos = math.fromPivot(zone.minWaypointRelativePos);
      copy.maxWaypointRelativePos = math.fromPivot(zone.maxWaypointRelativePos);
      pointZones.add(copy);
    }
    result.pointTowardsZones = pointZones;

    List<RotationTarget> rotations = [];
    for (RotationTarget target in main.rotationTargets) {
      if (target.waypointRelativePos < splitPos) {
        RotationTarget copy = target.clone();
        copy.waypointRelativePos = math.fromMain(target.waypointRelativePos);
        rotations.add(copy);
      }
    }
    // the backup path starts from its ideal starting rotation (it has no target at its start)
    if (pivot.isNotEmpty) {
      rotations.add(
          RotationTarget(math.fromPivot(0), divert.idealStartingState.rotation));
    }
    for (RotationTarget target in divert.rotationTargets) {
      if (target.waypointRelativePos.abs() < 1e-9) continue;
      RotationTarget copy = target.clone();
      copy.waypointRelativePos = math.fromPivot(target.waypointRelativePos);
      rotations.add(copy);
    }
    result.rotationTargets = rotations;

    List<EventMarker> markers = [];
    for (EventMarker marker in main.eventMarkers) {
      if (marker.waypointRelativePos < splitPos) {
        EventMarker copy = marker.clone();
        copy.waypointRelativePos = math.fromMain(marker.waypointRelativePos);
        if (marker.endWaypointRelativePos != null) {
          copy.endWaypointRelativePos =
              math.fromMain(min(marker.endWaypointRelativePos!, splitPos));
        }
        markers.add(copy);
      }
    }
    for (EventMarker marker in divert.eventMarkers) {
      EventMarker copy = marker.clone();
      copy.waypointRelativePos = math.fromPivot(marker.waypointRelativePos);
      if (marker.endWaypointRelativePos != null) {
        copy.endWaypointRelativePos =
            math.fromPivot(marker.endWaypointRelativePos!);
      }
      markers.add(copy);
    }
    result.eventMarkers = markers;

    result.generatePathPoints();
    return result;
  }

  /// A path's global limits as a zone's limits (a zone has no "unlimited" switch of its own)
  static PathConstraints _zoneConstraints(PathConstraints c) {
    if (!c.unlimited) {
      return c.clone();
    }
    return PathConstraints(
      maxVelocityMPS: double.infinity,
      maxAccelerationMPSSq: double.infinity,
      maxAngularVelocityDeg: double.infinity,
      maxAngularAccelerationDeg: double.infinity,
      nominalVoltage: c.nominalVoltage,
      unlimited: true,
    );
  }

  /// Put a diverge path's start where its region ends on the main path, facing the way the
  /// robot faces there, and regenerate it. The main path's path points must be generated.
  /// Returns true if the start moved or turned (so the main path file needs saving).
  static bool syncDivertStart(PathPlannerPath main, ObstacleRegion region) {
    final PathPlannerPath? divert = region.divertPath;
    if (divert == null || divert.waypoints.isEmpty || main.waypoints.length < 2) {
      return false;
    }
    final Translation2d at = main.samplePath(region.endPos);
    final Rotation2d rotation =
        PathPlannerTrajectory.holonomicRotationAt(main, region.endPos);

    final Waypoint first = divert.waypoints.first;
    // No rotation target at the start: in PathPlannerLib a target at position 0 blends with
    // t = 0/0 (NaN), which comes out as 0 degrees, so the robot would swing toward 0 degrees as
    // the divert begins. The ideal starting state alone sets the start rotation. Older files have
    // such a target, so it is removed.
    final bool hasStartTarget =
        divert.rotationTargets.any((t) => t.waypointRelativePos.abs() < 1e-9);
    final bool alreadySynced = first.anchor.getDistance(at) < 1e-6 &&
        _sameRotation(divert.idealStartingState.rotation, rotation) &&
        !hasStartTarget;

    if (!alreadySynced) {
      final Translation2d delta = at - first.anchor;
      first.anchor = at;
      if (first.prevControl != null) first.prevControl = first.prevControl! + delta;
      if (first.nextControl != null) first.nextControl = first.nextControl! + delta;
      divert.rotationTargets.removeWhere((t) => t.waypointRelativePos.abs() < 1e-9);
      divert.idealStartingState.rotation = rotation;
    }
    divert.generatePathPoints();
    return !alreadySynced;
  }

  /// syncDivertStart for every region of the main path. Returns true if any start changed.
  static bool syncDivertStarts(PathPlannerPath main) {
    bool changed = false;
    for (final region in main.obstacleRegions) {
      if (syncDivertStart(main, region)) {
        changed = true;
      }
    }
    return changed;
  }

  static bool _sameRotation(Rotation2d a, Rotation2d b) {
    return (a - b).degrees.abs() < 1e-6;
  }

  static Translation2d _lerp(Translation2d a, Translation2d b, double t) {
    return Translation2d(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t);
  }
}

// moves positions from the main path or the backup path onto the glued-together route
class _RouteMath {
  final int i;
  final double t;
  final num splitPos;

  _RouteMath(this.i, this.t, this.splitPos);

  // main path spots: the cut curve got shorter, so stretch spots on it
  num fromMain(num pos) {
    if (pos <= i || t <= 0) {
      return pos;
    }
    return i + (pos - i) / t;
  }

  // backup path spots: they come after the main path's waypoints
  num fromPivot(num pos) {
    return pos + i + 1;
  }
}
