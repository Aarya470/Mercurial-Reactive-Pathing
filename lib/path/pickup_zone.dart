import 'dart:math';

import 'package:pathplanner/path/obstacle_region.dart';
import 'package:pathplanner/path/pathplanner_path.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';

// The orange pickup zone on game piece regions.
// This file makes the starting box around a region, and stops corners from getting dragged too far.
class PickupZone {
  static const double endPadding =
      0.4; // extra room past each end of the region (m)
  static const double sidePadding = 0.6; // extra room on each side (m)

  // how far a corner can be dragged from the region: 75% of the region's length,
  // but never less than 1 m or more than 4 m
  static const double minReach = 1.0;
  static const double maxReach = 4.0;
  static const double reachPerMeter = 0.75;

  static const double _step = 0.05; // how finely we sample the path

  // a bunch of points along the part of the path the region covers
  static List<Translation2d> regionPoints(
      PathPlannerPath path, ObstacleRegion region) {
    final num start = region.startPos;
    final num end = max(region.startPos, region.endPos);
    final List<Translation2d> points = [path.samplePath(start)];
    for (num t = start + _step; t < end; t += _step) {
      points.add(path.samplePath(t));
    }
    if (end > start) points.add(path.samplePath(end));
    return points;
  }

  // how long that part of the path is, in meters
  static double regionLength(PathPlannerPath path, ObstacleRegion region) {
    final points = regionPoints(path, region);
    double length = 0;
    for (int i = 1; i < points.length; i++) {
      length += points[i].getDistance(points[i - 1]).toDouble();
    }
    return length;
  }

  // how far a corner is allowed to be from the region
  static double reach(PathPlannerPath path, ObstacleRegion region) {
    return (regionLength(path, region) * reachPerMeter)
        .clamp(minReach, maxReach)
        .toDouble();
  }

  // the starting zone: a box lined up with the region that covers all of it, plus padding
  static List<Translation2d> defaultZone(
      PathPlannerPath path, ObstacleRegion region) {
    final points = regionPoints(path, region);

    // which way the region points
    Translation2d dir = points.last - points.first;
    if (dir.norm < 0.05) {
      // the region has basically no length, so use the path's direction there (or just straight)
      final num t = region.startPos;
      final Translation2d ahead =
          path.samplePath(t + 0.05) - path.samplePath(t);
      if (ahead.norm > 1e-6) {
        dir = ahead;
      } else {
        dir = const Translation2d(1, 0);
      }
    }
    final Translation2d along = dir / dir.norm; // 1 m along the region
    final Translation2d across =
        Translation2d(-along.y, along.x); // 1 m sideways

    // measure how far the region goes along and across, then add padding
    double alongMin = double.infinity, alongMax = -double.infinity;
    double acrossMin = double.infinity, acrossMax = -double.infinity;
    for (final p in points) {
      final double a = (p.x * along.x + p.y * along.y).toDouble();
      final double b = (p.x * across.x + p.y * across.y).toDouble();
      alongMin = min(alongMin, a);
      alongMax = max(alongMax, a);
      acrossMin = min(acrossMin, b);
      acrossMax = max(acrossMax, b);
    }
    alongMin -= endPadding;
    alongMax += endPadding;
    acrossMin -= sidePadding;
    acrossMax += sidePadding;

    Translation2d corner(double a, double b) => along * a + across * b;
    // on a curvy region the box corners can end up too far out, so pull them in
    return [
      for (final c in [
        corner(alongMin, acrossMin),
        corner(alongMax, acrossMin),
        corner(alongMax, acrossMax),
        corner(alongMin, acrossMax),
      ])
        clampCorner(path, region, c),
    ];
  }

  // is the point inside the zone? (shoot a line to the right, count edge crossings: odd = inside)
  static bool contains(List<Translation2d> zone, Translation2d p) {
    bool inside = false;
    int j = zone.length - 1;
    for (int i = 0; i < zone.length; i++) {
      final a = zone[i];
      final b = zone[j];
      final bool crossesOurHeight = (a.y > p.y) != (b.y > p.y);
      if (crossesOurHeight) {
        final num edgeX = (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x;
        if (p.x < edgeX) {
          inside = !inside;
        }
      }
      j = i;
    }
    return inside;
  }

  // false if two edges of the zone cross each other (a bowtie shape has no clear inside)
  static bool isSimple(List<Translation2d> zone) {
    final int n = zone.length;
    if (n < 4) return true;
    for (int i = 0; i < n; i++) {
      for (int j = i + 1; j < n; j++) {
        // edges next to each other share a corner, so they always touch. skip those
        if (j == i + 1 || (i == 0 && j == n - 1)) continue;
        if (_linesCross(
            zone[i], zone[(i + 1) % n], zone[j], zone[(j + 1) % n])) {
          return false;
        }
      }
    }
    return true;
  }

  // do the lines a-b and c-d cross? (each line's ends have to be on opposite sides of the other)
  static bool _linesCross(
      Translation2d a, Translation2d b, Translation2d c, Translation2d d) {
    num side(Translation2d o, Translation2d p, Translation2d q) =>
        (p.x - o.x) * (q.y - o.y) - (p.y - o.y) * (q.x - o.x);
    final num d1 = side(c, d, a);
    final num d2 = side(c, d, b);
    final num d3 = side(a, b, c);
    final num d4 = side(a, b, d);
    return ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) &&
        ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0));
  }

  // if a dragged corner is too far from the region, pull it back in to the limit
  static Translation2d clampCorner(
      PathPlannerPath path, ObstacleRegion region, Translation2d corner) {
    final points = regionPoints(path, region);
    Translation2d closest = points.first;
    num best = double.infinity;
    for (int i = 0; i < points.length; i++) {
      Translation2d q = points[i];
      if (i + 1 < points.length) {
        q = _closestOnLine(points[i], points[i + 1], corner);
      }
      final num d = q.getDistance(corner);
      if (d < best) {
        best = d;
        closest = q;
      }
    }
    final double limit = reach(path, region);
    if (best <= limit) return corner;
    return closest + (corner - closest) * (limit / best);
  }

  // the closest point to p on the line from a to b
  static Translation2d _closestOnLine(
      Translation2d a, Translation2d b, Translation2d p) {
    final Translation2d ab = b - a;
    final num lengthSquared = ab.x * ab.x + ab.y * ab.y;
    if (lengthSquared < 1e-12) return a;
    final num t =
        (((p.x - a.x) * ab.x + (p.y - a.y) * ab.y) / lengthSquared).clamp(0, 1);
    return a + ab * t;
  }
}
