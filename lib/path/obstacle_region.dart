import 'package:file/file.dart';
import 'package:flutter/foundation.dart';
import 'package:pathplanner/path/pathplanner_path.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';

// A "region" is a stretch of a path that watches for a robot or a game piece.
// This file is what a region is in the app, and how it gets saved into the .path file.
// The robot library (Region.java) reads the same JSON back on the robot.

// which robots count for a robot region
enum ObstacleTeam {
  opponent,
  teammate,
  any;

  // read it back from the file (anything weird = any)
  static ObstacleTeam fromName(String? name) {
    for (final team in ObstacleTeam.values) {
      if (team.name == name) return team;
    }
    return ObstacleTeam.any;
  }
}

// what to do when the region kicks in
enum RegionAction {
  continuePath, // keep going on the path
  divert; // switch to the backup path

  static RegionAction fromName(String? name) {
    for (final action in RegionAction.values) {
      if (action.name == name) return action;
    }
    return RegionAction.continuePath;
  }
}

// what the region watches for
enum RegionTrigger {
  robot, // a robot in the way
  gamePiece; // a game piece to go grab

  static RegionTrigger fromName(String? name) {
    for (final trigger in RegionTrigger.values) {
      if (trigger.name == name) return trigger;
    }
    return RegionTrigger.robot;
  }
}

class ObstacleRegion {
  // where it starts and ends on the path. same counting as rotation targets:
  // 0 = first waypoint, 1.5 = halfway between the 2nd and 3rd waypoint
  num startPos;
  num endPos;
  ObstacleTeam obstacleTeam;
  double?
      blockTimeoutSec; // how long to sit and wait for the robot to move (null = don't wait)
  RegionAction action;
  PathPlannerPath? divertPath; // the backup path (only for divert)
  RegionTrigger trigger;

  // the orange pickup zone: its corners in meters, going around the edge.
  // a piece only gets picked up if it's inside
  List<Translation2d>? pickupZone;

  static const double defaultZoneHalfSize =
      0.75; // new zones start as a 1.5 m square

  ObstacleRegion({
    required this.startPos,
    required this.endPos,
    this.obstacleTeam = ObstacleTeam.any,
    this.blockTimeoutSec,
    this.action = RegionAction.continuePath,
    this.divertPath,
    this.trigger = RegionTrigger.robot,
    this.pickupZone,
  });

  // a square zone around a point
  static List<Translation2d> squareZone(Translation2d center,
      [double halfSize = defaultZoneHalfSize]) {
    return [
      Translation2d(center.x - halfSize, center.y - halfSize),
      Translation2d(center.x + halfSize, center.y - halfSize),
      Translation2d(center.x + halfSize, center.y + halfSize),
      Translation2d(center.x - halfSize, center.y + halfSize),
    ];
  }

  // read a region from the .path file
  ObstacleRegion.fromJson(Map<String, dynamic> json,
      {required String pathsDir, required FileSystem fs})
      : startPos = json['startPos'] ?? 0,
        endPos = json['endPos'] ?? 0,
        obstacleTeam = ObstacleTeam.fromName(json['obstacleTeam']),
        blockTimeoutSec = _secondsFromJson(json['blockTimeoutSec']),
        action = RegionAction.fromName(json['action']),
        divertPath = _backupPathFromJson(json['divertPath'], pathsDir, fs),
        trigger = RegionTrigger.fromName(json['trigger']),
        pickupZone = _zoneFromJson(json['pickupZone']);

  static double? _secondsFromJson(dynamic value) {
    if (value == null) {
      return null;
    }
    return (value as num).toDouble();
  }

  // the backup path is saved right inside the region, not as its own file
  static PathPlannerPath? _backupPathFromJson(
      dynamic value, String pathsDir, FileSystem fs) {
    if (value == null) {
      return null;
    }
    final path = PathPlannerPath.fromJson(Map<String, dynamic>.from(value),
        value['name'] ?? 'Diverge Path', pathsDir, fs);
    path.isNested = true; // "nested" = it lives inside another path's file
    return path;
  }

  static List<Translation2d>? _zoneFromJson(dynamic value) {
    if (value is! List || value.length < 3) return null;
    return [
      for (final corner in value)
        Translation2d.fromJson(Map<String, dynamic>.from(corner)),
    ];
  }

  // a full copy (used for undo/redo)
  ObstacleRegion clone() {
    return ObstacleRegion(
      startPos: startPos,
      endPos: endPos,
      obstacleTeam: obstacleTeam,
      blockTimeoutSec: blockTimeoutSec,
      action: action,
      divertPath: _copyDivertPath(),
      trigger: trigger,
      pickupZone: _copyZone(),
    );
  }

  List<Translation2d>? _copyZone() {
    if (pickupZone == null) {
      return null;
    }
    return List.of(pickupZone!);
  }

  PathPlannerPath? _copyDivertPath() {
    if (divertPath == null) return null;
    final copy = divertPath!.duplicate(divertPath!.name);
    copy.isNested = true;
    return copy;
  }

  // what gets saved into the .path file
  Map<String, dynamic> toJson() {
    return {
      'startPos': startPos,
      'endPos': endPos,
      'obstacleTeam': obstacleTeam.name,
      'blockTimeoutSec': blockTimeoutSec,
      'action': action.name,
      if (divertPath != null) 'divertPath': divertPath!.toJson(),
      'trigger': trigger.name,
      if (pickupZone != null)
        'pickupZone': [for (final c in pickupZone!) c.toJson()],
    };
  }

  // two regions are equal if everything matches (the backup path isn't compared)
  @override
  bool operator ==(Object other) =>
      other is ObstacleRegion &&
      other.runtimeType == runtimeType &&
      other.startPos == startPos &&
      other.endPos == endPos &&
      other.obstacleTeam == obstacleTeam &&
      other.blockTimeoutSec == blockTimeoutSec &&
      other.action == action &&
      other.trigger == trigger &&
      listEquals(other.pickupZone, pickupZone);

  @override
  int get hashCode {
    int zoneHash = 0;
    if (pickupZone != null) {
      zoneHash = Object.hashAll(pickupZone!);
    }
    return Object.hash(startPos, endPos, obstacleTeam, blockTimeoutSec, action,
        trigger, zoneHash);
  }
}
