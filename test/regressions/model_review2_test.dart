import 'dart:convert';

import 'package:file/memory.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:pathplanner/path/obstacle_region.dart';
import 'package:pathplanner/path/path_constraints.dart';
import 'package:pathplanner/path/pathplanner_path.dart';
import 'package:pathplanner/path/pivot_route.dart';
import 'package:pathplanner/path/rotation_target.dart';
import 'package:pathplanner/path/waypoint.dart';
import 'package:pathplanner/trajectory/config.dart';
import 'package:pathplanner/trajectory/trajectory.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:shared_preferences/shared_preferences.dart';

PathPlannerPath _main(MemoryFileSystem fs) {
  final p = PathPlannerPath.defaultPath(name: 'main', pathDir: '/paths', fs: fs);
  p.waypoints = [
    Waypoint(
        anchor: const Translation2d(2.0, 4.0),
        nextControl: const Translation2d(3.0, 4.0)),
    Waypoint(
        prevControl: const Translation2d(4.0, 6.0),
        anchor: const Translation2d(5.0, 6.0),
        nextControl: const Translation2d(6.0, 6.0)),
    Waypoint(
        prevControl: const Translation2d(7.0, 4.0),
        anchor: const Translation2d(8.0, 4.0)),
  ];
  p.idealStartingState.rotation = Rotation2d.fromDegrees(30);
  p.goalEndState.rotation = Rotation2d.fromDegrees(120);
  p.generatePathPoints();
  return p;
}

PathPlannerPath _divert(MemoryFileSystem fs) {
  final d = PathPlannerPath.defaultPath(name: 'd', pathDir: '/paths', fs: fs);
  d.waypoints = [
    Waypoint(
        anchor: const Translation2d(3.0, 4.0),
        nextControl: const Translation2d(3.0, 3.0)),
    Waypoint(
        prevControl: const Translation2d(3.0, 1.5),
        anchor: const Translation2d(3.0, 0.5)),
  ];
  d.isNested = true;
  d.generatePathPoints();
  return d;
}

void main() {
  late MemoryFileSystem fs;
  late SharedPreferences prefs;
  setUp(() async {
    fs = MemoryFileSystem();
    await fs.directory('/paths').create(recursive: true);
    SharedPreferences.setMockInitialValues({});
    prefs = await SharedPreferences.getInstance();
  });

  test('synced divert: first trajectory state rotation is a number', () {
    final main = _main(fs);
    final region = ObstacleRegion(
        startPos: 0.5, endPos: 1.3, action: RegionAction.divert,
        divertPath: _divert(fs));
    main.obstacleRegions = [region];
    PivotRoute.syncDivertStarts(main);
    final divert = region.divertPath!;
    final traj = PathPlannerTrajectory(
        path: divert, robotConfig: RobotConfig.fromPrefs(prefs));
    // ignore: avoid_print
    print('state0 rot=${traj.states[0].pose.rotation.degrees} '
        'state1 rot=${traj.states[1].pose.rotation.degrees} '
        'total=${traj.getTotalTimeSeconds()}');
    final want = divert.idealStartingState.rotation;
    expect((traj.states[0].pose.rotation - want).degrees.abs(), lessThan(1e-6),
        reason: 'the rotation target at 0 makes t = 0/0 = NaN, which comes out as 0 deg');
  });

  test('robot-side trajectory (startingRotation = robot heading) is NaN-free', () {
    final main = _main(fs);
    final region = ObstacleRegion(
        startPos: 0.5, endPos: 1.3, action: RegionAction.divert,
        divertPath: _divert(fs));
    main.obstacleRegions = [region];
    PivotRoute.syncDivertStarts(main);
    final traj = PathPlannerTrajectory(
        path: region.divertPath!,
        startingRotation: Rotation2d.fromDegrees(10),
        robotConfig: RobotConfig.fromPrefs(prefs));
    expect(traj.states[0].pose.rotation.degrees, closeTo(10, 1e-6));
  });

  test('holonomicRotationAt equals the trajectory at every path point incl. first/last', () {
    final main = _main(fs);
    main.rotationTargets = [
      RotationTarget(0.4, Rotation2d.fromDegrees(-150)),
      RotationTarget(1.0, Rotation2d.fromDegrees(170)),
      RotationTarget(1.97, Rotation2d.fromDegrees(10)),
    ];
    main.generatePathPoints();
    final traj = PathPlannerTrajectory(
        path: main, robotConfig: RobotConfig.fromPrefs(prefs));
    for (int i = 0; i < main.pathPoints.length; i++) {
      final a = PathPlannerTrajectory.holonomicRotationAt(
          main, main.pathPoints[i].waypointPos);
      expect((a - traj.states[i].pose.rotation).degrees.abs(), lessThan(1e-6),
          reason: 'point $i pos ${main.pathPoints[i].waypointPos}');
    }
  });

  test('load-time sync is idempotent after a JSON round trip', () {
    final main = _main(fs);
    final region = ObstacleRegion(
        startPos: 0.5, endPos: 1.37, action: RegionAction.divert,
        divertPath: _divert(fs));
    main.obstacleRegions = [region];
    expect(PivotRoute.syncDivertStarts(main), isTrue);
    final json = jsonDecode(jsonEncode(main));
    final again = PathPlannerPath.fromJson(json, 'main', '/paths', fs);
    expect(PivotRoute.syncDivertStarts(again), isFalse);
  });

  test('unlimited divert preview generates', () {
    final main = _main(fs);
    final d = _divert(fs);
    d.globalConstraints = PathConstraints(unlimited: true);
    final region = ObstacleRegion(
        startPos: 0.5, endPos: 1.3, action: RegionAction.divert, divertPath: d);
    main.obstacleRegions = [region];
    PivotRoute.syncDivertStarts(main);
    final route = PivotRoute.build(main, region);
    final traj = PathPlannerTrajectory(
        path: route, robotConfig: RobotConfig.fromPrefs(prefs));
    expect(traj.getTotalTimeSeconds().isFinite, isTrue);
  });

  test('rotation target placed at a main waypoint 0 does not break holonomicRotationAt', () {
    final main = _main(fs);
    main.rotationTargets = [RotationTarget(0, Rotation2d.fromDegrees(-60))];
    main.generatePathPoints();
    final r = PathPlannerTrajectory.holonomicRotationAt(main, 0);
    expect(r.degrees, closeTo(-60, 1e-6));
  });
}
