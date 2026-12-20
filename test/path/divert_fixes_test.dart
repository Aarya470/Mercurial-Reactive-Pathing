import 'package:file/memory.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:pathplanner/path/constraints_zone.dart';
import 'package:pathplanner/path/obstacle_region.dart';
import 'package:pathplanner/path/path_constraints.dart';
import 'package:pathplanner/path/pathplanner_path.dart';
import 'package:pathplanner/path/pivot_route.dart';
import 'package:pathplanner/path/point_towards_zone.dart';
import 'package:pathplanner/path/rotation_target.dart';
import 'package:pathplanner/path/waypoint.dart';
import 'package:pathplanner/trajectory/config.dart';
import 'package:pathplanner/trajectory/trajectory.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:shared_preferences/shared_preferences.dart';

PathPlannerPath _mainPath(MemoryFileSystem fs) {
  final p = PathPlannerPath.defaultPath(name: 'main', pathDir: '/paths', fs: fs);
  p.waypoints = [
    Waypoint(
        anchor: const Translation2d(2.0, 4.0),
        nextControl: const Translation2d(3.0, 4.0)),
    Waypoint(
        prevControl: const Translation2d(4.0, 4.0),
        anchor: const Translation2d(5.0, 4.0),
        nextControl: const Translation2d(6.0, 4.0)),
    Waypoint(
        prevControl: const Translation2d(7.0, 4.0),
        anchor: const Translation2d(8.0, 4.0)),
  ];
  p.generatePathPoints();
  return p;
}

PathPlannerPath _divertPath(MemoryFileSystem fs) {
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
  setUp(() async {
    fs = MemoryFileSystem();
    await fs.directory('/paths').create(recursive: true);
  });

  group('holonomicRotationAt', () {
    test('matches the trajectory the editor simulates', () async {
      SharedPreferences.setMockInitialValues({});
      final prefs = await SharedPreferences.getInstance();
      final main = _mainPath(fs);
      main.rotationTargets = [RotationTarget(1.0, Rotation2d.fromDegrees(90))];
      main.goalEndState.rotation = Rotation2d.fromDegrees(-90);
      main.generatePathPoints();

      final traj = PathPlannerTrajectory(
          path: main, robotConfig: RobotConfig.fromPrefs(prefs));
      for (int i = 1; i < main.pathPoints.length - 1; i += 3) {
        final expected = traj.states[i].pose.rotation;
        final actual = PathPlannerTrajectory.holonomicRotationAt(
            main, main.pathPoints[i].waypointPos);
        expect((actual - expected).degrees.abs(), lessThan(0.5),
            reason: 'at path point $i');
      }
    });

    test('a rotation target on the first point gives a number, not NaN', () async {
      SharedPreferences.setMockInitialValues({});
      final prefs = await SharedPreferences.getInstance();
      final main = _mainPath(fs);
      main.rotationTargets = [RotationTarget(0, Rotation2d.fromDegrees(-60))];
      main.generatePathPoints();
      final traj = PathPlannerTrajectory(
          path: main, robotConfig: RobotConfig.fromPrefs(prefs));
      expect(traj.states.first.pose.rotation.degrees, closeTo(-60, 1e-6));
      expect(traj.getTotalTimeSeconds().isFinite, isTrue);
    });

    test('follows a point towards zone', () {
      final main = _mainPath(fs);
      main.pointTowardsZones = [
        PointTowardsZone(
            fieldPosition: const Translation2d(0.0, 4.0),
            minWaypointRelativePos: 0.2,
            maxWaypointRelativePos: 1.8),
      ];
      main.generatePathPoints();
      final r = PathPlannerTrajectory.holonomicRotationAt(main, 1.0);
      expect(r.degrees.abs(), closeTo(180, 1));
    });
  });

  group('syncDivertStart', () {
    test('puts the start at the region end, facing the way the robot faces', () {
      final main = _mainPath(fs);
      main.goalEndState.rotation = Rotation2d.fromDegrees(90);
      main.generatePathPoints();
      final divert = _divertPath(fs);
      // a 2.6.1 file: a rotation target at the start, plus one of the user's own
      divert.rotationTargets = [
        RotationTarget(0, Rotation2d.fromDegrees(40)),
        RotationTarget(0.5, Rotation2d.fromDegrees(10)),
      ];
      final region = ObstacleRegion(
          startPos: 0.5, endPos: 1.5, action: RegionAction.divert, divertPath: divert);
      main.obstacleRegions = [region];

      expect(PivotRoute.syncDivertStart(main, region), isTrue);
      expect(divert.rotationTargets.map((t) => t.waypointRelativePos), [0.5]);

      final at = main.samplePath(1.5);
      final facing = PathPlannerTrajectory.holonomicRotationAt(main, 1.5);
      expect(divert.waypoints.first.anchor.getDistance(at), lessThan(1e-9));
      // the handle moved with the anchor
      expect(divert.waypoints.first.nextControl!.getDistance(
              at + const Translation2d(0.0, -1.0)),
          lessThan(1e-9));
      expect((divert.idealStartingState.rotation - facing).degrees.abs(),
          lessThan(1e-6));
      // no rotation target at the start: PathPlannerLib turns one there into 0 degrees
      expect(divert.rotationTargets.where((t) => t.waypointRelativePos == 0),
          isEmpty);

      // nothing left to change the second time
      expect(PivotRoute.syncDivertStart(main, region), isFalse);
    });

    test('follows the main path when it changes', () {
      final main = _mainPath(fs);
      final divert = _divertPath(fs);
      final region = ObstacleRegion(
          startPos: 0.2, endPos: 1.0, action: RegionAction.divert, divertPath: divert);
      main.obstacleRegions = [region];
      PivotRoute.syncDivertStarts(main);

      // move the middle waypoint and turn the robot at the end
      main.waypoints[1].move(5.0, 6.0);
      main.goalEndState.rotation = Rotation2d.fromDegrees(180);
      main.generatePathPoints();
      expect(PivotRoute.syncDivertStarts(main), isTrue);
      expect(divert.waypoints.first.anchor.getDistance(const Translation2d(5.0, 6.0)),
          lessThan(1e-9));
      expect(
          (divert.idealStartingState.rotation -
                  PathPlannerTrajectory.holonomicRotationAt(main, 1.0))
              .degrees
              .abs(),
          lessThan(1e-6));
    });
  });

  test('pivot route keeps the diverge path zones ahead of its global limits', () async {
    SharedPreferences.setMockInitialValues({});
    final prefs = await SharedPreferences.getInstance();
    final main = _mainPath(fs);
    main.globalConstraints =
        PathConstraints(maxVelocityMPS: 3.0, maxAccelerationMPSSq: 3.0);
    final divert = _divertPath(fs);
    divert.globalConstraints =
        PathConstraints(maxVelocityMPS: 3.0, maxAccelerationMPSSq: 3.0);
    divert.constraintZones = [
      ConstraintsZone(
          minWaypointRelativePos: 0,
          maxWaypointRelativePos: 1,
          constraints:
              PathConstraints(maxVelocityMPS: 0.4, maxAccelerationMPSSq: 3.0)),
    ];
    final region = ObstacleRegion(
        startPos: 0.2, endPos: 0.5, action: RegionAction.divert, divertPath: divert);
    main.obstacleRegions = [region];
    PivotRoute.syncDivertStarts(main);

    final route = PivotRoute.build(main, region);
    final traj =
        PathPlannerTrajectory(path: route, robotConfig: RobotConfig.fromPrefs(prefs));
    for (final s in traj.states) {
      if (s.pose.translation.y < 3.5) {
        final v = Translation2d(s.fieldSpeeds.vx, s.fieldSpeeds.vy).norm;
        expect(v, lessThanOrEqualTo(0.41));
      }
    }
  });

  group('regions follow waypoint edits', () {
    test('clampRegionRanges keeps regions on the path', () {
      final main = _mainPath(fs);
      main.obstacleRegions = [
        ObstacleRegion(startPos: 2.5, endPos: 3.0),
        ObstacleRegion(startPos: -1, endPos: 1.0),
        ObstacleRegion(startPos: 1.5, endPos: 1.2),
      ];
      main.clampRegionRanges();
      expect(main.obstacleRegions[0].startPos, 2);
      expect(main.obstacleRegions[0].endPos, 2);
      expect(main.obstacleRegions[1].startPos, 0);
      expect(main.obstacleRegions[2].startPos, 1.2);
      expect(main.obstacleRegions[2].endPos, 1.2);
    });

    test('region ranges can be put back without losing the diverge path', () {
      final main = _mainPath(fs);
      final divert = _divertPath(fs);
      main.obstacleRegions = [
        ObstacleRegion(
            startPos: 1.2, endPos: 1.8, action: RegionAction.divert, divertPath: divert)
      ];
      final snapshot = main.snapshotRegionRanges();
      main.insertWaypointAfter(1);
      expect(main.obstacleRegions[0].startPos, isNot(1.2));
      main.restoreRegionRanges(snapshot);
      expect(main.obstacleRegions[0].startPos, 1.2);
      expect(main.obstacleRegions[0].endPos, 1.8);
      expect(identical(main.obstacleRegions[0].divertPath, divert), isTrue);
    });
  });

  test('applyDefaultConstraintsToDiverts only changes diverge paths that use the defaults',
      () {
    final main = _mainPath(fs);
    final usesDefaults = _divertPath(fs);
    final own = _divertPath(fs)
      ..useDefaultConstraints = false
      ..globalConstraints = PathConstraints(maxVelocityMPS: 1.5);
    main.obstacleRegions = [
      ObstacleRegion(
          startPos: 0, endPos: 1, action: RegionAction.divert, divertPath: usesDefaults),
      ObstacleRegion(startPos: 1, endPos: 2, action: RegionAction.divert, divertPath: own),
    ];
    final defaults =
        PathConstraints(maxVelocityMPS: 0.2, maxAccelerationMPSSq: 0.2);

    expect(main.applyDefaultConstraintsToDiverts(defaults), isTrue);
    expect(usesDefaults.globalConstraints.maxVelocityMPS, 0.2);
    expect(usesDefaults.globalConstraints.maxAccelerationMPSSq, 0.2);
    expect(own.globalConstraints.maxVelocityMPS, 1.5);
    // already up to date
    expect(main.applyDefaultConstraintsToDiverts(defaults), isFalse);
  });
}
