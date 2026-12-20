import 'package:file/memory.dart';
import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:pathplanner/path/obstacle_region.dart';
import 'package:pathplanner/path/path_constraints.dart';
import 'package:pathplanner/path/pathplanner_path.dart';
import 'package:pathplanner/path/pivot_route.dart';
import 'package:pathplanner/path/waypoint.dart';
import 'package:pathplanner/trajectory/config.dart';
import 'package:pathplanner/trajectory/trajectory.dart';
import 'package:pathplanner/util/prefs.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:pathplanner/widgets/editor/split_path_editor.dart';
import 'package:pathplanner/widgets/editor/tree_widgets/obstacle_regions_tree.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:shared_preferences/shared_preferences.dart';
import 'package:undo/undo.dart';

PathPlannerPath threeWaypointPath(MemoryFileSystem fs) {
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

void main() {
  late MemoryFileSystem fs;
  setUp(() async {
    fs = MemoryFileSystem();
    await fs.directory('/paths').create(recursive: true);
  });

  test('pivot route preview drives the diverge part with the DIVERGE path constraints',
      () async {
    SharedPreferences.setMockInitialValues({});
    final prefs = await SharedPreferences.getInstance();
    final main = threeWaypointPath(fs);
    main.globalConstraints =
        PathConstraints(maxVelocityMPS: 0.5, maxAccelerationMPSSq: 3.0);
    main.useDefaultConstraints = false;

    // a long, fast diverge path (what the robot will drive at 3 m/s)
    final divert = PathPlannerPath.defaultPath(
        name: 'd', pathDir: '/paths', fs: fs,
        constraints: PathConstraints(maxVelocityMPS: 3.0, maxAccelerationMPSSq: 3.0));
    divert.waypoints = [
      Waypoint(
          anchor: const Translation2d(5.0, 4.0),
          nextControl: const Translation2d(5.0, 3.0)),
      Waypoint(
          prevControl: const Translation2d(5.0, 1.5),
          anchor: const Translation2d(5.0, 0.5)),
    ];
    divert.useDefaultConstraints = false;
    divert.isNested = true;
    final region =
        ObstacleRegion(startPos: 0.5, endPos: 1.0, action: RegionAction.divert, divertPath: divert);

    final route = PivotRoute.build(main, region);
    final traj = PathPlannerTrajectory(
        path: route, robotConfig: RobotConfig.fromPrefs(prefs));
    num fastest = 0;
    for (final s in traj.states) {
      if (s.pose.translation.y < 3.0) {
        final v = Translation2d(s.fieldSpeeds.vx, s.fieldSpeeds.vy).norm;
        fastest = v > fastest ? v : fastest;
      }
    }
    expect(fastest, greaterThan(1.0),
        reason: 'preview of the diverge leg tops out at $fastest m/s (main path limit), '
            'robot drives it with the diverge path limit of 3 m/s');
  });

  test('pivot route preview starts the diverge leg where the robot will start it',
      () {
    final main = threeWaypointPath(fs);
    final divert = PathPlannerPath.defaultPath(name: 'd', pathDir: '/paths', fs: fs);
    divert.isNested = true;
    // diverge start was synced at endPos 1.0 (5,4); afterwards the region was
    // shortened to endPos 0.5 without reopening the diverge editor
    divert.waypoints = [
      Waypoint(
          anchor: const Translation2d(5.0, 4.0),
          nextControl: const Translation2d(5.0, 3.0)),
      Waypoint(
          prevControl: const Translation2d(5.0, 1.5),
          anchor: const Translation2d(5.0, 0.5)),
    ];
    final region = ObstacleRegion(
        startPos: 0.2, endPos: 0.5, action: RegionAction.divert, divertPath: divert);

    final route = PivotRoute.build(main, region);
    final savedStart = Translation2d.fromJson(
        region.toJson()['divertPath']['waypoints'][0]['anchor']);
    final previewStart = route.waypoints[1].anchor;
    expect(previewStart.getDistance(savedStart), lessThan(0.05),
        reason: 'preview glues the diverge leg at $previewStart, but the file '
            '(what PathfindThenFollowPath drives to) starts it at $savedStart');
  });

  test('inserting a waypoint keeps regions on the same stretch of path', () {
    final main = threeWaypointPath(fs);
    main.obstacleRegions = [ObstacleRegion(startPos: 1.2, endPos: 1.8)];
    main.insertWaypointAfter(0); // new waypoint in the first segment
    // second segment is now segment 2
    expect(main.obstacleRegions[0].startPos, closeTo(2.2, 1e-9));
    expect(main.obstacleRegions[0].endPos, closeTo(2.8, 1e-9));
  });

  testWidgets('deleting a waypoint keeps regions on the path', (t) async {
    SharedPreferences.setMockInitialValues({
      PrefsKeys.holonomicMode: true,
      PrefsKeys.treeOnRight: true,
    });
    final prefs = await SharedPreferences.getInstance();
    final main = threeWaypointPath(fs);
    main.waypointsExpanded = true;
    main.obstacleRegions = [ObstacleRegion(startPos: 1.2, endPos: 1.8)];
    await t.binding.setSurfaceSize(const Size(1280, 720));
    await t.pumpWidget(MaterialApp(
        home: Scaffold(
            body: SplitPathEditor(
                prefs: prefs,
                path: main,
                fieldImage: FieldImage.official(OfficialField.crescendo),
                undoStack: ChangeStack()))));
    await t.pumpAndSettle();
    await t.tap(find.byTooltip('Delete Waypoint').at(0));
    await t.pumpAndSettle();
    expect(main.waypoints.length, 2);
    expect(main.obstacleRegions[0].endPos,
        lessThanOrEqualTo(main.waypoints.length - 1),
        reason: 'region still 1.2..1.8 on a path that ends at 1.0: the robot never '
            'reaches its end (pos >= endPos) so it never reacts');
  });

  testWidgets('undo then redo of a region edit keeps the drawn diverge path',
      (t) async {
    final main = threeWaypointPath(fs);
    main.obstacleRegions = [
      ObstacleRegion(startPos: 0.2, endPos: 0.8, action: RegionAction.divert)
    ];
    final undoStack = ChangeStack();
    await t.pumpWidget(MaterialApp(
        home: Scaffold(
            body: SingleChildScrollView(
                child: ObstacleRegionsTree(path: main, undoStack: undoStack)))));
    await t.tap(find.text('Path Regions'));
    await t.pumpAndSettle();
    await t.tap(find.textContaining('Region 1:'));
    await t.pumpAndSettle();

    // change which team counts (an undoable edit)
    await t.tap(find.text('any'));
    await t.pumpAndSettle();
    await t.tap(find.text('opponent').last);
    await t.pumpAndSettle();
    expect(main.obstacleRegions[0].obstacleTeam, ObstacleTeam.opponent);

    // then the user draws the diverge path (SplitPathEditor._openDivertEditor
    // creates it with no undo entry)
    main.obstacleRegions[0].divertPath =
        PathPlannerPath.defaultPath(name: 'd', pathDir: '/paths', fs: fs)
          ..isNested = true;

    undoStack.undo();
    await t.pumpAndSettle();
    undoStack.redo();
    await t.pumpAndSettle();
    expect(main.obstacleRegions[0].obstacleTeam, ObstacleTeam.opponent);
    expect(main.obstacleRegions[0].divertPath, isNotNull,
        reason: 'undo+redo of the team change threw away the diverge path');
  });
}
