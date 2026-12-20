import 'dart:convert';

import 'package:file/memory.dart';
import 'package:flutter/gestures.dart';
import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:pathplanner/path/obstacle_region.dart';
import 'package:pathplanner/path/path_constraints.dart';
import 'package:pathplanner/path/pathplanner_path.dart';
import 'package:pathplanner/path/point_towards_zone.dart';
import 'package:pathplanner/path/waypoint.dart';
import 'package:pathplanner/trajectory/config.dart';
import 'package:pathplanner/trajectory/trajectory.dart';
import 'package:pathplanner/util/path_painter_util.dart';
import 'package:pathplanner/util/prefs.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:pathplanner/widgets/editor/path_painter.dart';
import 'package:pathplanner/widgets/editor/split_path_editor.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:shared_preferences/shared_preferences.dart';
import 'package:undo/undo.dart';

// Review tests for the diverge path editor inside SplitPathEditor.
void main() {
  late MemoryFileSystem fs;
  late PathPlannerPath path;
  late SharedPreferences prefs;
  late ChangeStack undoStack;
  final fieldImage = FieldImage.official(OfficialField.crescendo);

  setUp(() async {
    fs = MemoryFileSystem();
    await fs.directory('/paths').create(recursive: true);
    SharedPreferences.setMockInitialValues({
      PrefsKeys.holonomicMode: true,
      PrefsKeys.treeOnRight: true,
      PrefsKeys.robotWidth: 0.8,
      PrefsKeys.robotLength: 0.8,
      // the user's slow defaults from Settings
      PrefsKeys.defaultMaxVel: 0.2,
      PrefsKeys.defaultMaxAccel: 0.2,
    });
    prefs = await SharedPreferences.getInstance();
    // a main path made the way project_page makes one: with the Settings defaults
    path = PathPlannerPath.defaultPath(
      name: 'main',
      pathDir: '/paths',
      fs: fs,
      constraints: PathConstraints(maxVelocityMPS: 0.2, maxAccelerationMPSSq: 0.2),
    );
    path.waypoints = [
      Waypoint(
          anchor: const Translation2d(2.0, 4.0),
          nextControl: const Translation2d(4.0, 4.0)),
      Waypoint(
          prevControl: const Translation2d(6.0, 4.0),
          anchor: const Translation2d(8.0, 4.0)),
    ];
    path.generatePathPoints();
    undoStack = ChangeStack();
  });

  Future<void> pumpEditor(WidgetTester t) async {
    await t.binding.setSurfaceSize(const Size(1280, 720));
    await t.pumpWidget(MaterialApp(
        home: Scaffold(
            body: SplitPathEditor(
                prefs: prefs,
                path: path,
                fieldImage: fieldImage,
                undoStack: undoStack))));
    await t.pumpAndSettle();
  }

  Future<void> openRegionCard(WidgetTester t) async {
    await t.tap(find.text('Path Regions'));
    await t.pumpAndSettle();
    final f = find.textContaining('Region 1:');
    await t.ensureVisible(f);
    await t.pumpAndSettle();
    await t.tap(f);
    await t.pumpAndSettle();
  }

  Future<void> tapButton(WidgetTester t, String text) async {
    final f = find.text(text);
    await t.ensureVisible(f);
    await t.pumpAndSettle();
    await t.tap(f);
    await t.pumpAndSettle();
  }

  Offset onField(Translation2d p) =>
      PathPainterUtil.pointToPixelOffset(p, PathPainter.scale, fieldImage) +
      const Offset(48, 48) +
      const Offset(0.0, 23.0);

  Future<void> doubleTapField(WidgetTester t, Translation2d p) async {
    await t.tapAt(onField(p));
    await t.pump(kDoubleTapMinTime);
    await t.tapAt(onField(p));
    await t.pumpAndSettle(const Duration(milliseconds: 500));
  }

  testWidgets(
      'a new diverge path gets the Settings default constraints (0.2), not 3.0',
      (t) async {
    path.obstacleRegions = [
      ObstacleRegion(startPos: 0.2, endPos: 0.6, action: RegionAction.divert)
    ];
    await pumpEditor(t);
    await openRegionCard(t);
    await tapButton(t, 'Draw diverge path');

    final divert = path.obstacleRegions[0].divertPath!;
    // the tree shows "Use Default Constraints" ticked for it
    expect(divert.useDefaultConstraints, isTrue);

    // what the robot reads: Region.java -> hotReload -> globalConstraints
    final json = jsonDecode(jsonEncode(path.toJson()));
    final saved = json['obstacleRegions'][0]['divertPath']['globalConstraints'];
    expect(saved['maxVelocity'], 0.2,
        reason: 'diverge path saved with ${saved['maxVelocity']} m/s although '
            'the defaults are 0.2 and it says "use default constraints"');
    expect(saved['maxAcceleration'], 0.2);
  });

  testWidgets(
      'divert start rotation follows a point-towards zone the main path is in',
      (t) async {
    // robot faces a target behind it for the middle of the path (about 180 deg)
    path.pointTowardsZones = [
      PointTowardsZone(
          fieldPosition: const Translation2d(0.0, 4.0),
          minWaypointRelativePos: 0.1,
          maxWaypointRelativePos: 0.9),
    ];
    path.idealStartingState.rotation = const Rotation2d();
    path.goalEndState.rotation = const Rotation2d();
    path.obstacleRegions = [
      ObstacleRegion(startPos: 0.2, endPos: 0.5, action: RegionAction.divert)
    ];
    path.generatePathPoints();

    // where the editor's own simulation says the robot faces at pos 0.5
    final traj = PathPlannerTrajectory(
        path: path, robotConfig: RobotConfig.fromPrefs(prefs));
    final at = path.samplePath(0.5);
    var best = traj.states.first;
    for (final s in traj.states) {
      if (s.pose.translation.getDistance(at) <
          best.pose.translation.getDistance(at)) {
        best = s;
      }
    }
    final facing = best.pose.rotation.degrees;
    expect(facing.abs(), greaterThan(150)); // sanity: it faces backwards there

    await pumpEditor(t);
    await openRegionCard(t);
    await tapButton(t, 'Draw diverge path');

    final start = path.obstacleRegions[0].divertPath!.idealStartingState.rotation;
    final diff = (start - Rotation2d.fromDegrees(facing)).degrees.abs();
    expect(diff, lessThan(15),
        reason: 'divert starts at ${start.degrees.toStringAsFixed(1)} deg but the '
            'robot faces ${facing.toStringAsFixed(1)} deg there');
  });

  testWidgets(
      'undo after leaving the divert editor edits the divert path, not the main path',
      (t) async {
    path.obstacleRegions = [
      ObstacleRegion(startPos: 0.2, endPos: 0.6, action: RegionAction.divert)
    ];
    await pumpEditor(t);
    await openRegionCard(t);
    await tapButton(t, 'Draw diverge path');
    final divert = path.obstacleRegions[0].divertPath!;
    final divertCountBefore = divert.waypoints.length;

    // add a waypoint to the diverge path
    await doubleTapField(t, const Translation2d(5.0, 2.0));
    expect(divert.waypoints.length, divertCountBefore + 1);

    // back to the main path
    await tapButton(t, 'Back to main path');
    final mainBefore = [for (final w in path.waypoints) w.anchor];

    undoStack.undo();
    await t.pumpAndSettle();

    expect([for (final w in path.waypoints) w.anchor], mainBefore,
        reason: 'ctrl+z replaced the MAIN path waypoints with the divert path ones');
    expect(divert.waypoints.length, divertCountBefore);
  });

  testWidgets(
      'undoing a region edit while the divert editor is open does not crash or orphan the editor',
      (t) async {
    path.obstacleRegions = [ObstacleRegion(startPos: 0.2, endPos: 0.6)];
    await pumpEditor(t);
    await openRegionCard(t);
    await tapButton(t, 'Divert'); // undo entry #1 (region tree)
    await tapButton(t, 'Draw diverge path');
    expect(find.text('Back to main path'), findsOneWidget);

    undoStack.undo(); // undo "Divert" while the region tree is not on screen
    await t.pumpAndSettle();

    // the region is no longer a divert region and has no diverge path ...
    expect(path.obstacleRegions[0].divertPath, isNull);
    // ... so the editor should not still be editing a diverge path nobody owns
    expect(find.text('Back to main path'), findsNothing,
        reason: 'still editing an orphaned diverge path: edits are never saved');
  });
}
