import 'dart:convert';

import 'package:file/memory.dart';
import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:pathplanner/path/obstacle_region.dart';
import 'package:pathplanner/path/path_constraints.dart';
import 'package:pathplanner/path/pathplanner_path.dart';
import 'package:pathplanner/path/rotation_target.dart';
import 'package:pathplanner/path/waypoint.dart';
import 'package:pathplanner/services/pplib_telemetry.dart';
import 'package:pathplanner/util/prefs.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:pathplanner/widgets/editor/split_path_editor.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:shared_preferences/shared_preferences.dart';
import 'package:undo/undo.dart';

class _FakeTelemetry implements PPLibTelemetry {
  @override
  void hotReloadPath(PathPlannerPath path) {}
  @override
  dynamic noSuchMethod(Invocation invocation) => null;
}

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
    });
    prefs = await SharedPreferences.getInstance();
    path = PathPlannerPath.defaultPath(
        name: 'main', pathDir: '/paths', fs: fs, constraints: PathConstraints());
    // 2 waypoints, like a brand new diverge path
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

  Future<void> tapButton(WidgetTester t, Finder f) async {
    await t.ensureVisible(f);
    await t.pumpAndSettle();
    await t.tap(f);
    await t.pumpAndSettle();
  }

  testWidgets(
      'undoing a main-path tree edit while the diverge editor is open changes the diverge path',
      (t) async {
    path.waypointsExpanded = true;
    path.obstacleRegions = [
      ObstacleRegion(startPos: 0.2, endPos: 0.5, action: RegionAction.divert)
    ];
    await t.binding.setSurfaceSize(const Size(1280, 720));
    await t.pumpWidget(MaterialApp(
        home: Scaffold(
            body: SplitPathEditor(
                prefs: prefs,
                path: path,
                fieldImage: fieldImage,
                undoStack: undoStack,
                telemetry: _FakeTelemetry(),
                hotReload: true))));
    await t.pumpAndSettle();

    // create the diverge path and give it a rotation target of its own
    await tapButton(t, find.text('Path Regions'));
    await tapButton(t, find.textContaining('Region 1:'));
    await tapButton(t, find.text('Draw diverge path'));
    final divert = path.obstacleRegions[0].divertPath!;
    divert.rotationTargets.add(RotationTarget(0.5, Rotation2d.fromDegrees(45)));
    divert.generatePathPoints();
    await tapButton(t, find.text('Back to main path'));

    // on the MAIN path: add a rotation target at the start waypoint from the waypoints tree
    await tapButton(t, find.text('Start Point'));
    await tapButton(t, find.byTooltip('Add Rotation Target at Waypoint').first);
    expect(path.rotationTargets.length, 1);

    // go back into the diverge editor and press undo
    final edit = find.text('Edit diverge path');
    for (final opener in [
      find.textContaining('Region 1:'),
      find.text('Path Regions'),
      find.textContaining('Region 1:'),
    ]) {
      if (edit.evaluate().isNotEmpty) break;
      if (opener.evaluate().isNotEmpty) await tapButton(t, opener);
    }
    await tapButton(t, find.text('Edit diverge path'));
    expect(divert.waypoints.length, path.waypoints.length,
        reason: 'same waypoint count, so the WaypointsTree state is reused');
    expect(divert.rotationTargets.map((r) => r.waypointRelativePos).toSet(),
        {0.5});
    undoStack.undo();
    await t.pumpAndSettle();

    final saved = jsonDecode(fs.file('/paths/main.path').readAsStringSync());
    final savedDivertTargets =
        saved['obstacleRegions'][0]['divertPath']['rotationTargets'] as List;
    // ignore: avoid_print
    print('main targets after undo: ${path.rotationTargets.length}; '
        'divert targets: ${divert.rotationTargets.map((r) => r.waypointRelativePos).toList()}');
    expect(path.rotationTargets, isEmpty, reason: 'undo should remove the main target');
    expect(
        savedDivertTargets.any((t) => t['waypointRelativePos'] == 0.5), isTrue,
        reason: 'the diverge path lost its own rotation target');
  });
}
