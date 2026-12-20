import 'dart:convert';
import 'dart:ui' as ui;

import 'package:file/memory.dart';
import 'package:flutter/gestures.dart';
import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:pathplanner/path/obstacle_region.dart';
import 'package:pathplanner/path/path_constraints.dart';
import 'package:pathplanner/path/pathplanner_path.dart';
import 'package:pathplanner/path/waypoint.dart';
import 'package:pathplanner/services/pplib_telemetry.dart';
import 'package:pathplanner/trajectory/trajectory.dart';
import 'package:pathplanner/util/path_painter_util.dart';
import 'package:pathplanner/util/prefs.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:pathplanner/widgets/editor/path_painter.dart';
import 'package:pathplanner/widgets/editor/split_path_editor.dart';
import 'package:pathplanner/widgets/editor/tree_widgets/obstacle_regions_tree.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:shared_preferences/shared_preferences.dart';
import 'package:undo/undo.dart';

// Remembers which paths were hot reloaded
class _FakeTelemetry implements PPLibTelemetry {
  final List<String> reloaded = [];

  @override
  void hotReloadPath(PathPlannerPath path) => reloaded.add(path.name);

  @override
  dynamic noSuchMethod(Invocation invocation) => null;
}

// Remembers the circles painted on it
class _CircleCanvas implements Canvas {
  final List<(Offset, double, Color)> circles = [];

  @override
  void drawCircle(Offset c, double radius, Paint paint) =>
      circles.add((c, radius, paint.color));

  @override
  int getSaveCount() => 1;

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
      PrefsKeys.defaultMaxVel: 0.2,
      PrefsKeys.defaultMaxAccel: 0.2,
    });
    prefs = await SharedPreferences.getInstance();
    path = PathPlannerPath.defaultPath(
      name: 'main',
      pathDir: '/paths',
      fs: fs,
      constraints: PathConstraints(maxVelocityMPS: 0.2, maxAccelerationMPSSq: 0.2),
    );
    path.waypoints = [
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
    path.generatePathPoints();
    undoStack = ChangeStack();
  });

  Future<_FakeTelemetry> pumpEditor(WidgetTester t) async {
    final telemetry = _FakeTelemetry();
    await t.binding.setSurfaceSize(const Size(1280, 720));
    await t.pumpWidget(MaterialApp(
        home: Scaffold(
            body: SplitPathEditor(
                prefs: prefs,
                path: path,
                fieldImage: fieldImage,
                undoStack: undoStack,
                telemetry: telemetry,
                hotReload: true))));
    await t.pumpAndSettle();
    return telemetry;
  }

  Future<void> tapButton(WidgetTester t, Finder f) async {
    await t.ensureVisible(f);
    await t.pumpAndSettle();
    await t.tap(f);
    await t.pumpAndSettle();
  }

  Future<void> drawDivert(WidgetTester t) async {
    await tapButton(t, find.text('Path Regions'));
    await tapButton(t, find.textContaining('Region 1:'));
    await tapButton(t, find.text('Draw diverge path'));
  }

  Offset onField(Translation2d p) =>
      PathPainterUtil.pointToPixelOffset(p, PathPainter.scale, fieldImage) +
      const Offset(48, 48) +
      const Offset(0.0, 23.0);

  Map<String, dynamic> savedDivert() {
    final json = jsonDecode(fs.file('/paths/main.path').readAsStringSync());
    return json['obstacleRegions'][0]['divertPath'];
  }

  void expectDivertStartSynced(ObstacleRegion region) {
    final divert = region.divertPath!;
    final at = path.samplePath(region.endPos);
    final facing = PathPlannerTrajectory.holonomicRotationAt(path, region.endPos);
    expect(divert.waypoints.first.anchor.getDistance(at), lessThan(1e-6));
    expect((divert.idealStartingState.rotation - facing).degrees.abs(),
        lessThan(1e-3));

    // and that is what is in the file the robot reads
    final saved = savedDivert();
    final savedStart = Translation2d.fromJson(saved['waypoints'][0]['anchor']);
    expect(savedStart.getDistance(at), lessThan(1e-6));
    final savedRotation = (saved['idealStartingState']['rotation'] as num);
    expect((Rotation2d.fromDegrees(savedRotation) - facing).degrees.abs(),
        lessThan(1e-3));
  }

  testWidgets(
      'deleting a main waypoint moves the region and the diverge start, undo puts both back',
      (t) async {
    path.waypointsExpanded = true;
    path.obstacleRegions = [
      ObstacleRegion(startPos: 1.2, endPos: 1.8, action: RegionAction.divert)
    ];
    await pumpEditor(t);
    await drawDivert(t);
    await tapButton(t, find.text('Back to main path'));
    final region = path.obstacleRegions[0];
    final divert = region.divertPath!;
    final startBefore = divert.waypoints.first.anchor;
    expectDivertStartSynced(region);

    // delete the middle waypoint: the path is straight now and the region moves to 0.6..0.9
    await tapButton(t, find.byTooltip('Delete Waypoint').at(1));
    expect(path.waypoints.length, 2);
    expect(region.startPos, closeTo(0.6, 1e-9));
    expect(region.endPos, closeTo(0.9, 1e-9));
    expect(identical(path.obstacleRegions[0], region), isTrue);
    expect(identical(region.divertPath, divert), isTrue);
    expectDivertStartSynced(region);
    expect(divert.waypoints.first.anchor.getDistance(startBefore),
        greaterThan(0.1));

    undoStack.undo();
    await t.pumpAndSettle();
    expect(path.waypoints.length, 3);
    expect(region.startPos, 1.2);
    expect(region.endPos, 1.8);
    expect(identical(region.divertPath, divert), isTrue);
    expectDivertStartSynced(region);
  });

  testWidgets('inserting a main waypoint keeps the region and diverge start in place',
      (t) async {
    path.waypointsExpanded = true;
    path.obstacleRegions = [
      ObstacleRegion(startPos: 1.2, endPos: 1.8, action: RegionAction.divert)
    ];
    await pumpEditor(t);
    await drawDivert(t);
    await tapButton(t, find.text('Back to main path'));
    final region = path.obstacleRegions[0];

    await tapButton(t, find.text('Start Point'));
    await tapButton(t, find.byTooltip('Create New Waypoint After').first);
    expect(path.waypoints.length, 4);
    expect(region.startPos, closeTo(2.2, 1e-9));
    expect(region.endPos, closeTo(2.8, 1e-9));
    expectDivertStartSynced(region);

    undoStack.undo();
    await t.pumpAndSettle();
    expect(path.waypoints.length, 3);
    expect(region.startPos, 1.2);
    expect(region.endPos, 1.8);
  });

  testWidgets('hot reload sends the main path while a diverge path is edited',
      (t) async {
    path.obstacleRegions = [
      ObstacleRegion(startPos: 0.2, endPos: 0.6, action: RegionAction.divert)
    ];
    final telemetry = await pumpEditor(t);
    await drawDivert(t);

    // add a waypoint to the diverge path
    const p = Translation2d(5.0, 1.0);
    await t.tapAt(onField(p));
    await t.pump(kDoubleTapMinTime);
    await t.tapAt(onField(p));
    await t.pumpAndSettle(const Duration(milliseconds: 500));
    expect(path.obstacleRegions[0].divertPath!.waypoints.length, 3);

    expect(telemetry.reloaded, isNotEmpty);
    expect(telemetry.reloaded.toSet(), {'main'},
        reason: 'the robot only knows the main path; the diverge path is inside it');
  });

  testWidgets('the diverge start rotation cannot be dragged', (t) async {
    path.waypoints = [
      Waypoint(
          anchor: const Translation2d(2.0, 4.0),
          nextControl: const Translation2d(4.0, 4.0)),
      Waypoint(
          prevControl: const Translation2d(6.0, 4.0),
          anchor: const Translation2d(8.0, 4.0)),
    ];
    path.generatePathPoints();
    path.obstacleRegions = [
      ObstacleRegion(startPos: 0.2, endPos: 0.5, action: RegionAction.divert)
    ];
    await pumpEditor(t);
    await drawDivert(t);
    final divert = path.obstacleRegions[0].divertPath!;
    final before = divert.idealStartingState.rotation;
    expect(undoStack.canUndo, isFalse);

    // the rotation dot sits half a robot length in front of the start
    final start = divert.waypoints.first.anchor;
    final dot = start +
        Translation2d(0.4 * before.cosine, 0.4 * before.sine);
    final g = await t.startGesture(onField(dot), kind: PointerDeviceKind.mouse);
    await t.pump();
    for (int i = 0; i < 40; i++) {
      await g.moveBy(const Offset(0, -2));
      await t.pump();
    }
    await g.up();
    await t.pumpAndSettle();

    expect((divert.idealStartingState.rotation - before).degrees.abs(),
        lessThan(1e-6));
    expect(undoStack.canUndo, isFalse,
        reason: 'the locked start rotation was grabbed and dragged');
  });

  testWidgets('undoing a region delete brings back the same region and its diverge path',
      (t) async {
    final divert =
        PathPlannerPath.defaultPath(name: 'd', pathDir: '/paths', fs: fs)
          ..isNested = true;
    final region = ObstacleRegion(
        startPos: 0.2, endPos: 0.8, action: RegionAction.divert, divertPath: divert);
    path.obstacleRegions = [region];
    await t.pumpWidget(MaterialApp(
        home: Scaffold(
            body: SingleChildScrollView(
                child: ObstacleRegionsTree(path: path, undoStack: undoStack)))));
    await tapButton(t, find.text('Path Regions'));
    await tapButton(t, find.textContaining('Region 1:'));
    await tapButton(t, find.text('Delete region'));
    expect(path.obstacleRegions, isEmpty);

    undoStack.undo();
    await t.pumpAndSettle();
    expect(path.obstacleRegions.length, 1);
    expect(identical(path.obstacleRegions[0], region), isTrue);
    expect(identical(region.divertPath, divert), isTrue);

    undoStack.redo();
    await t.pumpAndSettle();
    expect(path.obstacleRegions, isEmpty);
  });

  test('the "robot waits here" marker is drawn at the region end', () {
    path.obstacleRegions = [
      ObstacleRegion(startPos: 0.3, endPos: 1.6, blockTimeoutSec: 2.0)
    ];
    final region = path.obstacleRegions[0];
    final painter = PathPainter(
      colorScheme: const ColorScheme.dark(),
      paths: [path],
      fieldImage: fieldImage,
      continueRegion: region,
      prefs: prefs,
    );
    final canvas = _CircleCanvas();
    painter.paint(canvas,
        ui.Size(fieldImage.defaultSize.width, fieldImage.defaultSize.height));

    final end = PathPainterUtil.pointToPixelOffset(
        path.samplePath(region.endPos), PathPainter.scale, fieldImage);
    final start = PathPainterUtil.pointToPixelOffset(
        path.samplePath(region.startPos), PathPainter.scale, fieldImage);
    final waitMarkers =
        canvas.circles
        .where((c) => c.$2 == 8 && c.$3.toARGB32() == Colors.yellow.toARGB32())
        .toList();
    expect(waitMarkers, isNotEmpty);
    for (final m in waitMarkers) {
      expect((m.$1 - end).distance, lessThan(0.01));
      expect((m.$1 - start).distance, greaterThan(1));
    }
  });
}
