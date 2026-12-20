import 'dart:convert';
import 'dart:io';

import 'package:file/memory.dart';
import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:path/path.dart';
import 'package:pathplanner/pages/project/project_page.dart';
import 'package:pathplanner/path/obstacle_region.dart';
import 'package:pathplanner/path/path_constraints.dart';
import 'package:pathplanner/path/pathplanner_path.dart';
import 'package:pathplanner/path/waypoint.dart';
import 'package:pathplanner/util/prefs.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:shared_preferences/shared_preferences.dart';
import 'package:undo/undo.dart';

// Diverge paths are saved inside their main path's file, and the robot only reads the numbers
// saved there. The project page must keep them right.
void main() {
  TestWidgetsFlutterBinding.ensureInitialized();

  late SharedPreferences prefs;
  late MemoryFileSystem fs;
  final String deployPath = Platform.isWindows ? 'C:\\deploy' : '/deploy';
  late String pathsDir;

  setUp(() async {
    SharedPreferences.setMockInitialValues({
      PrefsKeys.projectLeftWeight: 0.5,
      PrefsKeys.defaultMaxVel: 0.2,
      PrefsKeys.defaultMaxAccel: 0.2,
    });
    prefs = await SharedPreferences.getInstance();
    fs = MemoryFileSystem(
        style: Platform.isWindows
            ? FileSystemStyle.windows
            : FileSystemStyle.posix);
    pathsDir = join(deployPath, 'paths');
    await fs.directory(pathsDir).create(recursive: true);
    await fs.directory(join(deployPath, 'autos')).create(recursive: true);

    // a path saved by 2.6.1: its diverge path says "use default constraints" but was saved
    // at 3 m/s, and its start is not where the region ends
    final main = PathPlannerPath.defaultPath(
      pathDir: pathsDir,
      fs: fs,
      name: 'main',
      constraints: PathConstraints(maxVelocityMPS: 0.2, maxAccelerationMPSSq: 0.2),
    );
    main.waypoints = [
      Waypoint(
          anchor: const Translation2d(2.0, 4.0),
          nextControl: const Translation2d(4.0, 4.0)),
      Waypoint(
          prevControl: const Translation2d(6.0, 4.0),
          anchor: const Translation2d(8.0, 4.0)),
    ];
    final divert =
        PathPlannerPath.defaultPath(pathDir: pathsDir, fs: fs, name: 'd')
          ..isNested = true;
    main.obstacleRegions = [
      ObstacleRegion(
          startPos: 0.2, endPos: 0.5, action: RegionAction.divert, divertPath: divert)
    ];
    main.generateAndSavePath();
  });

  Widget page() => MaterialApp(
        home: Scaffold(
          body: ProjectPage(
            prefs: prefs,
            fieldImage: FieldImage.defaultField,
            pathplannerDirectory: fs.directory(deployPath),
            choreoDirectory: fs.directory(join(deployPath, 'choreo')),
            fs: fs,
            undoStack: ChangeStack(),
            shortcuts: false,
          ),
        ),
      );

  Map<String, dynamic> savedDivert() {
    final json =
        jsonDecode(fs.file(join(pathsDir, 'main.path')).readAsStringSync());
    return json['obstacleRegions'][0]['divertPath'];
  }

  testWidgets('loading a project gives old diverge paths their main path\'s saved numbers',
      (t) async {
    expect(savedDivert()['globalConstraints']['maxVelocity'], 3);

    await t.binding.setSurfaceSize(const Size(1280, 720));
    await t.pumpWidget(page());
    await t.pumpAndSettle();

    final saved = savedDivert();
    expect(saved['globalConstraints']['maxVelocity'], 0.2);
    expect(saved['globalConstraints']['maxAcceleration'], 0.2);
    // and it starts where the region ends (halfway along the straight path)
    final start = Translation2d.fromJson(saved['waypoints'][0]['anchor']);
    expect(start.getDistance(const Translation2d(5.0, 4.0)), lessThan(1e-6));
  });

  testWidgets('changing the default constraints updates diverge paths that use them',
      (t) async {
    await t.binding.setSurfaceSize(const Size(1280, 720));
    await t.pumpWidget(page());
    await t.pumpAndSettle();

    await prefs.setDouble(PrefsKeys.defaultMaxVel, 1.1);
    await prefs.setDouble(PrefsKeys.defaultMaxAccel, 0.7);
    ProjectPage.settingsUpdated = true;
    await t.pumpWidget(page());
    await t.pumpAndSettle();

    expect(ProjectPage.settingsUpdated, isFalse);
    final saved = savedDivert();
    expect(saved['globalConstraints']['maxVelocity'], 1.1);
    expect(saved['globalConstraints']['maxAcceleration'], 0.7);
    expect(find.textContaining('to the new default constraints'), findsOneWidget);
  });

  testWidgets('opening a project does not use this computer\'s Settings defaults',
      (t) async {
    // this laptop's defaults are 0.2 (setUp), but the main path was saved at 1.5 by another one
    final file = fs.file(join(pathsDir, 'main.path'));
    final json = jsonDecode(file.readAsStringSync());
    final fast = PathConstraints(maxVelocityMPS: 1.5, maxAccelerationMPSSq: 1.5);
    json['globalConstraints'] = fast.toJson();
    json['obstacleRegions'][0]['divertPath']['globalConstraints'] = fast.toJson();
    file.writeAsStringSync(jsonEncode(json));

    await t.binding.setSurfaceSize(const Size(1280, 720));
    await t.pumpWidget(page());
    await t.pumpAndSettle();

    final after = jsonDecode(file.readAsStringSync());
    expect(after['globalConstraints']['maxVelocity'], 1.5);
    expect(savedDivert()['globalConstraints']['maxVelocity'], 1.5);
  });
}
