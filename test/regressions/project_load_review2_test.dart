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

void main() {
  TestWidgetsFlutterBinding.ensureInitialized();

  testWidgets(
      'opening a teammate\'s project on a laptop with different Settings defaults silently changes the divert speed',
      (t) async {
    // laptop B: Settings never touched (default 3 m/s)
    SharedPreferences.setMockInitialValues({PrefsKeys.projectLeftWeight: 0.5});
    final prefs = await SharedPreferences.getInstance();
    final fs = MemoryFileSystem(
        style: Platform.isWindows ? FileSystemStyle.windows : FileSystemStyle.posix);
    final deployPath = Platform.isWindows ? 'C:\\deploy' : '/deploy';
    final pathsDir = join(deployPath, 'paths');
    await fs.directory(pathsDir).create(recursive: true);
    await fs.directory(join(deployPath, 'autos')).create(recursive: true);

    // committed from laptop A whose defaults were 0.2 m/s: main AND divert use defaults
    final slow = PathConstraints(maxVelocityMPS: 0.2, maxAccelerationMPSSq: 0.2);
    final main = PathPlannerPath.defaultPath(
        pathDir: pathsDir, fs: fs, name: 'main', constraints: slow.clone());
    main.waypoints = [
      Waypoint(
          anchor: const Translation2d(2.0, 4.0),
          nextControl: const Translation2d(4.0, 4.0)),
      Waypoint(
          prevControl: const Translation2d(6.0, 4.0),
          anchor: const Translation2d(8.0, 4.0)),
    ];
    final divert = PathPlannerPath.defaultPath(
        pathDir: pathsDir, fs: fs, name: 'd', constraints: slow.clone())
      ..isNested = true;
    main.obstacleRegions = [
      ObstacleRegion(
          startPos: 0.2, endPos: 0.5, action: RegionAction.divert, divertPath: divert)
    ];
    main.generatePathPoints();
    main.generateAndSavePath();

    await t.binding.setSurfaceSize(const Size(1280, 720));
    await t.pumpWidget(MaterialApp(
        home: Scaffold(
            body: ProjectPage(
      prefs: prefs,
      fieldImage: FieldImage.defaultField,
      pathplannerDirectory: fs.directory(deployPath),
      choreoDirectory: fs.directory(join(deployPath, 'choreo')),
      fs: fs,
      undoStack: ChangeStack(),
      shortcuts: false,
    ))));
    await t.pumpAndSettle();

    final json = jsonDecode(fs.file(join(pathsDir, 'main.path')).readAsStringSync());
    final mainVel = json['globalConstraints']['maxVelocity'];
    final divertVel =
        json['obstacleRegions'][0]['divertPath']['globalConstraints']['maxVelocity'];
    // ignore: avoid_print
    print('after just opening the project: main maxVelocity=$mainVel, divert maxVelocity=$divertVel');
    expect(divertVel, mainVel,
        reason: 'main path (also on defaults) is left alone on load, the divert is rewritten');
  });
}
