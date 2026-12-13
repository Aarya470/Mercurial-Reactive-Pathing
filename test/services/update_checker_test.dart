import 'dart:convert';

import 'package:file/memory.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:pathplanner/services/update_checker.dart';

void main() {
  test('a project still on the 1.x robot library needs an update', () async {
    final fs = MemoryFileSystem();
    final project = fs.directory('/robot')..createSync();
    fs.directory('/robot/vendordeps').createSync();
    fs
        .file('/robot/vendordeps/PathplannerLib-BackupPaths.json')
        .writeAsStringSync('{"version": "1.4.0"}');

    expect(await UpdateChecker().checkRobotLibrary(projectDir: project, fs: fs),
        RobotLibraryUpdate.oldLibrary);
  });

  test('a project without the robot library has nothing to update', () async {
    final fs = MemoryFileSystem();
    final project = fs.directory('/robot')..createSync();
    expect(await UpdateChecker().checkRobotLibrary(projectDir: project, fs: fs),
        RobotLibraryUpdate.none);
  });

  group('library updates', () {
    String vendordep(String uuid, String version,
            {String year = '2026',
            String url = 'https://example.com/lib.json'}) =>
        jsonEncode({
          'fileName': 'x.json',
          'name': 'x',
          'version': version,
          'uuid': uuid,
          'frcYear': year,
          'jsonUrl': url,
        });

    const pplib = '1b42324f-17c6-4875-8e77-1c312bc8c786';
    const detection = '69302fcf-8d64-4e4a-abe9-2343d663ce20';
    const photon = '515fe07e-bfc6-11fa-b3de-0242ac130004';

    MemoryFileSystem project(Map<String, String> files) {
      final fs = MemoryFileSystem();
      fs.directory('/robot/vendordeps').createSync(recursive: true);
      files.forEach((name, text) =>
          fs.file('/robot/vendordeps/$name').writeAsStringSync(text));
      return fs;
    }

    test('offers a newer version from the same year', () async {
      final fs = project({
        'PathplannerLib.json': vendordep(pplib, '2026.1.2',
            url: 'https://pplib/PathplannerLib.json'),
        'RobotDetection.json': vendordep(detection, '2.0.1',
            url: 'https://rd/RobotDetection.json'),
      });
      final sites = {
        'https://pplib/PathplannerLib.json': vendordep(pplib, '2026.1.3'),
        'https://rd/RobotDetection.json': vendordep(detection, '2.0.1'),
      };
      final updates = await UpdateChecker().findLibraryUpdates(
          projectDir: fs.directory('/robot'),
          fs: fs,
          download: (url) async => sites[url.toString()]!);
      expect(updates.length, 1);
      expect(updates[0].name, 'PathplannerLib');
      expect(updates[0].currentVersion, '2026.1.2');
      expect(updates[0].newVersion, '2026.1.3');
    });

    test('a new year is left to the WPILib tools', () async {
      final fs = project({'PathplannerLib.json': vendordep(pplib, '2026.1.2')});
      final updates = await UpdateChecker().findLibraryUpdates(
          projectDir: fs.directory('/robot'),
          fs: fs,
          download: (url) async => vendordep(pplib, '2027.1.0', year: '2027'));
      expect(updates, isEmpty);
    });

    test('PhotonLib versions starting with v compare right', () async {
      final fs = project({'photonlib.json': vendordep(photon, 'v2026.3.4')});
      final updates = await UpdateChecker().findLibraryUpdates(
          projectDir: fs.directory('/robot'),
          fs: fs,
          download: (url) async => vendordep(photon, 'v2026.3.10'));
      expect(updates.single.newVersion, 'v2026.3.10');
    });

    test('other libraries and offline are left alone', () async {
      final fs = project({
        'REVLib.json':
            vendordep('3f48eb8c-50fe-43a6-9cb7-44c86353c4cb', '2026.0.0'),
        'PathplannerLib.json': vendordep(pplib, '2026.1.2'),
      });
      var asked = <String>[];
      final updates = await UpdateChecker().findLibraryUpdates(
          projectDir: fs.directory('/robot'),
          fs: fs,
          download: (url) async {
            asked.add(url.toString());
            throw Exception('offline');
          });
      expect(updates, isEmpty);
      expect(asked.length, 1, reason: 'only PathplannerLib is looked up');
    });

    test('a different library at the url is not offered', () async {
      final fs = project({'PathplannerLib.json': vendordep(pplib, '2026.1.2')});
      final updates = await UpdateChecker().findLibraryUpdates(
          projectDir: fs.directory('/robot'),
          fs: fs,
          download: (url) async => vendordep(detection, '9.9.9'));
      expect(updates, isEmpty);
    });

    test('installing writes the new vendordep files', () async {
      final fs = project({'PathplannerLib.json': vendordep(pplib, '2026.1.2')});
      final newJson = vendordep(pplib, '2026.1.3');
      await UpdateChecker().installLibraryUpdates([
        LibraryUpdate(
            name: 'PathplannerLib',
            fileName: 'PathplannerLib.json',
            currentVersion: '2026.1.2',
            newVersion: '2026.1.3',
            newJson: newJson)
      ], projectDir: fs.directory('/robot'), fs: fs);
      expect(
          fs.file('/robot/vendordeps/PathplannerLib.json').readAsStringSync(),
          newJson);
    });

    test('a project without a vendordeps folder has nothing to update',
        () async {
      final fs = MemoryFileSystem();
      expect(
          await UpdateChecker()
              .findLibraryUpdates(projectDir: fs.directory('/robot'), fs: fs),
          isEmpty);
    });
  });
}
