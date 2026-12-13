import 'dart:convert';

import 'package:file/file.dart';
import 'package:github/github.dart';
import 'package:path/path.dart';
import 'package:pathplanner/services/log.dart';
import 'package:version/version.dart';
import 'package:http/http.dart' as http;

class UpdateChecker {
  final GitHub _github;
  static const String _jsonURL =
      'https://aarya470.github.io/pathplanner-backup-reactive-autos-paths/ReactiveAutonomousPathing.json';

  UpdateChecker() : _github = GitHub();

  Future<bool> isGuiUpdateAvailable(String currentVersion) async {
    try {
      Release latestRelease = await _github.repositories.getLatestRelease(
          RepositorySlug(
              'Aarya470', 'pathplanner-backup-reactive-autos-paths'));
      String latestVersion = latestRelease.tagName!.substring(1);

      Log.verbose(
          'Current App Version: $currentVersion, Latest Release: $latestVersion');

      Version current = Version.parse(currentVersion);
      Version latest = Version.parse(latestVersion);

      if (current.major == 0 && current.minor == 0 && current.patch == 0) {
        // Dev build
        return false;
      }

      return latest > current;
    } catch (_) {
      return false;
    }
  }

  /// Download link for the Windows installer in the latest release, or null if there isn't one.
  Future<String?> getWindowsInstallerUrl() async {
    try {
      Release latestRelease = await _github.repositories.getLatestRelease(
          RepositorySlug(
              'Aarya470', 'pathplanner-backup-reactive-autos-paths'));
      for (ReleaseAsset asset in latestRelease.assets ?? []) {
        if ((asset.name ?? '').endsWith('-Windows-setup.exe')) {
          return asset.browserDownloadUrl;
        }
      }
    } catch (e) {
      Log.error('Could not find the update installer', e);
    }
    return null;
  }

  /// Checks the robot project's robot library.
  ///
  /// Returns [RobotLibraryUpdate.oldLibrary] if the project still uses the 1.x library
  /// (PathplannerLib-BackupPaths), which 2.0 replaced, [RobotLibraryUpdate.newerVersion] if its
  /// Reactive Autonomous Pathing is older than the latest release, and otherwise
  /// [RobotLibraryUpdate.none].
  Future<RobotLibraryUpdate> checkRobotLibrary(
      {required Directory projectDir, required FileSystem fs}) async {
    File oldLibraryFile = fs.file(
        join(projectDir.path, 'vendordeps', 'PathplannerLib-BackupPaths.json'));
    if (await oldLibraryFile.exists()) {
      return RobotLibraryUpdate.oldLibrary;
    }

    File vendorDepFile = fs.file(
        join(projectDir.path, 'vendordeps', 'ReactiveAutonomousPathing.json'));

    if (await vendorDepFile.exists()) {
      String fileContent = await vendorDepFile.readAsString();
      Map<String, dynamic> localJson = jsonDecode(fileContent);

      try {
        String remote = await http.read(Uri.parse(_jsonURL));
        Map<String, dynamic> remoteJson = jsonDecode(remote);

        String localVersion = localJson['version'];
        String remoteVersion = remoteJson['version'];

        Log.verbose(
            'Current Reactive Autonomous Pathing Version: $localVersion, Latest Release: $remoteVersion');

        if (Version.parse(remoteVersion) > Version.parse(localVersion)) {
          return RobotLibraryUpdate.newerVersion;
        }
      } catch (e) {
        // Can't get file. Probably not connected to internet
      }
    }

    return RobotLibraryUpdate.none;
  }

  /// The robot libraries this app works with, by their vendordep uuid. Their newer versions are
  /// offered in the app, so teams don't have to look for them.
  static const Map<String, String> followedLibraries = {
    '1b42324f-17c6-4875-8e77-1c312bc8c786': 'PathplannerLib',
    '69302fcf-8d64-4e4a-abe9-2343d663ce20': 'Robot Detection',
    '592248b3-9c0a-4ccc-adf7-10f6f0189a04': 'Reactive Autonomous Pathing',
    '515fe07e-bfc6-11fa-b3de-0242ac130004': 'PhotonLib',
  };

  /// Finds newer versions of the robot project's libraries (see [followedLibraries]), from the
  /// jsonUrl in each vendordep file. Only versions for the same FRC year: moving to a new year
  /// also needs a new WPILib, so that is left to the WPILib tools.
  Future<List<LibraryUpdate>> findLibraryUpdates(
      {required Directory projectDir,
      required FileSystem fs,
      Future<String> Function(Uri url)? download}) async {
    download ??= http.read;
    List<LibraryUpdate> updates = [];
    Directory vendordeps = fs.directory(join(projectDir.path, 'vendordeps'));
    if (!await vendordeps.exists()) {
      return updates;
    }

    List<FileSystemEntity> files = await vendordeps.list().toList();
    files.sort((a, b) => a.path.compareTo(b.path));
    for (FileSystemEntity entity in files) {
      if (entity is! File || !entity.path.endsWith('.json')) {
        continue;
      }
      try {
        Map<String, dynamic> local = jsonDecode(await entity.readAsString());
        String? name = followedLibraries[local['uuid']];
        String jsonUrl = local['jsonUrl'] ?? '';
        if (name == null || jsonUrl.isEmpty) {
          continue;
        }

        String remoteText = await download(Uri.parse(jsonUrl));
        Map<String, dynamic> remote = jsonDecode(remoteText);
        if (remote['uuid'] != local['uuid'] ||
            remote['frcYear'] != local['frcYear']) {
          continue;
        }

        String localVersion = local['version'];
        String remoteVersion = remote['version'];
        if (_parseVersion(remoteVersion) > _parseVersion(localVersion)) {
          updates.add(LibraryUpdate(
            name: name,
            fileName: basename(entity.path),
            currentVersion: localVersion,
            newVersion: remoteVersion,
            newJson: remoteText,
          ));
        }
      } catch (e) {
        // Offline, or a file we can't read: nothing to offer for it
        Log.verbose('Could not check ${entity.path} for updates: $e');
      }
    }
    return updates;
  }

  /// Writes the new vendordep files into the robot project. The libraries download the next time
  /// the robot code builds with internet.
  Future<void> installLibraryUpdates(List<LibraryUpdate> updates,
      {required Directory projectDir, required FileSystem fs}) async {
    for (LibraryUpdate update in updates) {
      await fs
          .file(join(projectDir.path, 'vendordeps', update.fileName))
          .writeAsString(update.newJson);
    }
  }

  /// PhotonLib versions start with a v, such as v2026.3.4
  static Version _parseVersion(String version) {
    if (version.startsWith('v')) {
      return Version.parse(version.substring(1));
    }
    return Version.parse(version);
  }
}

/// A newer version of one of the robot project's libraries.
class LibraryUpdate {
  final String name;
  final String fileName;
  final String currentVersion;
  final String newVersion;

  /// The new vendordep file
  final String newJson;

  const LibraryUpdate({
    required this.name,
    required this.fileName,
    required this.currentVersion,
    required this.newVersion,
    required this.newJson,
  });
}

/// What the robot project's robot library needs, from [UpdateChecker.checkRobotLibrary].
enum RobotLibraryUpdate {
  /// Nothing: it is up to date, or the project doesn't use it
  none,

  /// A newer Reactive Autonomous Pathing is out
  newerVersion,

  /// The project still uses the 1.x library, PathplannerLib-BackupPaths
  oldLibrary,
}
