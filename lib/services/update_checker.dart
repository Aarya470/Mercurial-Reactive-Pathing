import 'dart:convert';

import 'package:file/file.dart';
import 'package:github/github.dart';
import 'package:path/path.dart';
import 'package:pathplanner/services/log.dart';
import 'package:version/version.dart';
import 'package:http/http.dart' as http;

// Checks for updates: the app itself (from GitHub releases) and the robot project's libraries
// (from the vendordep files' jsonUrl links).
class UpdateChecker {
  final GitHub _github;
  static const String _jsonURL =
      'https://aarya470.github.io/Mercurial-Reactive-Pathing/ReactiveAutonomousPathing.json';

  UpdateChecker() : _github = GitHub();

  // the newest release on our GitHub page
  Future<Release> _latestRelease() {
    return _github.repositories.getLatestRelease(
        RepositorySlug('Aarya470', 'Mercurial-Reactive-Pathing'));
  }

  // is there a newer app than this one?
  Future<bool> isGuiUpdateAvailable(String currentVersion) async {
    try {
      Release latestRelease = await _latestRelease();
      String latestVersion = latestRelease.tagName!.substring(1);

      Log.verbose(
          'Current App Version: $currentVersion, Latest Release: $latestVersion');

      Version current = Version.parse(currentVersion);
      Version latest = Version.parse(latestVersion);

      if (current.major == 0 && current.minor == 0 && current.patch == 0) {
        return false; // 0.0.0 = a build on someone's laptop, never nag those
      }

      return latest > current;
    } catch (_) {
      return false;
    }
  }

  // the download link for the newest Windows installer (null if there isn't one)
  Future<String?> getWindowsInstallerUrl() async {
    try {
      Release latestRelease = await _latestRelease();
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

  // does the robot project need a newer robot library? (or is it still on the old 1.x one?)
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
        // couldn't download it, probably no internet. just skip it
      }
    }

    return RobotLibraryUpdate.none;
  }

  // the libraries we offer updates for (by the uuid inside their vendordep file)
  static const Map<String, String> followedLibraries = {
    '1b42324f-17c6-4875-8e77-1c312bc8c786': 'PathplannerLib',
    '69302fcf-8d64-4e4a-abe9-2343d663ce20': 'Robot Detection',
    '592248b3-9c0a-4ccc-adf7-10f6f0189a04': 'Reactive Autonomous Pathing',
    '515fe07e-bfc6-11fa-b3de-0242ac130004': 'PhotonLib',
  };

  // for each library above in the robot project, download its newest vendordep file and see if
  // it's newer. only the same FRC year (a new year needs a new WPILib, so WPILib handles that)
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
        // offline, or a weird file. skip it
        Log.verbose('Could not check ${entity.path} for updates: $e');
      }
    }
    return updates;
  }

  // the "Update" button: write the new vendordep files into the robot project.
  // the libraries download next time the robot code builds
  Future<void> installLibraryUpdates(List<LibraryUpdate> updates,
      {required Directory projectDir, required FileSystem fs}) async {
    for (LibraryUpdate update in updates) {
      await fs
          .file(join(projectDir.path, 'vendordeps', update.fileName))
          .writeAsString(update.newJson);
    }
  }

  // PhotonLib versions start with a v (like v2026.3.4), so take that off first
  static Version _parseVersion(String version) {
    if (version.startsWith('v')) {
      return Version.parse(version.substring(1));
    }
    return Version.parse(version);
  }
}

// one library that has a newer version
class LibraryUpdate {
  final String name;
  final String fileName;
  final String currentVersion;
  final String newVersion;

  final String newJson; // the new vendordep file

  const LibraryUpdate({
    required this.name,
    required this.fileName,
    required this.currentVersion,
    required this.newVersion,
    required this.newJson,
  });
}

// what checkRobotLibrary found
enum RobotLibraryUpdate {
  none, // up to date (or the project doesn't use it)
  newerVersion, // a newer Reactive Autonomous Pathing is out
  oldLibrary, // still on the old 1.x library (PathplannerLib-BackupPaths)
}
