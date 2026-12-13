import 'dart:io';

import 'package:http/http.dart' as http;
import 'package:path/path.dart';

// The "Update" button on Windows: download the new installer, run it quietly, close the app.
// The installer opens the app again when it's done.
class AppUpdater {
  // only works on Windows, and only if it was installed with the installer (not the zip).
  // the installer leaves an uninstaller next to the app, so that's how we tell
  static bool get canInstallUpdates {
    if (!Platform.isWindows) return false;
    final appDir = File(Platform.resolvedExecutable).parent.path;
    return File(join(appDir, 'unins000.exe')).existsSync();
  }

  // download the installer to the temp folder. onProgress goes from 0 to 1 for the progress bar
  static Future<File> downloadInstaller(
      String url, void Function(double progress) onProgress) async {
    final client = http.Client();
    try {
      final response = await client.send(http.Request('GET', Uri.parse(url)));
      if (response.statusCode != 200) {
        throw HttpException('Download failed (HTTP ${response.statusCode})');
      }
      final total = response.contentLength ?? 0;
      final file =
          File(join(Directory.systemTemp.path, 'Mercurial-update-setup.exe'));
      final sink = file.openWrite();
      int received = 0;
      await for (final chunk in response.stream) {
        sink.add(chunk);
        received += chunk.length;
        if (total > 0) onProgress(received / total);
      }
      await sink.close();
      return file;
    } finally {
      client.close();
    }
  }

  // start the installer with no popups, then close so it can replace us
  static Future<void> installAndExit(File installer) async {
    await Process.start(
      installer.path,
      ['/SILENT', '/SUPPRESSMSGBOXES', '/NORESTART', '/CLOSEAPPLICATIONS'],
      mode: ProcessStartMode.detached,
    );
    exit(0);
  }
}
