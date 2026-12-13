import 'package:file/file.dart';
import 'package:pathplanner/services/log.dart';

// Saves files one at a time. Dragging a path saves a LOT, and Windows crashes if you write a
// file while it's still being written. So if a save is already going, we just remember the
// newest content and write that when the first save finishes. Failed saves get retried a few times.
class SafeFileWriter {
  static const int _maxAttempts = 4;

  static final Map<String, String> _queued =
      {}; // file -> newest content waiting to be saved
  static final Map<String, Future<bool>> _running =
      {}; // file -> the save happening now

  // save it now, or after the save that's already running. true once it's on disk
  static Future<bool> write(File file, String content) {
    final key = file.path;
    final running = _running[key];
    if (running != null) {
      _queued[key] = content;
      return running.then((_) => _running[key] ?? Future.value(true));
    }
    final future = _write(file, key, content);
    _running[key] = future;
    return future;
  }

  // actually write it (retrying with a short wait), then do the queued save if there is one
  static Future<bool> _write(File file, String key, String content) async {
    bool ok = false;
    for (int attempt = 1; attempt <= _maxAttempts; attempt++) {
      try {
        await file.writeAsString(content);
        ok = true;
        break;
      } catch (ex, stack) {
        if (attempt == _maxAttempts) {
          Log.error('Could not save ${file.basename}', ex, stack);
        } else {
          await Future.delayed(Duration(milliseconds: 150 * attempt));
        }
      }
    }

    _running.remove(key);
    final next = _queued.remove(key);
    if (next != null) {
      final future = _write(file, key, next);
      _running[key] = future;
      return future;
    }
    return ok;
  }
}
