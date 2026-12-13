import 'package:flutter/services.dart';

// Reads CHANGELOG.md (it's packed into the app) for the "What's new" popup.
class Changelog {
  static const String assetPath = 'CHANGELOG.md';

  // the whole file, or '' if it's missing
  static Future<String> load(AssetBundle bundle) async {
    try {
      return await bundle.loadString(assetPath);
    } catch (_) {
      return '';
    }
  }

  // just the lines under "## <version>", up to the next "## " heading. null if there aren't any
  static String? notesFor(String changelog, String version) {
    final lines = changelog.replaceAll('\r\n', '\n').split('\n');
    final List<String> notes = [];
    bool inSection = false;
    for (final line in lines) {
      if (line.startsWith('## ')) {
        if (inSection) break;
        inSection = line.substring(3).trim() == version;
        continue;
      }
      if (inSection) notes.add(line);
    }
    final text = notes.join('\n').trim();
    if (text.isEmpty) {
      return null;
    }
    return text;
  }
}
