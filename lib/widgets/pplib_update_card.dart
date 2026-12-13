import 'package:file/file.dart';
import 'package:flutter/material.dart';
import 'package:pathplanner/services/update_checker.dart';

// The "Robot library updates" card. When you open a robot project, it checks the project's
// vendordeps (PathplannerLib, Robot Detection, Reactive Autonomous Pathing, PhotonLib) and offers
// an Update button if any are out of date.
class PPLibUpdateCard extends StatefulWidget {
  final Directory projectDir;
  final FileSystem fs;
  final UpdateChecker updateChecker;

  const PPLibUpdateCard({
    required this.projectDir,
    required this.fs,
    required this.updateChecker,
    super.key,
  });

  @override
  State<PPLibUpdateCard> createState() => _PPLibUpdateCardState();
}

class _PPLibUpdateCardState extends State<PPLibUpdateCard>
    with SingleTickerProviderStateMixin {
  late AnimationController _updateController;
  late Animation<Offset> _offsetAnimation;
  bool _visibile = false;
  String _message = '';
  List<LibraryUpdate> _updates = [];

  @override
  void initState() {
    super.initState();

    _updateController = AnimationController(
        vsync: this, duration: const Duration(milliseconds: 400));
    _offsetAnimation =
        Tween<Offset>(begin: const Offset(0, -0.05), end: Offset.zero)
            .animate(CurvedAnimation(
      parent: _updateController,
      curve: Curves.ease,
    ));

    _check();
  }

  // look for updates, and show the card if there are any
  Future<void> _check() async {
    RobotLibraryUpdate oldLibrary = await widget.updateChecker
        .checkRobotLibrary(projectDir: widget.projectDir, fs: widget.fs);
    if (!mounted) {
      return; // the page closed while we were checking
    }
    if (oldLibrary == RobotLibraryUpdate.oldLibrary) {
      _show(
          'This project uses the 1.x robot library. Remove PathplannerLib-BackupPaths.json '
          'and install Reactive Autonomous Pathing (see README).');
      return;
    }

    List<LibraryUpdate> updates = await widget.updateChecker
        .findLibraryUpdates(projectDir: widget.projectDir, fs: widget.fs);
    if (!mounted || updates.isEmpty) {
      return;
    }
    _updates = updates;
    _show(
        'Robot library updates: ${updates.map((u) => '${u.name} ${u.currentVersion} → ${u.newVersion}').join(', ')}');
  }

  // slide the card in with this message
  void _show(String message) {
    setState(() {
      _message = message;
      _visibile = true;
      _updateController.forward();
    });
  }

  // the Update button
  Future<void> _install() async {
    try {
      await widget.updateChecker.installLibraryUpdates(_updates,
          projectDir: widget.projectDir, fs: widget.fs);
      setState(() {
        _message =
            'Updated. Build the robot code with internet to download them.';
        _updates = [];
      });
    } catch (e) {
      setState(() {
        _message = 'Could not update the vendordeps folder: $e';
        _updates = [];
      });
    }
  }

  @override
  void dispose() {
    _updateController.dispose();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    ColorScheme colorScheme = Theme.of(context).colorScheme;

    return Visibility(
      visible: _visibile,
      child: SlideTransition(
        position: _offsetAnimation,
        child: Padding(
          padding: const EdgeInsets.fromLTRB(8.0, 4.0, 8.0, 0),
          child: Card(
            child: Padding(
              padding: const EdgeInsets.all(10.0),
              child: Row(
                mainAxisSize: MainAxisSize.min,
                children: [
                  Flexible(
                    child: Text(
                      _message,
                      style:
                          TextStyle(fontSize: 18, color: colorScheme.onSurface),
                    ),
                  ),
                  if (_updates.isNotEmpty) ...[
                    const SizedBox(width: 12),
                    ElevatedButton(
                      style: ElevatedButton.styleFrom(
                        backgroundColor: colorScheme.primaryContainer,
                        foregroundColor: colorScheme.onPrimaryContainer,
                      ),
                      onPressed: _install,
                      child: const Text('Update'),
                    ),
                  ],
                  const SizedBox(width: 12),
                  ElevatedButton(
                    style: ElevatedButton.styleFrom(
                      backgroundColor: colorScheme.surfaceContainerHighest,
                      foregroundColor: colorScheme.onSurfaceVariant,
                    ),
                    onPressed: () {
                      setState(() {
                        _visibile = false;
                      });
                    },
                    child: const Text('Dismiss'),
                  ),
                ],
              ),
            ),
          ),
        ),
      ),
    );
  }
}
