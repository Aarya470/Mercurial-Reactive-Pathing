import 'dart:math';

import 'package:flutter/material.dart';
import 'package:pathplanner/path/obstacle_region.dart';
import 'package:pathplanner/path/pathplanner_path.dart';
import 'package:pathplanner/path/pickup_zone.dart';
import 'package:pathplanner/widgets/editor/tree_widgets/item_count.dart';
import 'package:pathplanner/widgets/editor/tree_widgets/tree_card_node.dart';
import 'package:pathplanner/widgets/number_text_field.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:undo/undo.dart';

// The "Path Regions" panel on the right side of the path editor.
// One card per region, with the range slider, robot / game piece, wait time, continue / divert.
class ObstacleRegionsTree extends StatefulWidget {
  final PathPlannerPath path;
  final VoidCallback? onPathChanged;
  final VoidCallback? onPathChangedNoSim;
  final ValueChanged<int?>? onRegionHovered;
  final ValueChanged<int?>? onRegionSelected;
  final ValueChanged<int>? onEditDivert;
  final ChangeStack undoStack;

  const ObstacleRegionsTree({
    super.key,
    required this.path,
    this.onPathChanged,
    this.onPathChangedNoSim,
    this.onRegionHovered,
    this.onRegionSelected,
    this.onEditDivert,
    required this.undoStack,
  });

  @override
  State<ObstacleRegionsTree> createState() => _ObstacleRegionsTreeState();
}

class _ObstacleRegionsTreeState extends State<ObstacleRegionsTree> {
  List<ObstacleRegion> get regions => widget.path.obstacleRegions;

  final List<ExpansibleController> _controllers =
      []; // opens/closes each region card
  final ExpansibleController _listController =
      ExpansibleController(); // opens/closes the whole panel

  // the furthest a region can go (the last waypoint)
  double get _maxPos => max(1, widget.path.waypoints.length - 1).toDouble();

  @override
  void initState() {
    super.initState();
    _syncControllers();
  }

  @override
  void didUpdateWidget(covariant ObstacleRegionsTree oldWidget) {
    super.didUpdateWidget(oldWidget);
    _syncControllers();
  }

  // keeps one card controller per region, and makes sure every game piece region has a zone
  void _syncControllers() {
    if (widget.path.addMissingPickupZones()) {
      widget.path.saveFile();
    }
    while (_controllers.length < regions.length) {
      _controllers.add(ExpansibleController());
    }
    while (_controllers.length > regions.length) {
      _controllers.removeLast();
    }
  }

  // the starting box around the region
  List<Translation2d> _defaultZone(ObstacleRegion region) {
    return PickupZone.defaultZone(widget.path, region);
  }

  // after the slider moves, pull in corners that are now too far away.
  // if that makes a weird shape (or the zone stops covering the region), just reset the zone
  void _fitZoneToRange(ObstacleRegion region) {
    final zone = region.pickupZone;
    if (region.trigger != RegionTrigger.gamePiece || zone == null) return;
    final clamped = [
      for (final c in zone) PickupZone.clampCorner(widget.path, region, c)
    ];
    bool covers = true;
    for (Translation2d point in PickupZone.regionPoints(widget.path, region)) {
      if (!PickupZone.contains(clamped, point)) {
        covers = false;
      }
    }
    if (PickupZone.isSimple(clamped) && covers) {
      region.pickupZone = clamped;
    } else {
      region.pickupZone = _defaultZone(region);
    }
  }

  // what the regions were before the slider started moving (so undo goes back to that)
  List<_RegionSnapshot>? _rangeBefore;

  List<_RegionSnapshot> _snapshot() =>
      [for (final r in regions) _RegionSnapshot(r)];

  // put the same region objects back the way a snapshot had them
  void _restore(PathPlannerPath path, List<_RegionSnapshot> snapshot) {
    path.obstacleRegions = [for (final s in snapshot) s.region];
    for (final s in snapshot) {
      s.restore();
    }
  }

  // adds an undoable region change. [change] runs the first time; redo puts back what the
  // regions were right before the undo, so work done after the change is kept
  void _addChange(List<_RegionSnapshot> before, void Function()? change,
      {required bool simulate}) {
    // keep these: the panel can be closed (and this widget gone) by the time of an undo
    final PathPlannerPath path = widget.path;
    final VoidCallback? onChanged =
        simulate ? widget.onPathChanged : widget.onPathChangedNoSim;
    final ValueChanged<int?>? onRegionSelected = widget.onRegionSelected;
    List<_RegionSnapshot>? after;

    void refresh() {
      if (!mounted) return;
      _syncControllers();
      setState(() {});
    }

    widget.undoStack.add(Change(
      before,
      () {
        if (after == null) {
          change?.call();
        } else {
          _restore(path, after!);
          onRegionSelected?.call(null);
        }
        refresh();
        onChanged?.call();
      },
      (oldValue) {
        after = [for (final r in path.obstacleRegions) _RegionSnapshot(r)];
        _restore(path, oldValue);
        refresh();
        onRegionSelected?.call(null);
        onChanged?.call();
      },
    ));
  }

  // open a region's card and highlight it on the field (used right after adding one)
  void _openRegion(int index) {
    WidgetsBinding.instance.addPostFrameCallback((_) {
      if (!mounted) return;
      if (!_listController.isExpanded) _listController.expand();
      // the card only exists once the panel is open, so wait one more frame
      WidgetsBinding.instance.addPostFrameCallback((_) {
        if (!mounted || index >= _controllers.length) return;
        if (!_controllers[index].isExpanded) _controllers[index].expand();
        widget.onRegionSelected?.call(index);
      });
      WidgetsBinding.instance.scheduleFrame();
    });
  }

  // every edit goes through here so ctrl+z works
  void _edit(void Function() change) {
    _addChange(_snapshot(), change, simulate: false);
  }

  @override
  Widget build(BuildContext context) {
    return TreeCardNode(
      controller: _listController,
      title: const Text('Path Regions'),
      leading: const Icon(Icons.warning_amber_rounded),
      trailing: Row(
        mainAxisSize: MainAxisSize.min,
        children: [
          IconButton(
            icon: const Icon(Icons.add, size: 20),
            tooltip: 'Add obstacle region',
            onPressed: () {
              _edit(() {
                regions.add(ObstacleRegion(startPos: 0, endPos: _maxPos));
              });
              _openRegion(regions.length - 1);
            },
          ),
          const SizedBox(width: 8),
          ItemCount(count: regions.length),
        ],
      ),
      elevation: 1.0,
      children: [
        if (regions.isEmpty)
          const Center(
            child: Text(
                'Add a region to watch part of this path for a robot in the way or a game piece to pick up'),
          ),
        for (int i = 0; i < regions.length; i++) _buildRegionCard(i),
      ],
    );
  }

  // one region's card
  Widget _buildRegionCard(int index) {
    final region = regions[index];
    String continueLabel = 'Continue path';
    if (region.trigger == RegionTrigger.gamePiece) {
      continueLabel = 'Rejoin path';
    }
    String divertLabel = 'Edit diverge path';
    if (region.divertPath == null) {
      divertLabel = 'Draw diverge path';
    }

    return TreeCardNode(
      controller: _controllers[index],
      onHoverStart: () => widget.onRegionHovered?.call(index),
      onHoverEnd: () => widget.onRegionHovered?.call(null),
      onExpansionChanged: (expanded) {
        if (expanded ?? false) {
          widget.onRegionSelected?.call(index);
        } else {
          widget.onRegionSelected?.call(null);
        }
      },
      title: Text(
          'Region ${index + 1}: ${region.startPos.toStringAsFixed(2)} to ${region.endPos.toStringAsFixed(2)}'),
      children: [
        // which part of the path the region covers
        const Text('Part of the path to watch'),
        RangeSlider(
          values:
              RangeValues(region.startPos.toDouble(), region.endPos.toDouble()),
          min: 0,
          max: _maxPos,
          divisions: (_maxPos * 20).round(),
          labels: RangeLabels(region.startPos.toStringAsFixed(2),
              region.endPos.toStringAsFixed(2)),
          onChangeStart: (_) {
            _rangeBefore = _snapshot();
          },
          onChanged: (values) {
            setState(() {
              region.startPos = values.start;
              region.endPos = values.end;
            });
            widget.onPathChangedNoSim?.call();
          },
          onChangeEnd: (_) {
            _fitZoneToRange(region);
            final before = _rangeBefore ?? _snapshot();
            _rangeBefore = null;
            // the slider already moved the region, so there is nothing more to do the first time
            _addChange(before, null, simulate: true);
          },
        ),
        // robot or game piece
        const SizedBox(height: 8),
        SegmentedButton<RegionTrigger>(
          segments: const [
            ButtonSegment(
                value: RegionTrigger.robot,
                icon: Icon(Icons.smart_toy_outlined),
                label: Text('Robot in the way')),
            ButtonSegment(
                value: RegionTrigger.gamePiece,
                icon: Icon(Icons.sports_baseball_outlined),
                label: Text('Game piece')),
          ],
          selected: {region.trigger},
          onSelectionChanged: (selection) {
            _edit(() {
              final r = regions[index];
              r.trigger = selection.first;
              if (r.trigger == RegionTrigger.gamePiece) {
                r.pickupZone ??= _defaultZone(r);
              }
            });
            widget.onRegionSelected?.call(index);
          },
        ),
        if (region.trigger == RegionTrigger.gamePiece) ...[
          const SizedBox(height: 8),
          const Text(
              'While the robot is in this part of the path, any game piece seen inside the orange zone is picked up. Pieces outside the zone are ignored. Drag the 4 orange dots on the field to stretch or shrink the zone. It can reach about 3/4 of the region\'s length away from the path (1 to 4 m).'),
          const SizedBox(height: 4),
          Align(
            alignment: Alignment.centerLeft,
            child: TextButton.icon(
              icon: const Icon(Icons.center_focus_strong_rounded, size: 18),
              label: const Text('Reset zone around this region'),
              onPressed: () {
                _edit(() =>
                    regions[index].pickupZone = _defaultZone(regions[index]));
                widget.onRegionSelected?.call(index);
              },
            ),
          ),
        ],
        // robot regions: which team counts, and how long to wait
        if (region.trigger == RegionTrigger.robot) ...[
          const SizedBox(height: 8),
          Row(
            children: [
              const Text('Obstacles:'),
              const SizedBox(width: 12),
              DropdownButton<ObstacleTeam>(
                value: region.obstacleTeam,
                items: [
                  for (final team in ObstacleTeam.values)
                    DropdownMenuItem(value: team, child: Text(team.name)),
                ],
                onChanged: (value) {
                  if (value != null) {
                    _edit(() => regions[index].obstacleTeam = value);
                  }
                },
              ),
            ],
          ),
          const SizedBox(height: 8),
          NumberTextField(
            initialValue: region.blockTimeoutSec ?? 0,
            label: 'Block timeout (s), 0 = divert right away',
            minValue: 0,
            precision: 2,
            onSubmitted: (value) {
              _edit(() {
                if (value == null || value <= 0) {
                  regions[index].blockTimeoutSec = null;
                } else {
                  regions[index].blockTimeoutSec = value.toDouble();
                }
              });
            },
          ),
        ],
        const SizedBox(height: 8),
        // continue or divert
        if (region.trigger == RegionTrigger.gamePiece)
          const Text('After the pickup:'),
        SegmentedButton<RegionAction>(
          segments: [
            ButtonSegment(
                value: RegionAction.continuePath, label: Text(continueLabel)),
            const ButtonSegment(
                value: RegionAction.divert, label: Text('Divert')),
          ],
          selected: {region.action},
          onSelectionChanged: (selection) {
            _edit(() => regions[index].action = selection.first);
          },
        ),
        if (region.action == RegionAction.divert) ...[
          const SizedBox(height: 8),
          OutlinedButton.icon(
            icon: const Icon(Icons.edit_road_rounded, size: 18),
            label: Text(divertLabel),
            onPressed: () => widget.onEditDivert?.call(index),
          ),
        ],
        const SizedBox(height: 8),
        Align(
          alignment: Alignment.centerRight,
          child: TextButton.icon(
            icon: const Icon(Icons.delete_outline_rounded, size: 18),
            label: const Text('Delete region'),
            onPressed: () => _edit(() => regions.removeAt(index)),
          ),
        ),
      ],
    );
  }
}

// One region as it was at some moment: the region itself, a copy of its settings, and the
// diverge path it had. Undo and redo put the same region objects back, and keep the diverge path
// a region has now, so undoing an older edit doesn't throw away a diverge path drawn after it.
class _RegionSnapshot {
  final ObstacleRegion region;
  final ObstacleRegion settings;
  final PathPlannerPath? divertPath;

  _RegionSnapshot(this.region)
      : settings = ObstacleRegion(
          startPos: region.startPos,
          endPos: region.endPos,
          obstacleTeam: region.obstacleTeam,
          blockTimeoutSec: region.blockTimeoutSec,
          action: region.action,
          trigger: region.trigger,
          pickupZone:
              region.pickupZone == null ? null : List.of(region.pickupZone!),
        ),
        divertPath = region.divertPath;

  void restore() {
    region.startPos = settings.startPos;
    region.endPos = settings.endPos;
    region.obstacleTeam = settings.obstacleTeam;
    region.blockTimeoutSec = settings.blockTimeoutSec;
    region.action = settings.action;
    region.trigger = settings.trigger;
    region.pickupZone =
        settings.pickupZone == null ? null : List.of(settings.pickupZone!);
    if (divertPath == null && settings.action != RegionAction.divert) {
      // back to before the region diverted at all (redo brings the diverge path back)
      region.divertPath = null;
    } else {
      region.divertPath ??= divertPath;
    }
  }
}
