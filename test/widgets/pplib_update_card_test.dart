import 'package:file/memory.dart';
import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:mockito/annotations.dart';
import 'package:mockito/mockito.dart';
import 'package:pathplanner/services/update_checker.dart';
import 'package:pathplanner/widgets/pplib_update_card.dart';

import '../test_helpers.dart';
import 'pplib_update_card_test.mocks.dart';

@GenerateNiceMocks([MockSpec<UpdateChecker>()])
void main() {
  TestWidgetsFlutterBinding.ensureInitialized();

  const update = LibraryUpdate(
      name: 'PathplannerLib',
      fileName: 'PathplannerLib.json',
      currentVersion: '2026.1.2',
      newVersion: '2026.1.3',
      newJson: '{}');
  late MockUpdateChecker updateChecker;

  Future<void> showCard(
      WidgetTester widgetTester, RobotLibraryUpdate oldLibrary,
      {List<LibraryUpdate> updates = const []}) async {
    FlutterError.onError = ignoreOverflowErrors;

    updateChecker = MockUpdateChecker();
    when(updateChecker.checkRobotLibrary(
            projectDir: anyNamed('projectDir'), fs: anyNamed('fs')))
        .thenAnswer((realInvocation) => Future.value(oldLibrary));
    when(updateChecker.findLibraryUpdates(
            projectDir: anyNamed('projectDir'), fs: anyNamed('fs')))
        .thenAnswer((realInvocation) => Future.value(updates));

    var fs = MemoryFileSystem();
    await widgetTester.pumpWidget(MaterialApp(
      home: Scaffold(
        body: PPLibUpdateCard(
          projectDir: fs.directory('/project'),
          fs: fs,
          updateChecker: updateChecker,
        ),
      ),
    ));
  }

  testWidgets('pplib update card lists updates and installs them',
      (widgetTester) async {
    await showCard(widgetTester, RobotLibraryUpdate.none, updates: [update]);

    // Card initially hidden
    expect(find.textContaining('Robot library updates'), findsNothing);

    await widgetTester.pumpAndSettle();

    expect(
        find.text('Robot library updates: PathplannerLib 2026.1.2 → 2026.1.3'),
        findsOneWidget);
    expect(find.text('Update'), findsOneWidget);

    await widgetTester.tap(find.text('Update'));
    await widgetTester.pumpAndSettle();

    verify(updateChecker.installLibraryUpdates([update],
            projectDir: anyNamed('projectDir'), fs: anyNamed('fs')))
        .called(1);
    expect(find.textContaining('Updated.'), findsOneWidget);
    expect(find.text('Update'), findsNothing);

    await widgetTester.tap(find.text('Dismiss'));
    await widgetTester.pumpAndSettle();
    expect(find.textContaining('Updated.'), findsNothing);
  });

  testWidgets('pplib update card tells 1.x projects what to do',
      (widgetTester) async {
    await showCard(widgetTester, RobotLibraryUpdate.oldLibrary);
    await widgetTester.pumpAndSettle();

    expect(find.textContaining('uses the 1.x robot library'), findsOneWidget);
    expect(
        find.textContaining('PathplannerLib-BackupPaths.json'), findsOneWidget);
  });

  testWidgets('pplib update card stays hidden when up to date',
      (widgetTester) async {
    await showCard(widgetTester, RobotLibraryUpdate.none);
    await widgetTester.pumpAndSettle();

    expect(find.text('Dismiss'), findsNothing);
  });
}
