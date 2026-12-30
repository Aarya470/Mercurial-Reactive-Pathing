# Mercurial

A fork of the [PathPlanner](https://github.com/mjansen4857/pathplanner) editor for FRC that adds **regions**: parts of a path that watch for robots or game pieces and change what your robot does in autonomous, on the fly.

Made by Aaryan Roy on FRC Team 1089 Mercury. This is not an official PathPlanner release and is not affiliated with the PathPlanner project.

Mercurial used to be called **PathPlanner Backup Paths**. If you installed it under that name, the app updates itself to Mercurial, and the old library link still works and offers the newest version.

## The three pieces

| Piece | What it is | Where it runs |
| --- | --- | --- |
| **Mercurial** (this app) | The path editor: paths, autos, and the regions and pickup zones on them | Your laptop |
| **Reactive Autonomous Pathing** (in `reactive-pathing/`) | Makes autos react to the regions you drew | The robot |
| **[Robot Detection](https://github.com/Aarya470/FRC-Robot-Vision)** | The camera library: sees robots and game pieces with a Limelight or PhotonVision camera | The robot |

Your robot code uses the **official PathplannerLib**, like every other team. The other two libraries are small add-ons. Robot Detection works on its own too, with no PathPlanner at all.

## What regions do

- **Robot in the way.** If a robot is seen in the region, your robot waits, diverts onto a backup path you drew, or keeps going.
- **Game piece.** If a game piece is seen inside the region's orange **pickup zone**, the robot drives to it with the intake running, then goes back to the path (or diverts). Drag the zone's 4 corners on the field to shape it.
- **Teammates and opponents.** A region can count any robot, only opponents, or only teammates.
- Everything else works like normal PathPlanner.

## Download the editor

Go to [Releases](../../releases/latest) and download the file for your laptop:

| Laptop | File | How to run |
| --- | --- | --- |
| Windows | `...-Windows-setup.exe` | Run the installer. A portable `.zip` is also available. |
| macOS | `...-macOS.zip` | Unzip and drag to Applications. The app is unsigned, so the first time, right-click it and choose **Open**. |
| Linux | `...-Linux.tar.gz` | Extract it and run `./pathplanner`. |

It installs separately from regular PathPlanner, so you can keep both. Edit your paths with this app: if the official PathPlanner app saves a path, it drops the regions.

## Set up the robot code (Java)

### 1. Install libraries

In WPILib VS Code, run **WPILib: Manage Vendor Libraries → Install new libraries (online)** for each:

```
https://aarya470.github.io/FRC-Robot-Vision/RobotDetection.json
https://aarya470.github.io/Mercurial-Reactive-Pathing/ReactiveAutonomousPathing.json
```

For PhotonVision cameras, also install [PhotonLib](https://docs.photonvision.org/en/latest/docs/programming/photonlib/adding-vendordep.html), with the same version as PhotonVision on your coprocessor.

### 2. Change one line in drivetrain

Where you call `AutoBuilder.configure(...)`, call `ReactivePathing.configure(...)` instead, **with the same arguments**:

```java
import com.mercury1089.reactivepathing.ReactivePathing;

ReactivePathing.configure(
    () -> getPose(),
    (pose) -> resetPose(pose),
    () -> getSpeeds(),
    (speeds, feedforwards) -> driveRobotRelative(speeds),
    new PPHolonomicDriveController(new PIDConstants(5, 0, 0), new PIDConstants(5, 0, 0)),
    config,
    () -> DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red,
    this);
```

Don't also keep your old `AutoBuilder.configure(...)` call: PathPlanner can only be configured once, and `ReactivePathing.configure(...)` does it for you. Autos, `AutoBuilder.buildAutoChooser()`, named commands and event markers all work as before.

### 3. Give it your cameras and intake

In `RobotContainer`, before building autos:

```java
import com.mercury1089.detection.Camera;

Camera frontCamera = Camera.limelight("limelight-front")
    .mountedAt(0.30, 0.0, 0.75, 15, 0)   // forward m, left m, height m, tilt down degrees, facing degrees
    .redRobotClasses(1)
    .blueRobotClasses(2);

Camera intakeCamera = Camera.limelight("limelight-intake")
    .mountedAt(-0.35, 0.0, 0.45, 25, 180)
    .gamePieceClasses(0);

ReactivePathing.watchForRobots(frontCamera);
ReactivePathing.pickUpGamePieces(
    intakeCamera,
    () -> intake.intakeCommand(),   // the command that runs your intake
    () -> intake.hasPiece());       // your beam break, or null
ReactivePathing.intakeIsOnBack();   // only if it is

// Optional: a dashboard switch to turn reacting off (checked when each path starts)
SmartDashboard.putBoolean("React to cameras", true);
ReactivePathing.reactOnlyWhen(() -> SmartDashboard.getBoolean("React to cameras", true));
```

During a pickup, your intake command runs while the robot heads for the piece and is stopped when it has it (or gives up). Autos that use the intake elsewhere (named commands, markers, parallel groups) work fine. If some other command outside the auto is using a subsystem your intake command needs, the intake isn't started, so that command isn't cancelled, and you get a warning.

Each camera needs its class numbers set (`redRobotClasses`, `gamePieceClasses`, ...). A camera with none sees nothing, and you'll get a warning.

Each part is optional: without a robot camera, robot regions just follow the path, and without a game piece camera, game piece regions just follow the path. One camera can do both, if its model sees both. See the [Robot Detection README](https://github.com/Aarya470/FRC-Robot-Vision) for every camera option, and for using cameras outside of autos.

### 4. In teleop (optional)

The driver holds a button and the robot does one job on its own, reacting to the cameras like in an auto. Letting go of the button, or moving a stick, gives control back right away.

```java
// Give it the sticks your drive command uses
ReactivePathing.stopWhenDriverMoves(() -> driver.getLeftX(), () -> driver.getLeftY(), () -> driver.getRightX());

// Only in teleop: in auto, a button press would interrupt your auto
Trigger teleop = new Trigger(() -> DriverStation.isTeleop());

// Drive to the scoring spot, around robots the camera sees
driver.a().and(teleop).whileTrue(ReactivePathing.pathfindToPoseFlipped(SCORE_POSE, constraints));
// Drive to the Score path, then follow it with its regions (wait, divert, pick up)
driver.b().and(teleop).whileTrue(ReactivePathing.pathfindThenFollowPath("Score", constraints));
// Drive to the closest game piece the camera sees, with the intake on, until it's in
driver.x().and(teleop).whileTrue(ReactivePathing.pickUpClosestGamePiece(2.0));
```

With joysticks instead of a gamepad, give it the joystick axes, such as `() -> leftJoystick.getX(), () -> leftJoystick.getY(), () -> rightJoystick.getX()`.

How it behaves:

- **Robots in the way:** while it drives to a spot (or to a path's start), robots the camera saw in the last half second are obstacles for PathPlanner's pathfinder, and it replans when one gets in the way. It keeps about 1 m between the middles of the robots, so it usually goes around, but bumpers can still touch. It can only avoid what the camera sees, so it works best when the camera faces where the robot drives. Within about 2 m of the spot it stops replanning (that's PathPlanner), and a robot parked right on the spot isn't avoided, so the robot can still get there.
- **Never stuck:** closer than 0.5 m, or when PathPlanner's pathfinder finds no route (it can next to the walls), it drives a straight path there instead, so pressing the button always does something. A straight path doesn't go around anything.
- **Taking over:** a stick moved past 0.15 ends the command and stops the robot, so your drive command takes over. It only counts once the sticks have been in the middle, so pushing a stick while pressing the button doesn't end it at once. To start again, let go of the button and press it again. Sticks never end anything in auto.
- **Picking up:** it steers by where the piece is in the picture, so it works even if odometry has drifted. With no piece in sight it holds still and keeps looking. It ends when your beam break says the piece is in (at once, if you already hold one); without a beam break, after one try.
- **Following a path:** the robot stops at the path's start, then follows it. While it runs, it holds the subsystems of the path's event markers, so another button using those subsystems (such as an intake button) cancels it.
- **The switch:** with `reactOnlyWhen(...)` off, it doesn't avoid robots or react to regions (it is read when each command starts).
- It doesn't line up exactly at the end: PathPlanner stops when its path is done. For an exact line-up, follow it with your own alignment command.

### 5. Follow paths by progress instead of time (optional) COMMAND BASED VS TIME BASED

Normally, like official PathPlanner, a path is a schedule: every moment the robot aims for where the schedule says it should be by then, and the path ends when the time is up. If the robot gets bumped, slowed down by defense or a low battery, or held up, it chases a point that has already moved on, and it can end the path short of where it should be.

Turn on following by progress, once, next to `configure(...)`:

```java
ReactivePathing.followByProgress();
```

Then every path (in autos, after a wait or pickup, after a divert, and with the teleop buttons) is followed by how far along it the robot actually is:

- The robot aims for the part of the path it has reached, and drives at the speed the path has there. After a bump, it carries on from where it is.
- Event markers run when the robot passes them, not when the clock says.
- A path ends when the robot is at its end (within 5 cm and 3 degrees). A slow robot just takes longer.
- If the robot stops moving before the end for 2 seconds (for example it is pinned), the path gives up so the auto carries on.

Your PID values and paths don't change. To set your own tolerances: `ReactivePathing.followByProgress(positionMeters, rotationDegrees, stuckSeconds)`. `ReactivePathing.followByTime()` turns it back off. Driving to a spot with pathfinding still uses PathPlanner's pathfinder, which already replans from where the robot is.

### Other things you can use

| Call | Does |
| --- | --- |
| `ReactivePathing.pathfindToPose(pose, constraints)` | Drives to a pose, around robots the camera sees. Use it instead of `AutoBuilder.pathfindToPose(...)`, which doesn't work after `ReactivePathing.configure(...)` |
| `ReactivePathing.pathfindToPoseFlipped(bluePose, constraints)` | The same, for a pose on the blue side, flipped when you are red. Use it instead of `AutoBuilder.pathfindToPoseFlipped(...)` |
| `ReactivePathing.pathfindThenFollowPath(path, constraints)` | Drives to a path's start, then follows it with its regions. Also takes a path file name, such as `"Score"`. Use it instead of `AutoBuilder.pathfindThenFollowPath(...)` |
| `ReactivePathing.pickUpClosestGamePiece(maxSpeed)` | Drives to the closest game piece the camera sees, with the intake on, until it's in |
| `ReactivePathing.stopWhenDriverMoves(sticks...)` | In teleop, moving one of these sticks ends the commands above |
| `ReactivePathing.reactOnlyWhen(() -> ...)` | A switch for reacting, checked when each path starts. While it is false, paths run like normal paths. |

While a path with regions runs, the dashboard shows `Reactive Pathing/Step`: following the path, waiting for a robot, picking up, going back to the path, or diverting.

Good to know:

- When the robot leaves the path (to pick up, or to wait and resume), it follows the rest of the path from where it joins. Event markers on the part it skipped don't run.
- The first pathfinding of a robot program is slow while Java warms up. Schedule `PathfindingCommand.warmupCommand()` in `robotInit()` so it isn't your auto.
- Choreo paths and paths made in code have no regions, so they run like normal PathPlanner paths.

The full example is in [`examples/backup-paths-java`](examples/backup-paths-java), also attached to each release as `...-ExampleRobot.zip`.

## Upgrading from 1.x

1.x used a modified PathplannerLib (`PathplannerLib-BackupPaths`). 2.0 uses the official one, plus two small libraries.

1. Delete `vendordeps/PathplannerLib-BackupPaths.json`.
2. Install the three libraries above.
3. Change `AutoBuilder.configure(...)` to `ReactivePathing.configure(...)`, with the same arguments. Don't keep the old call.
4. Delete `BackupPaths.setup(...)`. `configure(...)` does that job now.
5. Change `BackupPaths.watchForRobots(...)`, `pickUpGamePieces(camera, intakeCommand, hasPiece)` and `intakeIsOnBack()` to `ReactivePathing.` with the same name. `setSwitches(...)` and `overrideDivertPath(...)` are gone.
6. Change the pathfinding calls: `AutoBuilder.pathfindToPose(...)`, `pathfindToPoseFlipped(...)` and `pathfindThenFollowPath(...)` become `ReactivePathing.` with the same name.
7. Update the imports:
   ```java
   import com.mercury1089.reactivepathing.ReactivePathing;   // was com.pathplanner.lib.BackupPaths
   import com.mercury1089.detection.Camera;                   // was com.pathplanner.lib.detection.Camera
   import com.mercury1089.detection.Sighting;                 // was com.pathplanner.lib.detection.Sighting
   ```
8. Update the cameras:

   | 1.x | Now |
   | --- | --- |
   | `Camera.photon(name)` | `Camera.photonVision(name)` |
   | `Camera.fromFieldPositions(positions)` | `Camera.simulated(robotPositions, gamePiecePositions)` |
   | `Camera.fromAngles(...)` | Removed: use a Limelight or PhotonVision |
   | `redClasses(...)`, `blueClasses(...)` | `redRobotClasses(...)`, `blueRobotClasses(...)` |
   | `onlyClasses(...)` | `robotClasses(...)` or `gamePieceClasses(...)` |
   | `targetHeight(m)`, `setDefaultTargetHeight(m)` | `robotHeight(m)` and `gamePieceHeight(m)` |
   | `maxRange(m)` | `maxDistance(m)` |
   | `getClosest()` | `getClosestRobot()` or `getClosestGamePiece()`, which give a `Sighting` or `null` |
   | `getObstacles()` gave `List<Obstacle>` | `getRobots()` gives `List<Sighting>` |
   | `getGamePieces()` gave `List<GamePiece>` | `getGamePieces()` gives `List<Sighting>` |
   | `sighting.fieldPosition()`, `distanceMeters()`, `classId()`, `color()`, `timestampSeconds()` | `getFieldPosition()`, `getDistanceMeters()`, `getClassId()`, `getColor()`, `getTimestampSeconds()` |
   | `AllianceColor.RED` / `BLUE` | `Sighting.Color.RED` / `BLUE` / `UNKNOWN` |
   | `PhotonRobotDetector`, `PhotonGamePieceDetector`, `RobotDetector` | `Camera.photonVision(...)` with `robotClasses(...)` / `gamePieceClasses(...)` |

9. **List your classes.** In 1.x, a camera with no classes counted everything. Now it sees nothing. Add `robotClasses(...)` (or red/blue) and `gamePieceClasses(...)`.

Your paths and autos don't change.

## Upgrading from 2.0.0

The camera library was renamed from Mercury Vision to **Robot Detection** and made simpler.

1. Delete `vendordeps/MercuryVision.json` and install `https://aarya470.github.io/FRC-Robot-Vision/RobotDetection.json`. Update Reactive Autonomous Pathing to 2.1.0.
2. Change the imports from `com.mercury1089.vision` to `com.mercury1089.detection`.
3. `TeamColor` is now `Sighting.Color`, and `ThingType` is now `Sighting.Type`.
4. `VisionCommands.waitUntil...(camera, ...)` is now `camera.waitUntil...(...)`, and `VisionCommands.driveToClosestGamePiece(...)` is now `new DriveToGamePieceCommand(...)` with the same arguments.
5. `ReactivePathing.pickUpGamePieces(...)` no longer takes your intake subsystem at the end: remove it.
6. `setSwitches(...)`, `overrideDivertPath(...)`, `followPathNormally(...)` and the `LinearVelocity` versions of `pathfindToPose` and `pathfindToPoseFlipped` were removed. Give the end speed in meters per second instead.

See the [Robot Detection changelog](https://github.com/Aarya470/FRC-Robot-Vision/blob/main/CHANGELOG.md) for the rest.

## Making a new release (maintainers)

1. Add a `## X.Y.Z` section to `CHANGELOG.md`.
2. Tag and push:
   ```
   git tag vX.Y.Z
   git push origin vX.Y.Z
   ```

GitHub Actions builds the app for Windows, macOS and Linux, tests and publishes Reactive Autonomous Pathing to GitHub Pages, and creates the release.

### Releasing with a new Robot Detection version

Reactive Autonomous Pathing is built against Robot Detection, so release Robot Detection first:

1. In the `FRC-Robot-Vision` repo, push its new tag (like `v2.0.0`) and wait for its release to finish.
2. Check that https://aarya470.github.io/FRC-Robot-Vision/RobotDetection.json opens and shows that version.
3. Set `robotDetectionVersion` in `reactive-pathing/build.gradle` to it, then release this repo.

This repo's CI builds Robot Detection from that tag, so the tag must exist before the checks pass.

### Running the library tests on your computer

`cd reactive-pathing` then `./gradlew build`. The tests run a simulated robot with WPILib's native libraries, which Gradle downloads for Linux, Windows or macOS automatically.

Before a new Robot Detection version is on GitHub Pages, build it into your computer's Maven folder first: in the FRC-Robot-Vision repo, run `./gradlew publishToMavenLocal -PreleaseVersion=2.0.0`.

## Staying up to date with official PathPlanner (automatic)

The **Follow official PathPlanner** workflow (`.github/workflows/upstream-sync.yml`) checks for a new official PathPlanner release every morning. When there is one:

1. It brings official PathPlanner's changes into this fork as one commit (`tools/upstream_sync.py`). Where both sides changed the same file, it merges them. It skips what this fork removed or replaces on purpose: the official robot libraries and examples, the official workflows and the README (the `keepOurs` list in `upstream.json`).
2. It moves the versions that follow official PathPlanner: PathplannerLib (robot library and example), and the Flutter version the app is built with (`.flutter-version`). In a new FRC year it also moves WPILib, GradleRIO, PhotonLib, Robot Detection and every FRC year. It waits until all of those (and PathplannerLib itself) are released, trying again each day.
3. It runs the app's analyze, tests and Linux build, the robot library's tests, and builds the example robot project with the new version.
4. If everything passes, it adds a changelog entry, pushes to `main`, tags the next version and starts the **Release** workflow. Teams get the update like any other release.

If it can't finish (a conflict with this fork's changes, or a failing check), it pushes its work to an `upstream-sync/<official tag>` branch and opens an issue that lists the problem and the commands to finish by hand. Nothing is released. While that branch exists, the daily run leaves it alone; delete the branch after finishing.

`upstream.json` records which official version this fork has. To run it now, or to update to a specific official version, use **Actions > Follow official PathPlanner > Run workflow**. Turn off **Publish a release** to only get a branch to look at.

Robot Detection does the same for WPILib and PhotonLib (its **Follow WPILib and PhotonLib** workflow), and publishes its new-year release on its own, which this one then waits for.

### In the app

When you open a robot project, the app checks its PathplannerLib, Robot Detection, Reactive Autonomous Pathing and PhotonLib against their newest releases for the same FRC year. If any is newer, a card lists them with an **Update** button, which writes the new vendordep files into the project. Build the robot code with internet to download them. Moving a project to a new FRC year is left to WPILib's tools, because it also needs a new WPILib.

## License and credit

PathPlanner is by Michael Jansen and contributors, under the MIT License (see `LICENSE`). This fork keeps that license.
