# Changelog

Each version's notes show in the app under **What's new**, and on its GitHub release.

## 2.6.3

- Fixed: on a very slow path, a divert could still go about 50% faster than its speed limit (0.15 m/s on a 0.1 m/s path). The speed sent to the drive is now never more than the path's limit plus 10%, and in follow-by-progress mode the robot creeps at no more than half the path's limit to get going.

## 2.6.2

- Fixed: a new divert path was saved at 3 m/s and 3 m/s² even though it said "Use Default Constraints" and the defaults in Settings were lower, so the robot drove it too fast. New divert paths now get the defaults from Settings, and divert paths that use the defaults are updated when you change the defaults. When you open a project, an older divert path like this gets the same speeds as its main path. Opening a project never uses this computer's Settings, so a teammate's laptop won't change your speeds.
- Fixed: divert paths no longer get a rotation target at their start. PathPlannerLib turns a rotation target at the very start of a path into 0 degrees, so the robot briefly turned toward 0 degrees when a divert began. The start rotation now comes only from the divert path's starting state, and older files are fixed when you open the project.
- Fixed: the Pivot preview drove the divert path with the main path's speed limits. It now uses the divert path's own limits, like the robot does.
- Fixed: the start of a divert path only moved to the end of its region when you opened the divert path. Now it follows right away when you move the region, drag or delete the main path's waypoints, or change its rotations, and the file is saved.
- Fixed: a divert path's start rotation ignored point towards zones, so a region ending where the robot faces backwards could start the divert path turned 180 degrees. It now starts facing exactly the way the robot faces there.
- Fixed: undo after going back from a divert path to the main path could replace the main path's waypoints with the divert path's. Undo and redo now always change the path you edited.
- Fixed: undoing a region change while a divert path was open could crash the editor and leave you editing a divert path that is no longer saved. The editor now goes back to the main path when that happens.
- Fixed: undoing and then redoing an older region change threw away a divert path drawn after it.
- Fixed: deleting or adding a waypoint didn't move regions with the rest of the path, so a region could end past the end of the path and never trigger. Regions now move with the path and always stay on it, and undo puts them back.
- Fixed: the yellow "robot waits here" dot was drawn at the start of the region. The robot waits at the end of the region, so the dot is there now.
- Fixed: the start rotation of a divert path could still be dragged, even though it is locked to the main path.
- Fixed: undoing a change to the main path's waypoints, rotation targets, zones or event markers while a divert path was open changed the divert path instead. Undo now always changes the path you edited.
- Fixed: while editing a divert path, hot reload sent the divert path on its own. It now sends the main path it belongs to.
- The button that takes you back from a divert path is now called "Back to main path".

**Robot library (Reactive Autonomous Pathing 2.6.2)**

- Fixed: a divert, a pickup or the drive back to the path could go much faster than its speed limits. When it started while the robot was still moving, the robot kept its speed, and when the robot wasn't exactly on the path, the path correction pushed it hard. The robot now stops first (shown as STOPPING, at most 1.5 seconds), drives to the start of the divert path at the divert path's own limits, and the speed sent to the drive is never more than the path's limit plus 10%.
- Fixed: the robot arrived at the start of a divert path turned toward the divert path's end rotation. It now arrives facing the divert path's start rotation.
- Fixed: a rotation target at the very start of a divert path, which older Mercurial versions saved, made the robot turn toward 0 degrees when the divert began. The library now ignores it.
- Fixed: a pickup of a piece closer than 0.5 m never drove to it, and the drive back to the path after a pickup could start up to half a meter off the path.
- Fixed: a robot the camera lost was forgotten after half a second, so the robot could stop waiting and drive into a robot that was too close for the camera to see. A robot now only counts as gone if the camera should clearly still see it (it was last seen more than 1.5 m away near the middle of the picture and has been missing for a second), or if your robot drove through where it was. Otherwise waits run their full time and diverts happen.
- Fixed: a wait no longer runs its full time after the camera watched the other robot drive out of the way, and a robot that drove away before the end of the region no longer causes a divert.
- Fixed: `ReactivePathing.configure` stopped `AutoBuilder.pathfindToPose` and `AutoBuilder.pathfindThenFollowPath` from working, which could stop robot code from starting. They work again, and `pathfindThenFollowPath` keeps the path's regions.
- Fixed: if `configure` didn't run or failed, the button helpers crashed the robot code when it started. They now report the problem and do nothing.
- Fixed: divert paths were flipped for the red alliance even when the main path was set to never flip.
- Fixed: pickups and the drive back to the path ignored slower speed zones over the region.
- Fixed: a mirrored auto could lose its region mirroring after a hot reload, or for a path along the middle of the field.
- Paths marked "Unlimited" are held to the robot's top speed.

## 2.6.1

- Fixed: a new divert path could start facing the wrong way, often turned 180 degrees. It took the direction the main path travels instead of the way the robot faces there. Now it starts facing the same way the robot faces at the end of the region, including on paths with no rotation targets.

## 2.6.0

- **2.5.0 never came out**, so everything in its notes below is in this version too: the new name (Mercurial), following paths by progress, and the release fixes.
- The code is easier to read. Every file in the robot library, the example robot project and the app's region, pickup zone and update code has short, plain comments explaining what each part does, and the robot library uses plainer names inside. The intake code that two commands had copies of is now in one place. Nothing a team calls has changed, and every test still passes.
- Fixed: the Windows download couldn't be built, because GitHub's Windows build machines no longer come with `unzip`, which the Flutter setup needs. That is why 2.4.0 and 2.5.0 never came out.
- The example robot project uses Reactive Autonomous Pathing 2.6.0.

## 2.5.0 (never came out, everything here is in 2.6.0)

- **PathPlanner Backup Paths is now Mercurial.** The app, its downloads and the GitHub page (github.com/Aarya470/Mercurial-Reactive-Pathing) use the new name. The robot library keeps its name, Reactive Autonomous Pathing, so robot code doesn't change. The library's new link is `https://aarya470.github.io/Mercurial-Reactive-Pathing/ReactiveAutonomousPathing.json`; the old link still works and offers this version.
- 2.4.0 never came out (its Windows download didn't build), so its changes are in this version.
- Fixed: when two versions were released at once, the older one could replace the newer one on the library site, so the site offered 2.2.1 instead of 2.3.0. Now an older release never replaces a newer one.
- New: `ReactivePathing.followByProgress()` follows every path by how far along it the robot is, instead of by time. After a bump or with a slow robot, it carries on from where it is instead of chasing a point that moved on; event markers run when the robot passes them; and a path only ends when the robot is at its end. If the robot stops moving before the end for 2 seconds, the path gives up so the auto carries on. Paths and PID values don't change. `followByTime()` (the default) is the same as before.
- The example robot project follows by progress.

## 2.4.0

- The robot library, Robot Detection and the example robot project are rewritten in the same simple style as FRC Team 1089's robot code: 4-space indents, plain `if`/`else` instead of `? :`, `new SequentialCommandGroup(...)` and the other command classes instead of `Commands.` shortcuts, loops instead of `removeIf`, and fewer comments. Nothing a team calls has changed, and every test still passes.
- Fixed: in teleop, a robot seen less than 1 m to the side of our robot stopped counting as an obstacle while we drove past it. Now only a sighting right on top of our robot (closer than 0.5 m) is ignored.
- The example robot project uses `Constants` for its numbers and drives the same way with less code.
- The example uses Reactive Autonomous Pathing 2.4.0 and Robot Detection 2.0.2.
- The app checks the robot project's PathplannerLib, Robot Detection, Reactive Autonomous Pathing and PhotonLib when you open it. If newer versions are out for the same FRC year, a card lists them with an **Update** button that installs them into the project.
- This fork now follows official PathPlanner on its own: every day it checks for a new official release, brings it in, runs every test (including building the example robot project) and publishes the next version. If it can't, it opens an issue. See "Staying up to date with official PathPlanner" in the README.

## 2.3.0

Reacting in teleop: the driver holds a button and the robot does one job on its own.

- New: `stopWhenDriverMoves(sticks...)`. In teleop, moving a stick ends the commands below and stops the robot, so the driver can always take over. It only counts once the sticks have been back in the middle.
- `pathfindToPose(...)`, `pathfindToPoseFlipped(...)` and `pathfindThenFollowPath(...)` now drive around robots the camera sees (they are obstacles for PathPlanner's pathfinder), stop the robot when they start in teleop and when they are cut short, and end when the driver takes over.
- `pathfindThenFollowPath(...)` now follows the path with its regions (wait, divert, pick up), and also takes a path file name. It stops at the path's start before following it, instead of blending in at speed.
- New: `pickUpClosestGamePiece(maxSpeed)`: drives to the closest game piece the camera sees with the intake on, until the beam break says it's in.
- Driving to a spot (or a path's start) never leaves the robot sitting still: closer than 0.5 m, or when PathPlanner's pathfinder finds no route (it can next to the walls), it drives a straight path there instead.
- Autos are unchanged: their own steps (picking up, going back to the path, diverting) still use PathPlanner's plain commands.
- Fixed: on red, a path set to never flip had its regions (and the rest of the path after a wait or pickup) flipped anyway.

## 2.2.1

- A robot now counts as "in the way" if its middle is within 0.9 m of the region's part of the path (was 0.6 m): about half our robot plus half of theirs, so their bumpers would touch ours.
- Robots the camera saw in the last 0.5 s still count. A robot drops out of the picture for a moment when it gets too close to fit, when something hides it, or when the model misses a frame; before, the robot that was most in the way could be the one that didn't count.
- The example uses Robot Detection 2.0.1, which fixes "Robots seen" staying 0 with PhotonVision and places robots at their middle.

## 2.2.0

- New: `ReactivePathing.reactOnlyWhen(...)` turns reacting off, for example from a dashboard switch. It is checked when each path starts; while it is off, paths with regions run like normal paths. Without a switch, paths always react.
- Changed: path files no longer save a piece distance for game piece regions. The robot library hasn't used it since 2.1.0: it uses the orange zone, which the app adds to every game piece region. Older files still open, and the old setting is dropped the next time they are saved.

## 2.1.0

- Changed: the camera library is now **Robot Detection** (it was Mercury Vision), and it is much simpler. Install `https://aarya470.github.io/FRC-Robot-Vision/RobotDetection.json` and delete `MercuryVision.json`. See "Upgrading from 2.0.0" in the README.
- Changed: imports are now `com.mercury1089.detection.Camera` and `com.mercury1089.detection.Sighting`.
- Changed: the robot library is much simpler: 4 files instead of 11, in plain Java that is easy to read.
- Changed: `ReactivePathing.pickUpGamePieces(camera, intakeCommand, hasPiece)` no longer takes the intake subsystem.
- Changed: pickups use fixed timings: the intake keeps running 0.5 s after reaching a piece (when there is no `hasPiece`), and a pickup gives up after 3 s. A game piece region with no pickup zone counts pieces within 2 m; its own piece distance setting is no longer used. Draw a zone instead.
- Changed: a region that can't be read now gives a warning and the path runs without regions, instead of stopping the robot code.
- Removed: `setSwitches(...)`, `overrideDivertPath(...)`, `followPathNormally(...)` and the `LinearVelocity` versions of `pathfindToPose` and `pathfindToPoseFlipped` (give the end speed in meters per second).

## 2.0.0

- Changed: the robot code now uses the **official PathplannerLib**. The modified library (PathplannerLib-BackupPaths) is replaced by two small libraries:
  - **Reactive Autonomous Pathing** runs the regions on the robot. Set it up by changing `AutoBuilder.configure(...)` to `ReactivePathing.configure(...)`, with the same arguments.
  - **Mercury Vision** is the camera library: Limelight, PhotonVision or any camera. It works on its own too, with no PathPlanner.
- New: robot code is written in simple Java that is easy to read, with a step-by-step path command you can follow on the dashboard (`Reactive Pathing/Step`).
- New: after waiting or a pickup, the rest of the path keeps its event markers, rotation targets, slow zones and point towards zones.
- New: mirrored autos mirror their regions, pickup zones and divert paths too.
- New: one camera can see both robots and game pieces.
- New: autos can run your intake alongside a path with regions. During a pickup, the intake command is started on its own and only when nothing else is running the intake.
- Fixed: a region that ends at the very end of a path now reacts.
- Fixed: on a path that comes back near itself, the robot no longer mixes up the way out and the way back.
- Changed: a camera with no classes set gives a warning, since it never sees robots or game pieces.
- Changed: the app tells you when a robot project still uses the 1.x library, and what to do.
- Upgrading from 1.x: see "Upgrading from 1.x" in the README. Your paths and autos don't change.

## 1.4.0

- New: one simple setup for robot code. `BackupPaths.setup(pose, stop)`, then `BackupPaths.watchForRobots(camera)` and `BackupPaths.pickUpGamePieces(camera, intakeCommand, hasPiece, intakeSubsystem)`.
- New: `Camera` works with any camera. `Camera.limelight("name")` reads a Limelight neural detector pipeline with no extra library, `Camera.photon("name")` reads PhotonVision, and `Camera.fromAngles(...)` or `Camera.fromFieldPositions(...)` work with anything else.
- New: say where a camera sits in plain numbers with `mountedAt(forward, left, height, tilt down, facing)`, and which model classes are red or blue robots with `redClasses(...)` and `blueClasses(...)`.
- New: read any camera in robot code with `seesSomethingWithin(meters)`, `getClosest()` and `getSightings()`, and put it on a dashboard to see its status.
- Changed: the example robot project and the READMEs use the new setup. Code written for 1.2 and 1.3 still works.
- Fixed: PhotonVision distances for targets near the sides of the image. Placing a box on the floor now follows the exact camera ray, so a robot 46° off center is no longer placed over 1 m short.
- Fixed: in the auto editor's Continue view, each wait is now shown in its own path. Pivot view stops where the robot pivots, since the next path starts back on the main route.
- Fixed: the path editor goes back to the normal view when its pivot region changes or is deleted, instead of getting stuck or crashing.
- Fixed: older paths get their pickup zone saved when opened, so the robot uses the same zone the app shows.
- Fixed: zone corners can't be dragged so the zone folds over itself, changing a region's range keeps the zone's shape and can be undone, and redo works for region settings.
- Fixed: the example robot project now uses library 1.4.0, and `camera_check.py` works again, with `mountedAt` numbers.
- Changed: with `redClasses`/`blueClasses` set, only those classes count as robots. The Driver Station warns if paths with regions are built before `BackupPaths.setup(...)`.
- Update the robot library to PathplannerLib-BackupPaths 1.4.0. PhotonLib is only needed for PhotonVision cameras.

## 1.3.0

- Fixed: the Path Regions list no longer closes when you add a region. The new region opens and is selected right away, so its part of the path shows on the field.
- Changed: regions are easier to see. Every region shows as a yellow band on the path, and the selected or hovered one is thick and outlined, with a dot at each end.
- Changed: game piece regions always use a pickup zone. The **Within a distance** option is gone. Choosing **Game piece** makes an orange zone around the region, and older paths get one when opened.
- Changed: the 4 orange corner dots of every pickup zone always show on the field and can be dragged without opening the region first. A corner can be stretched up to about 3/4 of the region's length from the path (at least 1 m, at most 4 m).
- New: the auto editor has **Normal / Pivot / Continue** views when its paths have regions. Pivot shows and simulates each path's pivot route, and Continue shows the robot waiting at regions with a block timeout.
- New: `PhotonGamePieceDetector` in the robot library reads game pieces from a PhotonVision object detection camera, for game piece regions.
- Changed: the example robot project wires up pickups with the new detector, tells red and blue robots apart, and has an updated README. PhotonLib on the robot must match the PhotonVision version on the coprocessor.
- Update both the app and the robot library to PathplannerLib-BackupPaths 1.3.0.

## 1.2.0

- New: robot detection is built into the robot library. `PhotonRobotDetector` reads a PhotonVision object detection camera and reports robots on the field, so team robot code no longer needs its own camera code.
- New: use it anywhere in robot code, not just in autos: `isRobotAhead(meters)`, `isRobotSeen()`, `getClosestRobot()`, with each robot's distance, direction and field position.
- New: `ObstacleSettings.configure(detector, pose, stop)` connects the detector to path regions in one call.
- New: other cameras can be used by implementing `RobotDetector`.
- Changed: the example robot project uses the new detector. The dashboard toggles and fake test robot were removed from it.
- Update the robot library to PathplannerLib-BackupPaths 1.2.0. Teams using `PhotonRobotDetector` also need the photonlib vendordep.

## 1.1.0

- New: pickup zones for game piece regions. Choose **Inside a zone** on a game piece region, then drag the 4 corners of the orange zone on the field. While the robot is in that part of the path, any game piece seen inside the zone is picked up, and pieces outside it are ignored. Regions without a zone still use the max distance.
- Fixed: after a pickup, the robot now rejoins the path facing the way the path faces there and at the path's speed, instead of turning to face 0°.
- Fixed: event markers now fire on paths with regions, including after the robot rejoins the path or resumes after waiting.
- Fixed: regions later on the path are still watched after a pickup and rejoin.
- Update both the app and the robot library (PathplannerLib-BackupPaths 1.1.0) to use pickup zones. An older library ignores the zone and uses the max distance.

## 1.0.3

- New: the Windows installer shows who made it (Aaryan Roy, FRC Team 1089) and asks you to accept the terms of use before installing. The terms are also included in the Mac, Linux and portable downloads as TERMS.txt.

## 1.0.2

- Fixed: saving could fail with a "FileSystemException" error, mostly while dragging a path or editing a backup path. Saves now wait their turn and retry.
- Fixed: in Pivot view, the robot now follows the speed limits (constraint zones), rotation targets, point-towards zones and event markers from both the main path and the pivot path. Before, they were dropped from the pivot route.
- Fixed: Pivot view now shows the pivot path's end (red robot outline and end point), plus the waypoints and rotations of the main path up to where the pivot breaks off.
- New: one-click update on Windows. When a new version is out, click **Update** and the app installs it and reopens.
- New: **What's new** shows after an update. You can also open it from the menu, next to the version number.

## 1.0.1

- Released by mistake with the same code as 1.0.0. Use 1.0.2.

## 1.0.0

- First release of PathPlanner Backup Paths.
- Robot in the way regions: wait, divert onto a backup path, or continue.
- Game piece regions: drive to a seen game piece with the intake running, then rejoin the path or divert.
- Dashboard toggles for divert, wait and pickup.
- PathplannerLib-BackupPaths vendordep and an example robot project.
