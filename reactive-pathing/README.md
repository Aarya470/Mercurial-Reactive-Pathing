# Reactive Autonomous Pathing

The robot-side library for [Mercurial](../README.md). It makes PathPlanner autos react to the regions you draw in the app: waiting for or diverting around robots, and picking up game pieces.

It builds on the official [PathplannerLib](https://pathplanner.dev) and uses cameras from [Robot Detection](https://github.com/Aarya470/FRC-Robot-Vision). Setup is in the main [README](../README.md#set-up-the-robot-code-java).

## How the code is laid out

| File | What it does |
| --- | --- |
| `ReactivePathing.java` | The setup calls (`configure`, `watchForRobots`, `pickUpGamePieces`, the pathfinding commands). It gives PathPlanner the command for each path in an auto. |
| `ReactivePathCommand.java` | Follows a path with regions, one step at a time: following the path, waiting for a robot, picking up, going back to the path, diverting. |
| `Region.java` | One region, and reading the regions the app saves in `.path` files (PathplannerLib ignores that part of the file) |
| `PathTools.java` | Path helpers: "the rest of a path" from a point partway along it, mirroring, the rotation along a path, inside a zone |
| `FollowPathByProgressCommand.java` | Follows a path by how far along it the robot is instead of by time, when `followByProgress()` is on |
| `DriverCommand.java` | Wraps the teleop buttons: stops the robot when they start or are cut short, and ends them when the driver moves a stick |
| `AvoidRobotsCommand.java` | Gives robots the camera sees to PathPlanner's pathfinder as obstacles while driving to a spot |
| `PathfindOrStraightCommand.java` | Drives to a spot with pathfinding, or a short straight path when it is very close or the pathfinder finds no route |
| `IntakeRunner.java` | Starts, runs and stops the team's intake during a pickup (shared by the two pickup commands) |
| `PickUpClosestCommand.java` | The teleop pickup button: drives to the closest game piece with the intake on until it is in |

## How the reactions behave

- **Robot regions** watch for a robot while the robot drives through the region, and react at the region's end, but only if the robot is still there. A robot that already left is ignored.
- **In the way** means within 0.9 m of the region's stretch of path (the whole curve from its start to its end, not just PathPlanner's points).
- **When is a robot "still there"?** Cameras lose robots that get close or slide out of the picture, so a robot the camera stops seeing is remembered. It only counts as gone if it has been missing for at least 1 s and it was last seen more than 1.5 m away near the middle of the camera's picture (and its spot still is), so the camera would see it if it were there, or if we drove right through its spot. A robot seen driving away out of the path's way stops counting at once. "The middle of the picture" uses the way the camera faces in `mountedAt(...)`, so rear and side cameras work too.
- Needs Robot Detection 2.0.3 or newer for the next two points (with an older one it still runs, without them).
- A robot cut off at the bottom of the picture (Robot Detection's `isCutOff()`) is only "at least this close", so it never moves a remembered robot farther away. Pictures taken before the path started are ignored (the first one of an auto can be placed with the pose from before the auto reset it).
- **Waiting** stops the robot for up to the block timeout. If the robot in the way is gone (by the rule above), the path goes on right away instead of waiting out the whole timeout.
- **Before a divert, a pickup or going back to the path** the robot first brakes to a stop (at most 1.5 s, shown as `STOPPING` on the dashboard), so these never start at the main path's speed.
- **Diverting** drives to the start of the backup path facing the backup path's starting rotation, stops there, then drives the backup path at its own speed limits. Backup paths flip for red the same way as their main path (a path with `preventFlipping` keeps its backup paths unflipped too).
- **Picking up and going back** use the slowest speed zone that overlaps the region (or the path's own limits), and also drive pieces or rejoin points closer than 0.5 m.
- **Speed limit:** while this library follows a path or pathfinds, the speeds sent to your drive are capped at the path's max speed and max turn rate plus 10% (at least +0.05), so being pushed off a slow path can't make the robot race back to it. "Unlimited" paths are capped at the robot's own top speed. The limit is read from the path every loop, so hot reload works.
- **Mirrored autos:** regions mirror with their path. A mirrored auto drives a copy of the path, so any path that isn't PathPlanner's own loaded copy counts as mirrored (this keeps working after hot reload).
- **Rotation target at the very start:** the app used to save one at position 0 on backup paths, which makes PathPlanner swing the robot toward 0 degrees as the path starts. It is left out (the start rotation comes from the path's starting rotation), for backup paths and for paths with regions that have a starting rotation.

## Setup notes

- `ReactivePathing.configure(...)` also sets up AutoBuilder's pathfinding, so `AutoBuilder.pathfindToPose(...)` and `AutoBuilder.pathfindThenFollowPath(...)` keep working next to it. `AutoBuilder.pathfindThenFollowPath(...)` drives to the path's start, stops, then drives the path with its regions.
- If `configure(...)` wasn't called or failed (for example the robot config in PathPlanner settings couldn't be loaded), the button commands (`pathfindToPose`, `pickUpClosestGamePiece`, ...) report an error and do nothing instead of crashing `RobotContainer`.

## Build and test

```
./gradlew build
```

The tests include whole autos run on a simulated robot (`SimulatedAutoTest.java`): waiting, diverting, picking up and going back to the path, using PathplannerLib's real path follower.
