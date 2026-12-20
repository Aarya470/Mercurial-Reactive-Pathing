package com.mercury1089.reactivepathing;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathfindThenFollowPath;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj2.command.Command;
import java.io.File;
import java.nio.file.Files;
import org.json.simple.JSONObject;
import org.json.simple.parser.JSONParser;
import org.junit.jupiter.api.Test;

/** Second review: hot reload, AutoBuilder's other builders. */
public class Review2HotReloadTest extends SimulatedRobotTest {

    static String pathJson(double endY, double maxVelocity, String regions) {
        return """
                {"version": "2025.0",
                  "waypoints": [
                    {"anchor": {"x": 2.0, "y": 4.0}, "prevControl": null, "nextControl": {"x": 4.0, "y": 4.0}, "isLocked": false, "linkedName": null},
                    {"anchor": {"x": 8.0, "y": ENDY}, "prevControl": {"x": 6.0, "y": ENDY}, "nextControl": null, "isLocked": false, "linkedName": null}],
                  "rotationTargets": [], "constraintZones": [], "pointTowardsZones": [], "eventMarkers": [],
                  "obstacleRegions": REGIONS,
                  "globalConstraints": {"maxVelocity": MAXV, "maxAcceleration": 2, "maxAngularVelocity": 540,
                                        "maxAngularAcceleration": 720, "nominalVoltage": 12.0, "unlimited": false},
                  "goalEndState": {"velocity": 0, "rotation": 0.0}, "reversed": false, "folder": null,
                  "idealStartingState": {"velocity": 0, "rotation": 0.0}, "useDefaultConstraints": false}
                """.replace("ENDY", String.valueOf(endY)).replace("MAXV", String.valueOf(maxVelocity)).replace("REGIONS", regions);
    }

    static JSONObject parse(String text) throws Exception {
        return (JSONObject) new JSONParser().parse(text);
    }

    // the speed cap is worked out when the command is built. PathPlanner's path hot reload changes
    // the path object in place (PathPlannerPath.hotReload) and FollowPathCommand regenerates the
    // trajectory from it in initialize(), but the cap stays at the old speed
    @Test
    public void review2HotReloadedFasterPathIsNotHeldToItsOldSpeed() throws Exception {
        PathPlannerPath path = Region.pathFromJson(parse(pathJson(4.0, 1.0, "[]")));
        path.name = "test";
        Command follow = ReactivePathing.followPath(path);
        path.hotReload(parse(pathJson(4.0, 3.0, "[]"))); // the team speeds it up from the app
        double time = run(follow, 20);
        assertTrue(drive.pose.getX() > 7.75, "hot-reloaded 3 m/s path ended at x=" + drive.pose.getX() + " after " + time + " s");
    }

    // a path edited by hot reload no longer matches the deploy file (Region.fileCache reads it
    // once), so a mirrored auto's regions are not mirrored any more
    @Test
    public void review2MirroredAutoAfterHotReloadStillMirrorsItsRegions() throws Exception {
        JSONObject deployFile = parse(pathJson(4.0, 2.0, "[]"));
        PathPlannerPath loaded = Region.pathFromJson(deployFile);
        loaded.name = "test";
        loaded.hotReload(parse(pathJson(4.5, 2.0, "[]"))); // end point dragged 0.5 m in the app
        assertTrue(Region.isMirrored(loaded.mirrorPath(), deployFile, () -> loaded), "mirrored auto's regions not mirrored after hot reload");
    }

    // before this fix AutoBuilder.pathfindThenFollowPath threw (pathfinding not configured). now it
    // works, but builds PathPlanner's PathfindThenFollowPath with a plain FollowPathCommand: the
    // regions of the path are silently ignored, and there is no speed cap
    @Test
    public void review2AutoBuilderPathfindThenFollowPathKeepsTheRegions() throws Exception {
        String name = "Review2Regions";
        File dir = new File(Filesystem.getDeployDirectory(), "pathplanner/paths");
        dir.mkdirs();
        File file = new File(dir, name + ".path");
        Files.writeString(file.toPath(), pathJson(4.0, 2.0,
                "[{\"startPos\": 0.3, \"endPos\": 0.5, \"trigger\": \"robot\", \"action\": \"continue\", \"blockTimeoutSec\": 2.0}]"));
        try {
            PathPlannerPath path = PathPlannerPath.fromPathFile(name);
            assertTrue(AutoBuilder.followPath(path) instanceof ReactivePathCommand, "sanity: followPath uses ours");
            Command viaAutoBuilder = AutoBuilder.pathfindThenFollowPath(path, new PathConstraints(2, 2, 6, 6));
            assertFalse(viaAutoBuilder instanceof PathfindThenFollowPath, "AutoBuilder.pathfindThenFollowPath dropped the path's regions");
        } finally {
            file.delete();
        }
    }
}
