package com.mercury1089.reactivepathing;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.Waypoint;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import java.io.File;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.json.simple.JSONArray;
import org.json.simple.JSONObject;
import org.json.simple.parser.JSONParser;

/** One region drawn on a path in the app: a stretch of path to watch, and what to do there. */
// The app saves regions inside the .path file under "obstacleRegions". This file reads them back.
// startPos/endPos use PathPlanner's waypoint counting: 0 = first waypoint, 1.5 = halfway between
// the 2nd and 3rd, etc.
public class Region {
    /** What makes the region react */
    public enum Trigger {
        ROBOT,
        GAME_PIECE
    }

    /** Which robots count, for robot regions */
    public enum Team {
        ANY,
        OPPONENT,
        TEAMMATE
    }

    /** What to do when it reacts */
    public enum Action {
        CONTINUE,
        DIVERT
    }

    static final double NO_ZONE_PIECE_DISTANCE = 2.0; // no orange zone drawn? then any piece within 2 m counts

    private static final Map<String, JSONObject> fileCache = new HashMap<>(); // so each file only gets read once

    // everything the app saved for this region

    final double startPos;
    final double endPos;
    final Trigger trigger;
    final Team team;
    final double waitSeconds;
    final Action action;
    final PathPlannerPath divertPath;
    final List<Translation2d> pickupZone;

    Region(double startPos, double endPos, Trigger trigger, Team team, double waitSeconds, Action action, PathPlannerPath divertPath,
            List<Translation2d> pickupZone) {
        this.startPos = startPos;
        this.endPos = endPos;
        this.trigger = trigger;
        this.team = team;
        this.waitSeconds = waitSeconds;
        this.action = action;
        this.divertPath = divertPath;
        this.pickupZone = pickupZone;
    }

    // is this spot on the path inside the region?
    boolean contains(double pos) {
        return pos >= startPos && pos <= endPos;
    }

    // all the regions on a path (empty if it has none)
    static List<Region> forPath(PathPlannerPath path) {
        JSONObject json = readPathFile(path.name);
        if (json == null) {
            return new ArrayList<>();
        }
        try {
            List<Region> regions = fromJson(json);
            // the auto might use this path mirrored, so mirror the regions to match
            if (isMirrored(path, json)) {
                regions = mirror(regions);
            }
            return regions;
        } catch (Exception e) {
            DriverStation.reportWarning("Reactive Pathing: could not read the regions of " + path.name + ": " + e, false);
            return new ArrayList<>();
        }
    }

    // reads deploy/pathplanner/paths/<name>.path
    private static JSONObject readPathFile(String pathName) {
        if (fileCache.containsKey(pathName)) {
            return fileCache.get(pathName);
        }
        JSONObject json = null;
        File file = new File(Filesystem.getDeployDirectory(), "pathplanner/paths/" + pathName + ".path");
        try {
            json = (JSONObject) new JSONParser().parse(Files.readString(file.toPath()));
        } catch (Exception e) {
            DriverStation.reportWarning("Reactive Pathing: could not read " + file + ": " + e, false);
        }
        fileCache.put(pathName, json);
        return json;
    }

    // turns the saved JSON into Region objects. anything missing gets a normal default
    static List<Region> fromJson(JSONObject pathJson) {
        List<Region> regions = new ArrayList<>();
        for (Object item : listOf(pathJson.get("obstacleRegions"))) {
            JSONObject json = (JSONObject) item;

            Trigger trigger = Trigger.ROBOT;
            if ("gamePiece".equals(json.get("trigger"))) {
                trigger = Trigger.GAME_PIECE;
            }

            Team team = Team.ANY;
            if ("opponent".equals(json.get("obstacleTeam"))) {
                team = Team.OPPONENT;
            } else if ("teammate".equals(json.get("obstacleTeam"))) {
                team = Team.TEAMMATE;
            }

            Action action = Action.CONTINUE;
            if ("divert".equals(json.get("action"))) {
                action = Action.DIVERT;
            }

            double waitSeconds = 0;
            if (json.get("blockTimeoutSec") != null) {
                waitSeconds = number(json.get("blockTimeoutSec"));
            }

            PathPlannerPath divertPath = null;
            if (json.get("divertPath") != null) {
                divertPath = pathFromJson((JSONObject) json.get("divertPath"));
            }

            List<Translation2d> zone = new ArrayList<>();
            for (Object corner : listOf(json.get("pickupZone"))) {
                zone.add(point((JSONObject) corner));
            }

            regions.add(new Region(number(json.get("startPos")), number(json.get("endPos")), trigger, team, waitSeconds, action, divertPath, zone));
        }
        return regions;
    }

    // backup paths are saved right inside the region, so we build a path from that JSON.
    // (PathPlanner only has hotReload for this, so we make a dummy path and reload it)
    static PathPlannerPath pathFromJson(JSONObject json) {
        List<Waypoint> waypoints = PathPlannerPath.waypointsFromPoses(new Pose2d(), new Pose2d(1, 0, Rotation2d.kZero));
        PathPlannerPath path = new PathPlannerPath(waypoints, new PathConstraints(1, 1, 1, 1), null, new GoalEndState(0, Rotation2d.kZero));
        path.hotReload(json);
        return path;
    }

    // true if the path in the auto is the file's path flipped top-to-bottom
    static boolean isMirrored(PathPlannerPath path, JSONObject pathJson) {
        JSONArray waypointsInFile = listOf(pathJson.get("waypoints"));
        if (waypointsInFile.size() != path.getWaypoints().size()) {
            return false;
        }
        boolean allSame = true;
        boolean allMirrored = true;
        for (int i = 0; i < waypointsInFile.size(); i++) {
            JSONObject waypoint = (JSONObject) waypointsInFile.get(i);
            Translation2d inFile = point((JSONObject) waypoint.get("anchor"));
            Translation2d inPath = path.getWaypoints().get(i).anchor();
            if (inPath.getDistance(inFile) > 1e-6) {
                allSame = false;
            }
            if (inPath.getDistance(PathTools.mirror(inFile)) > 1e-6) {
                allMirrored = false;
            }
        }
        return allMirrored && !allSame;
    }

    // flips the zones and backup paths top-to-bottom
    static List<Region> mirror(List<Region> regions) {
        List<Region> mirrored = new ArrayList<>();
        for (Region region : regions) {
            List<Translation2d> zone = new ArrayList<>();
            for (Translation2d corner : region.pickupZone) {
                zone.add(PathTools.mirror(corner));
            }
            PathPlannerPath divert = region.divertPath;
            if (divert != null) {
                divert = divert.mirrorPath();
            }
            mirrored.add(new Region(region.startPos, region.endPos, region.trigger, region.team, region.waitSeconds, region.action, divert, zone));
        }
        return mirrored;
    }

    // little JSON helpers
    private static Translation2d point(JSONObject json) {
        return new Translation2d(number(json.get("x")), number(json.get("y")));
    }

    private static double number(Object value) {
        return ((Number) value).doubleValue();
    }

    private static JSONArray listOf(Object value) {
        if (value instanceof JSONArray) {
            return (JSONArray) value;
        }
        return new JSONArray();
    }
}
