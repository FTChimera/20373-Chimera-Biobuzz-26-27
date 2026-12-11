package org.firstinspires.ftc.teamcode.util.game;

import androidx.annotation.NonNull;

import com.pedropathing.api.Paths;
import com.rmsftc.utils.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.CompoundCurve;
import com.pedropathing.paths.curves.Curve;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.util.poses.PoseFactory;
import org.firstinspires.ftc.teamcode.planners.CommonKt;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.ParkPosition;
import com.rmsftc.utils.AllianceColor;
import org.locationtech.jts.geom.Coordinate;
import org.locationtech.jts.geom.Geometry;
import org.locationtech.jts.geom.GeometryFactory;
import org.locationtech.jts.geom.Point;
import org.locationtech.jts.geom.Polygon;
import org.locationtech.jts.operation.buffer.BufferOp;
import org.locationtech.jts.operation.distance.DistanceOp;
import org.locationtech.jts.operation.buffer.BufferParameters;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

public class Field {
    public static class NoRouteException extends IllegalStateException {
        public NoRouteException(String message) {
            super(message);
        }
    }

    public enum HiveState {
        TIPPED,
        UNTIPPED;

        public Pose goalPose(@NonNull AllianceColor allianceColor) {
            // Representative coordinate positions for the Red and Blue alliance target zones
            if (allianceColor.isRed()) {
                if (this == TIPPED) {
                    return Constants.FieldPoses.redTippedHiveGoal();
                } else {
                    return Constants.FieldPoses.redUntippedHiveGoal();
                }
            }
            if (allianceColor.isBlue()) {
                if (this == TIPPED) {
                    return Constants.FieldPoses.blueTippedHiveGoal();
                } else {
                    return Constants.FieldPoses.blueUntippedHiveGoal();
                }
            }
            return Pose.zero();
        }
    }

    private HiveState hiveState;
    public static final GeometryFactory geometryFactory = new GeometryFactory();
    public static final AStarPathfinder pathfinder = new AStarPathfinder();
    public Polygon loadingZone;
    private Geometry obstacles;
    private Geometry flowerObstacles;

    // Defined loading zones using 24x24 inch floor tiles corners on standard 141.5x141.5 field layout
    public static final Coordinate[] RED_LOADING_ZONE = Constants.FieldCoordinates.redLoadingZone();
    public static final Coordinate[] BLUE_LOADING_ZONE = Constants.FieldCoordinates.blueLoadingZone();

    public double botWidth, botLength;

    public Field(AllianceColor color, double botWidth, double botLength) {
        hiveState = HiveState.UNTIPPED;
        this.botLength = botLength;
        this.botWidth = botWidth;

        loadingZone = color.isRed() ?
                geometryFactory.createPolygon(RED_LOADING_ZONE) :
                geometryFactory.createPolygon(BLUE_LOADING_ZONE);

        // Model static obstacles on the field (e.g., Hive structure bases modeled as rectangles)
        Polygon hiveBase1 = geometryFactory.createPolygon(Constants.FieldCoordinates.westHiveBase());
        Polygon hiveBase2 = geometryFactory.createPolygon(Constants.FieldCoordinates.eastHiveBase());
        obstacles = hiveBase1.union(hiveBase2);
        // FLAGGED CHANGE: FLOWER footprints, flush against the perimeter walls.
        // Kept separate from `obstacles`: the safety-radius buffer applies to the
        // hive only, so flowers join the forbidden space RAW (see the
        // forbidden-space line in transitWaypoints).
        Polygon flowerWest = geometryFactory.createPolygon(Constants.FieldCoordinates.westFlower());
        Polygon flowerNorth = geometryFactory.createPolygon(Constants.FieldCoordinates.northFlower());
        Polygon flowerEast = geometryFactory.createPolygon(Constants.FieldCoordinates.eastFlower());
        Polygon flowerSouth = geometryFactory.createPolygon(Constants.FieldCoordinates.southFlower());
        flowerObstacles = flowerWest.union(flowerNorth).union(flowerEast).union(flowerSouth);
    }

    public void setHiveState(HiveState set) {
        this.hiveState = set;
    }

    public HiveState getHiveState() {
        return hiveState;
    }

    public double getClosestLoadingZoneDistanceToRobot(Pose robotPose) {
        return loadingZone.distance(geometryFactory.createPoint(new Coordinate(robotPose.x(), robotPose.y())));
    }

    public boolean isRobotOverlappingLoadingZone(Pose robotPose) {
        return loadingZone.intersects(createRobotGeom(robotPose));
    }

    public Geometry createRobotGeom(Pose robotPose) {
        double halfLength = botLength / 2;
        double halfWidth = botWidth / 2;
        return geometryFactory.createPolygon(new Coordinate[]{
                new Coordinate(robotPose.x() - halfLength, robotPose.y() - halfWidth),
                new Coordinate(robotPose.x() + halfLength, robotPose.y() - halfWidth),
                new Coordinate(robotPose.x() + halfLength, robotPose.y() + halfWidth),
                new Coordinate(robotPose.x() - halfLength, robotPose.y() + halfWidth),
                new Coordinate(robotPose.x() - halfLength, robotPose.y() - halfWidth)
        });
    }

    /**
     * @deprecated The park target is now a selected pose, not the closest
     * point on the zone boundary: use
     * {@link Constants.ParkPoses#poseFor(org.firstinspires.ftc.teamcode.planners.ParkPosition, AllianceColor)}
     * for the target and {@link #generateTransitPath(Pose, Pose)} for the
     * collision-checked route to it. Kept (unchanged) so the old
     * closest-boundary behaviour stays available; no production code
     * calls it anymore.
     */
    @Deprecated
    public Path generatePathToLoadingZoneShortest(Pose robotPose, double innerVal) {
        if (isRobotOverlappingLoadingZone(robotPose)) {
            throw new NoRouteException("Robot already overlaps the loading zone; no park path is required");
        }
        // Park target: aim the robot CENTER at a point inside the zone. The
        // old target (closest body point moved innerVal past the boundary
        // along the approach direction) left most of the robot outside the
        // zone on diagonal approaches, because the body trails back along
        // the approach diagonal. Now: from the closest boundary point, move
        // toward the zone centroid by innerVal plus the body's extent along
        // that direction, so the leading face ends innerVal inside the
        // boundary; clamp the center so the body never targets through a
        // field wall.
        Coordinate closestPtOnLoadingZone = DistanceOp.nearestPoints(
                loadingZone, geometryFactory.createPoint(new Coordinate(robotPose.x(), robotPose.y())))[0];
        Coordinate centroid = loadingZone.getCentroid().getCoordinate();
        double inwardX = centroid.x - closestPtOnLoadingZone.x;
        double inwardY = centroid.y - closestPtOnLoadingZone.y;
        double inwardLen = Math.hypot(inwardX, inwardY);
        if (inwardLen < 1e-9) {
            // Closest point is the centroid (robot center inside the zone):
            // fall back to the direction from the robot to that point.
            inwardX = closestPtOnLoadingZone.x - robotPose.x();
            inwardY = closestPtOnLoadingZone.y - robotPose.y();
            inwardLen = Math.hypot(inwardX, inwardY);
        }
        double targetX = closestPtOnLoadingZone.x;
        double targetY = closestPtOnLoadingZone.y;
        if (inwardLen >= 1e-9) {
            double dirX = inwardX / inwardLen;
            double dirY = inwardY / inwardLen;
            // Extent of the (axis-aligned) robot rectangle along the inward
            // direction: how far the leading face is from the center.
            double halfExtent = (botLength / 2.0) * Math.abs(dirX) + (botWidth / 2.0) * Math.abs(dirY);
            double dist = Math.min(innerVal + halfExtent, inwardLen);
            targetX += dirX * dist;
            targetY += dirY * dist;
        }
        // Keep the whole body on the field: the center stays half a robot
        // from each wall (the red zone is against the west/north walls).
        targetX = Math.max(botLength / 2.0, Math.min(Constants.Field.SIZE_IN - botLength / 2.0, targetX));
        targetY = Math.max(botWidth / 2.0, Math.min(Constants.Field.SIZE_IN - botWidth / 2.0, targetY));
        Pose aLittleInwardPose = PoseFactory.of(targetX, targetY, 0);

        // Convert Pedro Pathing Poses
        Pose startPose = PoseFactory.of(robotPose.x(), robotPose.y(), robotPose.heading());
        Pose endPose = PoseFactory.of(aLittleInwardPose.x(), aLittleInwardPose.y(), aLittleInwardPose.heading());

        return generateTransitPath(startPose, endPose);
    }

    /** Collision-checked transit with clearance for the body at every heading. */
    public Path generateTransitPath(Pose startPose, Pose endPose) {
        return transitPath(transitWaypoints(startPose, endPose));
    }

    private List<Pose> transitWaypoints(Pose startPose, Pose endPose) {
        double radius = Math.hypot(botLength, botWidth) / 2.0 + Constants.Field.TRANSIT_CLEARANCE_INCHES;
        BufferParameters parameters = new BufferParameters();
        parameters.setJoinStyle(BufferParameters.JOIN_MITRE);
        Geometry forbidden = BufferOp.bufferOp(obstacles, radius, parameters)
                .union(flowerObstacles.buffer(radius));
        Pose insetStart = insetForTurning(startPose, radius);
        Pose insetEnd = insetForTurning(endPose, radius);
        List<Pose> poses = pathfinder.findPath(insetStart, insetEnd, forbidden);
        if (poses.size() < 2) {
            throw new NoRouteException("No body-clear transit route from " + startPose + " to " + endPose);
        }
        if (startPose.distance(insetStart) > 1e-6) poses.add(0, Pose.fromPedro(startPose));
        if (endPose.distance(insetEnd) > 1e-6) poses.add(Pose.fromPedro(endPose));
        return poses;
    }

    private static Pose insetForTurning(Pose pose, double radius) {
        return new Pose(Math.max(radius, Math.min(Constants.Field.SIZE_IN - radius, pose.x())),
                Math.max(radius, Math.min(Constants.Field.SIZE_IN - radius, pose.y())), pose.heading());
    }

    /**
     * Single path through the transit waypoints: ONE AtomicPath over a
     * CompoundCurve of the straight line-of-sight legs. The PathTracker
     * therefore sees exactly one segment, so Foresight measures remaining
     * distance to the FINAL endpoint only and decelerates once, globally.
     * The old per-leg chain ({@code Paths.path} of one {@code
     * Paths.line(...).linear(...)} per leg) made Foresight brake at the
     * end of every leg, because its remaining distance is measured within
     * the current segment's curve only.
     *
     * <p>Heading is tangential, not per-leg linear: {@code
     * CommonKt.reversingTangent} follows the current leg's tangent until
     * 0.7 completion, blends to the end heading by 0.9, then holds it —
     * and drives backward instead of spinning when the initial tangent
     * points more than 90 degrees away from the start heading. The end
     * heading is the final leg's approach direction rounded to the nearest
     * cardinal, set here (not the start-to-end chord, which disagrees with
     * the final approach whenever the route bends). Tangential on a
     * polyline means the heading target steps at each corner, where the
     * direction of travel changes; that is the same behavior as Pedro's
     * own {@code Interpolator.tangent} on a chain.
     *
     * <p>Why lines, not the Dijkstra-era {@code Paths.through} Bezier: a
     * single Bezier fitted through the A* waypoints oscillates far off
     * the verified legs (measured 6.5-27.1 in on the park routes — the
     * degree-(n-1) curve through 4-5 waypoints), driving the body into
     * flowers and through field walls in FieldTransitTest. The
     * CompoundCurve of lines IS the verified polyline (zero deviation),
     * so the A* line-of-sight guarantee carries over unchanged.
     */
    private static Path transitPath(List<Pose> poses) {
        if (poses.size() >= 2) {
            Pose prev = poses.get(poses.size() - 2);
            Pose end = poses.get(poses.size() - 1);
            end.setHeading(roundToCardinal(Math.atan2(end.y() - prev.y(), end.x() - prev.x())));
        }
        List<Curve> legs = new ArrayList<>(poses.size() - 1);
        for (int i = 0; i < poses.size() - 1; i++) {
            legs.add(Paths.line(poses.get(i), poses.get(i + 1)).curve);
        }
        Interpolator tangent = CommonKt.reversingTangent(
                poses.get(0).heading(), poses.get(poses.size() - 1).heading(),
                Constants.Values.fastInterpolationStartTValue,
                Constants.Values.fastInterpolationEndTValue);
        return Paths.path(new CompoundCurve(legs)).heading(tangent);
    }

    /** Rounds a heading in radians to the nearest cardinal, returned in [0, 2*PI). */
    private static double roundToCardinal(double headingRad) {
        double deg = Math.toDegrees(headingRad) % 360.0;
        if (deg < 0) deg += 360.0;
        double rounded = Math.round(deg / 90.0) * 90.0 % 360.0;
        return Math.toRadians(rounded);
    }

    /*
    public Path generatePathToLoadingZoneShortest(Pose2d robotPose, double innerVal) {
        Coordinate closestPtOnLoadingZone = DistanceOp.nearestPoints(loadingZone, createRobotGeom(robotPose))[0];
        double theta = Vector2D.cartesian(closestPtOnLoadingZone.x - robotPose.x, closestPtOnLoadingZone.y - robotPose.y).theta();
        Vector2D inwards = Vector2D.polar(innerVal, theta);
        Pose2d aLittleInwardPose = PoseFactory.of(closestPtOnLoadingZone).plus(inwards.toPose());

        Interpolator closestTangent = CommonKt.fastInterpolation(robotPose, aLittleInwardPose);

        // Convert Pedro Pathing Poses
        Pose startPose = new Pose(robotPose.x, robotPose.y, robotPose.heading);
        Pose endPose = new Pose(aLittleInwardPose.x, aLittleInwardPose.y, aLittleInwardPose.heading);

        // Inflate obstacles by the robot's physical boundaries (half-diagonal dimension acting as radius safety buffer)
        double safetyRadius = Math.hypot(botLength, botWidth) / 2.0 + 1.5;
        BufferParameters bufParams = new BufferParameters();
        bufParams.setJoinStyle(BufferParameters.JOIN_MITRE);
        Geometry forbiddenSpace = BufferOp.bufferOp(obstacles, safetyRadius, bufParams);

        // Check if direct line-of-sight intersects forbidden space boundaries
        Coordinate[] lineCoords = new Coordinate[]{ robotPose.toCoordinate(), aLittleInwardPose.toCoordinate() };
        Geometry travelLine = geometryFactory.createLineString(lineCoords);

        if (travelLine.intersects(forbiddenSpace)) {
            // Pull the centroid of the intersection space to compute a safe bypass control point
            Geometry intersection = travelLine.intersection(forbiddenSpace);
            Coordinate center = intersection.getCentroid().getCoordinate();

            // Push the control point outward normal to the obstruction direction
            double pushAmp = safetyRadius * 1.3;
            double normalTheta = theta + Math.PI / 2.0;
            Pose controlPose = new Pose(center.x + pushAmp * Math.cos(normalTheta), center.y + pushAmp * Math.sin(normalTheta));

            // Return a curved Bezier Path to dodge the environment hazards safely
            return Paths.curve(startPose, controlPose, endPose).heading(closestTangent);
        }

        // Return a straight line path if the line-of-sight trajectory remains unobstructed
        return Paths.line(startPose, endPose).heading(closestTangent);
    }
     */
}
