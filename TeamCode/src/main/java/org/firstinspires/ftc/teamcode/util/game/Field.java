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
import org.locationtech.jts.geom.Envelope;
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

    // Transit forbidden geometry + A* blocked cells, built lazily once and
    // reused by every transit/parking search on this Field. The geometry
    // depends only on the fixed obstacle set and the inflation radius
    // (body half-diagonal + clearance); alliance and hive state never enter
    // it. botWidth/botLength are public, so the radius is the cache key:
    // a dimension change rebuilds. Rebuilding per call cost tens of ms on
    // the loop thread (buffer/union geometry + 576 JTS contains tests),
    // paid twice a second by the endgame park estimate.
    private Geometry cachedForbidden;
    private boolean[][] cachedBlockedCells;
    private double cachedForbiddenRadius = Double.NaN;
    private int forbiddenBuildCount;

    // Defined loading zones using 24x24 inch floor tiles corners on standard 141.5x141.5 field layout
    public static final Coordinate[] RED_LOADING_ZONE = Constants.FieldCoordinates.redLoadingZone();
    public static final Coordinate[] BLUE_LOADING_ZONE = Constants.FieldCoordinates.blueLoadingZone();

    public double botWidth, botLength;
    private final boolean redAlliance;

    public Field(AllianceColor color, double botWidth, double botLength) {
        hiveState = HiveState.UNTIPPED;
        this.botLength = botLength;
        this.botWidth = botWidth;
        this.redAlliance = color.isRed();

        loadingZone = color.isRed() ?
                geometryFactory.createPolygon(RED_LOADING_ZONE) :
                geometryFactory.createPolygon(BLUE_LOADING_ZONE);

        // Model static obstacles on the field (e.g., Hive structure bases modeled as rectangles)
        Polygon hiveBase1 = geometryFactory.createPolygon(Constants.FieldCoordinates.westHiveBase());
        Polygon hiveBase2 = geometryFactory.createPolygon(Constants.FieldCoordinates.eastHiveBase());
        obstacles = hiveBase1.union(hiveBase2);
        // Perimeter flowers are inflated along with the hive bases during transit planning.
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
        double cos = Math.cos(robotPose.heading());
        double sin = Math.sin(robotPose.heading());
        double[][] offsets = {{-halfLength, -halfWidth}, {halfLength, -halfWidth},
                {halfLength, halfWidth}, {-halfLength, halfWidth}};
        Coordinate[] corners = new Coordinate[5];
        for (int i = 0; i < offsets.length; i++) {
            double x = offsets[i][0];
            double y = offsets[i][1];
            corners[i] = new Coordinate(robotPose.x() + x * cos - y * sin,
                    robotPose.y() + x * sin + y * cos);
        }
        corners[4] = new Coordinate(corners[0]);
        return geometryFactory.createPolygon(corners);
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

    /** Body-clear transit retaining the legacy tangential/cardinal heading policy. */
    public Path generateTransitPath(Pose startPose, Pose endPose) {
        double radius = Math.hypot(botLength, botWidth) / 2.0 + Constants.Field.TRANSIT_CLEARANCE_INCHES;
        return transitPath(transitWaypoints(startPose, endPose, radius), radius, false);
    }

    /** Parking also preserves the exact target heading through the final wall approach. */
    public Path generateParkingPath(Pose startPose, Pose endPose) {
        requireLegalBody(startPose, false);
        requireLegalBody(endPose, true);
        double error = endPose.heading() - startPose.heading();
        if (startPose.distance(endPose) > 1e-6
                && Math.abs(Math.atan2(Math.sin(error), Math.cos(error)))
                <= Math.toRadians(Constants.Robot.Park.ARRIVAL_HEADING_TOLERANCE_DEG)) {
            Geometry approach = connectorSweep(startPose, endPose, endPose.heading());
            if (insideField(approach.getEnvelopeInternal()) && hasObstacleClearance(approach)) {
                return Paths.line(startPose, endPose).constant(endPose.heading());
            }
        }
        double radius = Math.hypot(botLength, botWidth) / 2.0 + Constants.Field.TRANSIT_CLEARANCE_INCHES;
        try {
            return transitPath(transitWaypoints(startPose, endPose, radius), radius, true);
        } catch (NoRouteException noDirectRoute) {
            // The exact start can be body-legal yet inside the
            // inflated forbidden space (within ~13 in of a flower
            // or hive base: west flower pose, switch corridor,
            // crossed-path samples), where A* refuses to start at
            // all and every park retry failed identically (auto
            // review e9d0485, finding 2). Route out via the
            // nearest shoot pose / staging pose / free cell first.
            return parkingEscapePath(startPose, endPose, radius, noDirectRoute);
        }
    }

    /**
     * Escape routing for a park start inside the inflated
     * forbidden space: one straight, body-clear connector leg
     * (heading held, checked as a swept body with clearance) to
     * a staging pose outside the forbidden space, then the
     * normal A* parking route from there, as one path. Candidates
     * are the shoot poses, the corridor/flower staging poses and
     * the free A* cell centers within {@link #ESCAPE_CELL_RADIUS_IN}
     * of the start, tried in order of the detour they imply
     * (start-to-candidate plus candidate-to-target straight
     * lines), so the escape heads toward the park pose. Ordering
     * named poses by distance from the start alone picked the
     * south corridor waypoint from the west flower: a 161 in
     * out-and-back route (east to x=56, then back west and north)
     * that the 5.7 s endgame could not finish, so the robot still
     * ended unparked in the corridor. Rethrows the original
     * failure when no candidate works (e.g. the body itself
     * intersects an obstacle, which requireLegalBody already
     * rejected before this point).
     */
    private Path parkingEscapePath(Pose startPose, Pose endPose, double radius,
                                   NoRouteException originalFailure) {
        Geometry forbidden = forbiddenGeometry(radius);
        List<Pose> candidates = new ArrayList<>(Arrays.asList(
                Constants.ShootPoses.garden,
                Constants.ShootPoses.loading,
                Constants.PathPoses.underHiveNorth,
                Constants.PathPoses.underHiveSouth,
                Constants.PathPoses.westFlowerToLoading,
                Constants.PathPoses.partnerApproach,
                Constants.PathPoses.northFlowerToGarden));
        // Free cell centers near the start: the A* grid's own
        // staging for a short escape (long escapes are the named
        // poses' job, and bounding the radius bounds the tries).
        // Only cells whose body stays on the alliance's own half:
        // the nearest free cell from the switch corridor can sit
        // past the midline.
        boolean[][] blocked = blockedCells(radius);
        double cell = Constants.Field.AStar.CELL_SIZE_IN;
        double midline = Constants.Field.SIZE_IN / 2.0;
        double halfBody = Math.max(botLength, botWidth) / 2.0;
        for (int col = 0; col < Constants.Field.AStar.CELLS_PER_SIDE; col++) {
            double x = (col + 0.5) * cell;
            if (redAlliance ? x + halfBody > midline : x - halfBody < midline) continue;
            for (int row = 0; row < Constants.Field.AStar.CELLS_PER_SIDE; row++) {
                if (blocked[col][row]) continue;
                Pose free = new Pose(x, (row + 0.5) * cell, startPose.heading());
                if (startPose.distance(free) > ESCAPE_CELL_RADIUS_IN) continue;
                candidates.add(free);
            }
        }
        candidates.sort((a, b) -> Double.compare(
                escapeDetourIn(startPose, a, endPose),
                escapeDetourIn(startPose, b, endPose)));
        Path escaped = escapeVia(startPose, endPose, radius, forbidden, candidates);
        if (escaped != null) return escaped;
        throw originalFailure;
    }

    /**
     * Free-cell escape candidates are limited to this distance from
     * the start (about four A* cells), which also bounds the tries
     * per park build: each is a swept-body connector check plus an
     * A* search, and the park retry and the endgame estimate both
     * rebuild the route twice a second inside the control loop.
     */
    private static final double ESCAPE_CELL_RADIUS_IN = 24.0;

    /** Straight-line length of the start -> candidate -> target detour. Pure. */
    static double escapeDetourIn(Pose start, Pose candidate, Pose end) {
        return start.distance(candidate) + candidate.distance(end);
    }

    /** First candidate that yields a full escape+park path, or null. */
    private Path escapeVia(Pose startPose, Pose endPose, double radius,
                           Geometry forbidden, List<Pose> candidates) {
        for (Pose candidate : candidates) {
            if (startPose.distance(candidate) <= 1e-6) continue;
            if (forbidden.contains(geometryFactory.createPoint(
                    new Coordinate(candidate.x(), candidate.y())))) continue;
            // Escape leg holds the start heading, so its swept
            // body is exactly the connector check.
            if (!isClearConnector(startPose, candidate, startPose.heading())) continue;
            try {
                Pose staging = new Pose(candidate.x(), candidate.y(), startPose.heading());
                List<Pose> rest = transitWaypoints(staging, endPose, radius);
                List<Pose> poses = new ArrayList<>();
                poses.add(Pose.fromPedro(startPose));
                poses.addAll(rest);
                // Heading-held departure legs: the escape leg, plus
                // the staging pose's own wall-departure leg when it
                // sits inside the turning inset.
                int departureLegs = 1 + (rest.size() > 1
                        && staging.distance(insetForTurning(staging, radius)) > 1e-6
                        ? 1 : 0);
                return transitPath(poses, radius, true, departureLegs);
            } catch (NoRouteException candidateFailed) {
                // Try the next staging pose.
            }
        }
        return null;
    }

    /** A near-wall reversal must move clear and turn before returning along the same line. */
    public Pose parkingStagingPose(Pose startPose, Pose endPose) {
        double radius = Math.hypot(botLength, botWidth) / 2.0 + Constants.Field.TRANSIT_CLEARANCE_INCHES;
        Pose staging = insetForTurning(startPose, radius);
        if (startPose.distance(staging) <= 1e-6
                || staging.distance(insetForTurning(endPose, radius))
                > Constants.Field.AStar.CELL_SIZE_IN) return null;
        requireLegalBody(startPose, false);
        requireLegalBody(endPose, true);
        try {
            requireLegalBody(staging, true);
            requireClearConnector(startPose, staging, startPose.heading());
        } catch (NoRouteException stagingNotClear) {
            // No staging maneuver from here; the caller falls
            // through to generateParkingPath, whose escape routing
            // handles starts the staging pose cannot clear.
            return null;
        }
        return staging;
    }

    /**
     * Forbidden geometry for transit at {@code radius}, cached per Field
     * instance (see the cache fields). Synchronized so a first build from
     * any thread publishes a complete geometry + blocked-cell pair; the
     * searches themselves run on the caller's thread as before.
     */
    private synchronized Geometry forbiddenGeometry(double radius) {
        if (cachedForbidden == null || radius != cachedForbiddenRadius) {
            BufferParameters parameters = new BufferParameters();
            parameters.setJoinStyle(BufferParameters.JOIN_MITRE);
            Geometry walls = geometryFactory.toGeometry(new Envelope(0, Constants.Field.SIZE_IN, 0, Constants.Field.SIZE_IN))
                    .difference(geometryFactory.toGeometry(new Envelope(radius,
                            Constants.Field.SIZE_IN - radius, radius, Constants.Field.SIZE_IN - radius)));
            cachedForbidden = BufferOp.bufferOp(obstacles, radius, parameters)
                    .union(flowerObstacles.buffer(radius)).union(walls);
            cachedBlockedCells = pathfinder.computeBlockedCells(cachedForbidden);
            cachedForbiddenRadius = radius;
            forbiddenBuildCount++;
        }
        return cachedForbidden;
    }

    /** Blocked cells matching {@link #forbiddenGeometry(double)}; builds the cache if needed. */
    private synchronized boolean[][] blockedCells(double radius) {
        forbiddenGeometry(radius);
        return cachedBlockedCells;
    }

    /** Times the transit cache was (re)built; for tests. */
    int forbiddenBuildCount() {
        return forbiddenBuildCount;
    }

    private List<Pose> transitWaypoints(Pose startPose, Pose endPose, double radius) {
        requireLegalBody(startPose, false);
        requireLegalBody(endPose, false);
        Geometry forbidden = forbiddenGeometry(radius);
        Pose insetStart = insetForTurning(startPose, radius);
        Pose insetEnd = insetForTurning(endPose, radius);
        List<Pose> poses = pathfinder.findPath(insetStart, insetEnd, forbidden,
                blockedCells(radius));
        if (poses.isEmpty()) {
            throw new NoRouteException("No body-clear transit route from " + startPose + " to " + endPose);
        }
        poses = new ArrayList<>(poses);
        if (startPose.distance(insetStart) > 1e-6) {
            requireClearConnector(startPose, insetStart, startPose.heading());
            poses.add(0, Pose.fromPedro(startPose));
        }
        if (endPose.distance(insetEnd) > 1e-6) {
            requireClearConnector(insetEnd, endPose, endPose.heading());
            poses.add(Pose.fromPedro(endPose));
        }
        if (poses.size() < 2) {
            throw new NoRouteException("Transit requires distinct positions; hold the destination pose instead");
        }
        return poses;
    }

    private void requireLegalBody(Pose pose, boolean checkWalls) {
        if (pose == null || !Double.isFinite(pose.x()) || !Double.isFinite(pose.y())
                || !Double.isFinite(pose.heading())) {
            throw new IllegalArgumentException("Transit pose must be finite");
        }
        Geometry body = createRobotGeom(pose);
        Envelope bounds = body.getEnvelopeInternal();
        if ((checkWalls && !insideField(bounds))
                || body.intersects(obstacles) || body.intersects(flowerObstacles)) {
            throw new NoRouteException("Transit pose has no body clearance: " + pose);
        }
    }

    private void requireClearConnector(Pose from, Pose to, double heading) {
        if (!isClearConnector(from, to, heading)) {
            throw new NoRouteException("Wall approach/departure intersects an obstacle");
        }
    }

    private boolean isClearConnector(Pose from, Pose to, double heading) {
        return hasObstacleClearance(connectorSweep(from, to, heading));
    }

    private Geometry connectorSweep(Pose from, Pose to, double heading) {
        return createRobotGeom(new Pose(from.x(), from.y(), heading))
                .union(createRobotGeom(new Pose(to.x(), to.y(), heading))).convexHull();
    }

    private boolean hasObstacleClearance(Geometry body) {
        Geometry buffered = body.buffer(Constants.Field.TRANSIT_CLEARANCE_INCHES);
        return !buffered.intersects(obstacles) && !buffered.intersects(flowerObstacles);
    }

    private static boolean insideField(Envelope bounds) {
        return bounds.getMinX() >= -1e-6 && bounds.getMinY() >= -1e-6
                && bounds.getMaxX() <= Constants.Field.SIZE_IN + 1e-6
                && bounds.getMaxY() <= Constants.Field.SIZE_IN + 1e-6;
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
     * <p>Heading is tangential through the body-clear interior: {@code
     * CommonKt.reversingTangent} follows the current leg's tangent until
     * 0.7 completion, blends to the end heading by 0.9, then holds it —
     * and drives backward when the initial tangent points more than
     * 90 degrees away from the start heading. The requested destination
     * heading is preserved for parking. Wall departure keeps the initial heading until
     * there is turning clearance; final wall approach keeps the destination
     * heading throughout. Non-parking transit retains its legacy tangent/cardinal
     * interpolation. Tangential on a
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
    private static Path transitPath(List<Pose> poses, double radius, boolean parking) {
        return transitPath(poses, radius, parking, -1);
    }

    /**
     * @param forcedDepartureLegs heading-held legs at the start,
     *        or -1 to derive the usual single wall-departure leg
     *        from the start pose's inset. The park escape route
     *        forces its connector leg(s) heading-held even when
     *        the start is not near a wall, matching the swept-body
     *        check that cleared them.
     */
    private static Path transitPath(List<Pose> poses, double radius, boolean parking,
                                    int forcedDepartureLegs) {
        Pose start = poses.get(0);
        Pose end = poses.get(poses.size() - 1);
        boolean departure = forcedDepartureLegs >= 0
                ? forcedDepartureLegs > 0
                : start.distance(insetForTurning(start, radius)) > 1e-6;
        boolean arrival = end.distance(insetForTurning(end, radius)) > 1e-6;
        List<Curve> legs = new ArrayList<>(poses.size() - 1);
        for (int i = 0; i < poses.size() - 1; i++) {
            legs.add(Paths.line(poses.get(i), poses.get(i + 1)).curve);
        }
        CompoundCurve wholeCurve = new CompoundCurve(legs);
        if (!parking) {
            Pose previous = poses.get(poses.size() - 2);
            double approach = Math.atan2(end.y() - previous.y(), end.x() - previous.x());
            double cardinal = Math.round(approach / (Math.PI / 2)) * (Math.PI / 2);
            return Paths.path(wholeCurve).heading(CommonKt.reversingTangent(
                    start.heading(), cardinal, Constants.Values.fastInterpolationStartTValue,
                    Constants.Values.fastInterpolationEndTValue));
        }
        int departureLegs = forcedDepartureLegs >= 0
                ? Math.min(forcedDepartureLegs, legs.size())
                : departure ? 1 : 0;
        int interiorStart = departureLegs;
        int interiorEnd = legs.size() - (arrival ? 1 : 0);
        Curve interior = interiorStart < interiorEnd
                ? new CompoundCurve(legs.subList(interiorStart, interiorEnd)) : null;
        double departureSum = 0;
        for (int i = 0; i < departureLegs; i++) departureSum += legs.get(i).length();
        double departureLength = departureSum;
        double interiorLength = interior == null ? 0 : interior.length();
        Interpolator tangent = CommonKt.reversingTangent(
                start.heading(), end.heading(),
                Constants.Values.fastInterpolationStartTValue,
                Constants.Values.fastInterpolationEndTValue, false);
        return Paths.path(wholeCurve).heading(Interpolator.geometric((curve, t) -> {
            double distance = curve.pathCompletion(t) * wholeCurve.length();
            if (departure && distance < departureLength) return start.heading();
            if (interior == null || interiorLength <= 1e-9
                    || distance >= departureLength + interiorLength) return end.heading();
            double completion = Math.max(0, Math.min(1,
                    (distance - departureLength) / interiorLength));
            return tangent.interpolate(interior, interior.parameter(completion));
        }));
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
