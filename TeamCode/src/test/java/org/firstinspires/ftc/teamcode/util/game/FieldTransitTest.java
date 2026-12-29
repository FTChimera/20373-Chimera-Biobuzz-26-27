package org.firstinspires.ftc.teamcode.util.game;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.paths.Path;
import com.rmsftc.utils.AllianceColor;

import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.ParkPosition;
import com.rmsftc.utils.math.Pose;
import org.junit.Test;
import org.locationtech.jts.geom.Coordinate;
import org.locationtech.jts.geom.Geometry;

public class FieldTransitTest {
    @Test
    public void allParkStartsClearHiveBasesWithTheWholeBody() {
        assertParkClear(new Field(AllianceColor.RED, 17, 17).generateParkingPath(
                Constants.ParkAutoStartPoses.redUntippedStart(), Constants.ParkAutoStartPoses.destination(AllianceColor.RED)));
        assertParkClear(new Field(AllianceColor.RED, 17, 17).generateParkingPath(
                Constants.ParkAutoStartPoses.redTippedStart(), Constants.ParkAutoStartPoses.destination(AllianceColor.RED)));
        assertParkClear(new Field(AllianceColor.BLUE, 17, 17).generateParkingPath(
                Constants.ParkAutoStartPoses.blueUntippedStart(), Constants.ParkAutoStartPoses.destination(AllianceColor.BLUE)));
        assertParkClear(new Field(AllianceColor.BLUE, 17, 17).generateParkingPath(
                Constants.ParkAutoStartPoses.blueTippedStart(), Constants.ParkAutoStartPoses.destination(AllianceColor.BLUE)));
    }

    @Test
    public void shootingPoseTransfersClearHiveBasesInBothDirectionsAndAlliances() {
        for (AllianceColor color : new AllianceColor[]{AllianceColor.RED, AllianceColor.BLUE}) {
            Field field = new Field(color, 17, 17);
            Pose garden = color == AllianceColor.RED
                    ? new Pose(40, 10, Math.toRadians(65))
                    : new Pose(101.5, 131.5, Math.toRadians(245));
            Pose loading = color == AllianceColor.RED
                    ? new Pose(58.75, 120, -Math.PI / 2)
                    : new Pose(82.75, 21.5, Math.PI / 2);
            assertClear(field.generateTransitPath(garden, loading));
            assertClear(field.generateTransitPath(loading, garden));
        }
    }

    @Test
    public void parkPosesRouteClearAndEndOnPose() {
        // The selected park targets (replacing the deprecated closest-
        // boundary route): transit from the loading shoot pose, both
        // alliances, both positions. The body clears hive bases and
        // flowers and the path ends exactly on the target.
        for (AllianceColor color : new AllianceColor[]{AllianceColor.RED, AllianceColor.BLUE}) {
            Field field = new Field(color, 17, 17);
            Pose loading = color == AllianceColor.RED
                    ? new Pose(58.75, 120, -Math.PI / 2)
                    : new Pose(82.75, 21.5, Math.PI / 2);
            for (ParkPosition position : new ParkPosition[]{ParkPosition.UPPER, ParkPosition.LOWER}) {
                Pose target = Constants.ParkPoses.poseFor(position, color);
                Path path = field.generateParkingPath(loading, target);
                assertParkClear(path);
                assertEquals(target.x(), Pose.fromPedro(path.endPose()).x(), 1e-9);
                assertEquals(target.y(), Pose.fromPedro(path.endPose()).y(), 1e-9);
                assertEquals(0.0, headingError(target.heading(), path.endPose().heading()), 1e-9);
                // Both targets end overlapping the loading zone, one
                // clearly on its upper side, one on its lower side.
                assertEquals(true, field.isRobotOverlappingLoadingZone(Pose.fromPedro(path.endPose())));
            }
        }
    }

    @Test
    public void parkingFromNearTheTargetPreservesTheRequestedHeading() {
        for (AllianceColor color : new AllianceColor[]{AllianceColor.RED, AllianceColor.BLUE}) {
            Field field = new Field(color, 17, 17);
            for (ParkPosition position : ParkPosition.values()) {
                Pose target = Constants.ParkPoses.poseFor(position, color);
                for (double offset : new double[]{0, 0.1, 0.4, 3, 10}) {
                    Pose start = new Pose(target.x() + (color.isRed() ? offset : -offset),
                            target.y(), target.heading() + Math.PI / 2);
                    Path path = field.generateParkingPath(start, target);
                    assertEquals(target.x(), path.endPose().x(), 1e-9);
                    assertEquals(target.y(), path.endPose().y(), 1e-9);
                    assertEquals(0.0, headingError(target.heading(), path.endPose().heading()), 1e-9);
                    assertParkClear(path);
                }
            }

        }
    }

    @Test public void alignedWallApproachDoesNotRetraceTheClearanceMove() {
        Field field = new Field(AllianceColor.RED, 17, 17);
        Pose target = Constants.ParkPoses.poseFor(ParkPosition.UPPER, AllianceColor.RED);
        double radius = Math.hypot(17, 17) / 2 + Constants.Field.TRANSIT_CLEARANCE_INCHES;
        Pose start = new Pose(radius - Constants.Robot.Park.ARRIVAL_POSITION_TOLERANCE_IN,
                target.y() + 0.1, 0.01);
        Path path = field.generateParkingPath(start, target);
        assertEquals(start.distance(target), path.curve.length(), 1e-9);
        for (int i = 0; i <= 100; i++) {
            assertTrue("An aligned approach must not first move away from the wall",
                    path.get(i / 100.0).x() <= start.x() + 1e-9);
        }
        assertParkClear(path);
    }

    @Test
    public void parkingRoutesStayBodyClearAcrossSeededLegalStarts() {
        java.util.Random random = new java.util.Random(20373);
        int routed = 0;
        for (AllianceColor color : new AllianceColor[]{AllianceColor.RED, AllianceColor.BLUE}) {
            Field field = new Field(color, 17, 17);
            for (int i = 0; i < 30; i++) {
                Pose start = new Pose(13.1 + random.nextDouble() * 115,
                        13.1 + random.nextDouble() * 115, random.nextDouble() * Math.PI * 2);
                Pose target = Constants.ParkPoses.poseFor(ParkPosition.values()[i % 2], color);
                Path path;
                try {
                    path = field.generateParkingPath(start, target);
                } catch (Field.NoRouteException blockedStart) {
                    continue;
                }
                assertParkClear(path);
                assertEquals(0.0, headingError(target.heading(), path.endPose().heading()), 1e-9);
                routed++;
            }
        }
        assertTrue("Exercise routes rather than only rejected obstacle starts", routed >= 20);
    }

    @Test
    public void transitCacheBuildsOnceAndReturnsIdenticalPaths() {
        // The endgame park estimate regenerates this path twice a second;
        // the forbidden geometry + blocked cells must be built once per
        // Field, and cached searches must return the identical route.
        Field field = new Field(AllianceColor.RED, 17, 17);
        Pose start = new Pose(40, 10, Math.toRadians(65));
        Pose target = Constants.ParkPoses.poseFor(ParkPosition.UPPER, AllianceColor.RED);
        Path first = field.generateParkingPath(start, target);
        assertEquals(1, field.forbiddenBuildCount());
        for (int i = 0; i < 5; i++) {
            Path again = field.generateParkingPath(start, target);
            assertEquals(first.curve.length(), again.curve.length(), 1e-9);
            assertEquals(first.endPose().x(), again.endPose().x(), 1e-9);
            assertEquals(first.endPose().y(), again.endPose().y(), 1e-9);
        }
        field.generateTransitPath(start, new Pose(58.75, 120, -Math.PI / 2));
        assertEquals("Cache must not rebuild at the same radius",
                1, field.forbiddenBuildCount());
        // A fresh Field (cold cache) routes identically.
        Path cold = new Field(AllianceColor.RED, 17, 17).generateParkingPath(start, target);
        assertEquals(first.curve.length(), cold.curve.length(), 1e-9);
        // Body dimensions are public: changing them changes the radius
        // and must rebuild rather than serve stale geometry.
        field.botWidth = 15;
        field.botLength = 15;
        field.generateParkingPath(start, target);
        assertEquals(2, field.forbiddenBuildCount());
    }

    @Test
    public void transitCacheIsPerFieldInstanceAcrossAlliances() {
        Field red = new Field(AllianceColor.RED, 17, 17);
        Field blue = new Field(AllianceColor.BLUE, 17, 17);
        red.generateParkingPath(new Pose(40, 10, Math.toRadians(65)),
                Constants.ParkPoses.poseFor(ParkPosition.UPPER, AllianceColor.RED));
        assertEquals(1, red.forbiddenBuildCount());
        assertEquals(0, blue.forbiddenBuildCount());
        Path bluePath = blue.generateParkingPath(new Pose(82.75, 21.5, Math.PI / 2),
                Constants.ParkPoses.poseFor(ParkPosition.UPPER, AllianceColor.BLUE));
        assertEquals(1, blue.forbiddenBuildCount());
        assertParkClear(bluePath);
    }

    private static double headingError(double a, double b) {
        return Math.atan2(Math.sin(a - b), Math.cos(a - b));
    }

    // Covers the deprecated closest-boundary method, kept unchanged:
    // loading start parks on its own alliance side through it.
    @Test
    public void loadingStartParksOnItsOwnAllianceSide() {
        Field red = new Field(AllianceColor.RED, 17, 17);
        Path redPath = red.generatePathToLoadingZoneShortest(new Pose(64, 128, -Math.PI / 2), 3);
        assertEquals(true, red.isRobotOverlappingLoadingZone(Pose.fromPedro(redPath.endPose())));
        assertParkClear(redPath);
        Field blue = new Field(AllianceColor.BLUE, 17, 17);
        Path bluePath = blue.generatePathToLoadingZoneShortest(new Pose(77.5, 13.5, Math.PI / 2), 3);
        assertEquals(true, blue.isRobotOverlappingLoadingZone(Pose.fromPedro(bluePath.endPose())));
        assertParkClear(bluePath);
    }

    @Test
    public void parkingRoutesFromInsideInflatedObstacleSpace() {
        // Finding 2: body-legal starts inside the ~13 in inflated
        // forbidden space around flowers/hive bases had no park
        // route at all (A* refuses a start inside forbidden
        // space), so the robot finished unparked. Escape routing
        // via the nearest shoot/staging/free-cell pose must route
        // them, body-clear the whole way.
        Field red = new Field(AllianceColor.RED, 17, 17);
        Pose target = Constants.ParkPoses.poseFor(ParkPosition.UPPER, AllianceColor.RED);
        // West flower intake pose (the review's unparked finish).
        assertParkClear(red.generateParkingPath(
                new Pose(16.044, 40.0, Math.PI), target));
        // Mid switch corridor, east of the west hive base.
        assertParkClear(red.generateParkingPath(
                new Pose(59.75, 70.75, Math.PI / 2), target));
        // Garden-to-loading return sample north-west of the base,
        // inside its inflated footprint.
        assertParkClear(red.generateParkingPath(
                new Pose(35.0, 105.0, 0.0), target));
        // North flower approach, inside the north flower's
        // inflated footprint.
        assertParkClear(red.generateParkingPath(
                new Pose(44.0, 121.0, Math.PI / 2), target));
        // End pose is still the selected park pose exactly.
        Path path = red.generateParkingPath(new Pose(16.044, 40.0, Math.PI), target);
        assertEquals(target.x(), path.endPose().x(), 1e-9);
        assertEquals(target.y(), path.endPose().y(), 1e-9);
        assertEquals(0.0, headingError(target.heading(), path.endPose().heading()), 1e-9);
    }

    @Test
    public void parkingEscapeHeadsTowardTheParkPoseOnOwnHalf() {
        // Escape candidates ordered by distance from the start alone
        // picked the south corridor waypoint from the west flower:
        // a 161 in out-and-back (east to x=56, back west, then north)
        // that the endgame park window could not finish, so the
        // Partner match-clock run ended unparked in the corridor.
        Field red = new Field(AllianceColor.RED, 17, 17);
        Pose target = Constants.ParkPoses.poseFor(ParkPosition.UPPER, AllianceColor.RED);
        Pose westFlower = new Pose(16.044, 40.0, Math.PI);
        Path fromFlower = red.generateParkingPath(westFlower, target);
        assertTrue("escape from the west flower must head north, length="
                        + fromFlower.curve.length(),
                fromFlower.curve.length() < 1.2 * westFlower.distance(target));
        // From the switch corridor no free-cell escape may put the
        // body past the midline.
        Path fromCorridor = red.generateParkingPath(new Pose(59.75, 72.0, Math.PI / 2), target);
        for (int i = 0; i <= 100; i++) {
            double x = fromCorridor.get(i / 100.0).x();
            assertTrue("corridor escape crosses the midline at x=" + x,
                    x + 8.5 <= Constants.Field.SIZE_IN / 2.0 + 1e-9);
        }
    }

    @Test
    public void parkingEscapeRoutesForBlueAlliance() {
        // Escape candidates are the alliance-mirrored shoot/
        // staging poses, so init blue the way the OpMode does.
        org.firstinspires.ftc.teamcode.planners.CommonKt.init(AllianceColor.BLUE);
        try {
            Field blue = new Field(AllianceColor.BLUE, 17, 17);
            Pose target = Constants.ParkPoses.poseFor(ParkPosition.UPPER, AllianceColor.BLUE);
            // Blue mirror of the west flower pose.
            assertParkClear(blue.generateParkingPath(
                    new Pose(141.5 - 16.044, 141.5 - 40.0, 0.0), target));
            // Blue switch corridor (mirror of the red corridor).
            assertParkClear(blue.generateParkingPath(
                    new Pose(141.5 - 59.75, 141.5 - 70.75, -Math.PI / 2), target));
        } finally {
            org.firstinspires.ftc.teamcode.planners.CommonKt.init(AllianceColor.RED);
        }
    }

    @Test(expected = Field.NoRouteException.class)
    public void rejectsTransitStartingInsideAHive() {
        new Field(AllianceColor.RED, 17, 17).generateTransitPath(
                new Pose(48, 72, 0), new Pose(18, 108, 0));
    }

    @Test
    public void passOneReprosRouteWithRealFieldGeometry() {
        // Pass-1 fuzz failures: the exact poses are legal (outside the
        // inflated hive footprint) but their cell centers are blocked, so the
        // old code returned empty. The nearest-free-cell fallback must route
        // them now.
        // 141.5 migration: the first start was (31.5, 72) -- 13.5 in from
        // the old hive west face (45), just outside the 13.02 in inflation.
        // The hive moved 1.25 in west (43.75), so (31.5, 72) is now 12.25 in
        // from the face -- INSIDE the inflated footprint, and no route can
        // exist from it. (30.0, 72) restores the repro: 13.75 in clear, but
        // its cell center (32.43, 73.70) is still inside the inflation.
        // Same for the second start: (31, 41) sat 14 in west of the old
        // face, outside the mitre-joined inflation (west edge 31.98); the
        // new west edge is 30.73, so (31, 41) is inside it too. (30, 41)
        // restores it: 13.75 in clear, cell center (32.43, 38.32) blocked.
        Field red = new Field(AllianceColor.RED, 17, 17);
        assertClear(red.generateTransitPath(new Pose(30.0, 72, 0), new Pose(120, 72, 0)));
        assertClear(red.generateTransitPath(new Pose(30, 41, 0), new Pose(120, 72, 0)));
    }

    @Test(expected = Field.NoRouteException.class)
    public void goalInsideInflatedFlowerFootprintHasNoRoute() {
        // Pass-1 repro goal (100, 10) does NOT route, correctly: it sits
        // 5.2 in from the raw south-flower footprint, inside the 13.02 in
        // inflation (half-diagonal 12.02 + 1.0 clearance), so the exact goal
        // pose itself is illegal and no fallback can save it.
        new Field(AllianceColor.RED, 17, 17).generateTransitPath(
                new Pose(60, 120, 0), new Pose(100, 10, 0));
    }

    @Test
    public void transitPathIsASinglePath() {
        // Global deceleration: Foresight measures remaining distance within
        // the current segment's curve only, so a chain of one line per leg
        // brakes at the end of every leg. A single path through all the
        // waypoints has exactly one segment, so the robot decelerates once,
        // at the final endpoint. Both routes below need several A* legs
        // (they route around the west hive base), so a chain would show
        // several segments here.
        Path aroundHive = new Field(AllianceColor.RED, 17, 17).generateTransitPath(
                new Pose(40, 10, Math.toRadians(65)), new Pose(58.75, 120, -Math.PI / 2));
        assertEquals(1, aroundHive.getSegments().size());
        Path acrossField = new Field(AllianceColor.RED, 17, 17).generateTransitPath(
                new Pose(30.0, 72, 0), new Pose(120, 72, 0));
        assertEquals(1, acrossField.getSegments().size());
        // The single curve still starts and ends exactly on the endpoints.
        assertEquals(40.0, aroundHive.get(0).x(), 1e-9);
        assertEquals(10.0, aroundHive.get(0).y(), 1e-9);
        assertEquals(58.75, aroundHive.endPose().x(), 1e-9);
        assertEquals(120.0, aroundHive.endPose().y(), 1e-9);
    }

    @Test
    public void nearbyLegalGoalRoutes() {
        // Same area as the (100, 10) repro, but 10 in north of it: outside
        // the inflated south-flower footprint, so a route must exist.
        Field red = new Field(AllianceColor.RED, 17, 17);
        assertClear(red.generateTransitPath(new Pose(60, 120, 0), new Pose(100, 20, 0)));
    }

    private static void assertClear(Path path) {
        assertClear(path, false);
    }

    private static void assertParkClear(Path path) {
        assertClear(path, true);
    }

    private static void assertClear(Path path, boolean checkWalls) {
        Geometry bases = Field.geometryFactory.createPolygon(Constants.FieldCoordinates.westHiveBase())
                .union(Field.geometryFactory.createPolygon(Constants.FieldCoordinates.eastHiveBase()));
        Geometry flowers = Field.geometryFactory.createPolygon(Constants.FieldCoordinates.westFlower())
                .union(Field.geometryFactory.createPolygon(Constants.FieldCoordinates.northFlower()))
                .union(Field.geometryFactory.createPolygon(Constants.FieldCoordinates.eastFlower()))
                .union(Field.geometryFactory.createPolygon(Constants.FieldCoordinates.southFlower()));
        for (int i = 0; i <= 1000; i++) {
            com.pedropathing.math.Pose pose = path.get(i / 1000.0);
            Coordinate[] corners = new Coordinate[5];
            double cos = Math.cos(pose.heading());
            double sin = Math.sin(pose.heading());
            double[][] offsets = {{-8.5, -8.5}, {8.5, -8.5}, {8.5, 8.5}, {-8.5, 8.5}};
            for (int j = 0; j < offsets.length; j++) {
                double x = offsets[j][0];
                double y = offsets[j][1];
                corners[j] = new Coordinate(pose.x() + x * cos - y * sin,
                        pose.y() + x * sin + y * cos);
                if (checkWalls) {
                    org.junit.Assert.assertTrue("Body crosses a field wall at " + i / 1000.0,
                            corners[j].x >= -1e-6 && corners[j].x <= 141.5 + 1e-6
                                    && corners[j].y >= -1e-6 && corners[j].y <= 141.5 + 1e-6);
                }
            }
            corners[4] = new Coordinate(corners[0]);
            assertFalse("Body intersects a hive at path parameter " + i / 1000.0,
                    bases.intersects(Field.geometryFactory.createPolygon(corners)));
            assertFalse("Body intersects a flower at path parameter " + i / 1000.0,
                    flowers.intersects(Field.geometryFactory.createPolygon(corners)));
        }
    }
}
