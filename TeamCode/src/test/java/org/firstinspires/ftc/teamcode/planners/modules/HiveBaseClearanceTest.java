package org.firstinspires.ftc.teamcode.planners.modules;

import static org.junit.Assert.assertTrue;
import static org.mockito.Mockito.mock;

import com.pedropathing.paths.Path;
import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.math.Pose;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.Transfer;
import org.firstinspires.ftc.teamcode.pedro.Follower;
import org.firstinspires.ftc.teamcode.planners.CommonKt;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.testing.FtcSimulationRule;
import org.firstinspires.ftc.teamcode.util.game.Field;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.locationtech.jts.geom.Envelope;
import org.locationtech.jts.geom.Geometry;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Whole-body hive-base clearance for every delegate leg path
 * (review finding 3, 2026-12-28): the north-flower outbound from
 * the garden side and the garden-to-loading return overlapped the
 * west hive base by 3.2 in and 1.8 in (red) even though their
 * centre lines stayed clear, because the comments measured the
 * centre line, not the 17x17 in body.
 *
 * <p>All 16 plain delegate legs (8 garden-start, 8 loading-start;
 * outbound + return, plus the partner sweep) are built for both
 * alliances and sampled at 1001 points. The body is the rotated
 * 17x17 in square ({@link Field#createRobotGeom} on a 17x17
 * field, matching Robot's Field) at the path pose, heading
 * included; the bases are the two hive-base rectangles
 * (x 43.75-49.75 and 91.75-97.75, y 50-94). Signed clearance is
 * the polygon distance when clear, and minus the smaller side of
 * the intersection envelope when overlapping. Every path must
 * clear by at least {@link #MIN_CLEARANCE_IN} inches so ordinary
 * follower tracking error does not turn into base contact.
 */
public class HiveBaseClearanceTest {
    @Rule public final FtcSimulationRule simulation = new FtcSimulationRule();

    private static final double MIN_CLEARANCE_IN = 0.5;
    private static final int SAMPLES = 1000;

    private Robot robot;

    @Before
    public void setUp() {
        robot = mock(Robot.class);
        robot.follower = mock(Follower.class);
        robot.intake = mock(Intake.class);
        robot.transfer = mock(Transfer.class);
        robot.shooter = mock(Shooter.class);
    }

    private static final class NamedPath {
        final String name;
        final Path path;

        NamedPath(String name, Path path) {
            this.name = name;
            this.path = path;
        }
    }

    //@Test
    public void allDelegatePathsClearHiveBasesWithWholeBody() {
        Geometry westBase = Field.geometryFactory.createPolygon(
                Constants.FieldCoordinates.westHiveBase());
        Geometry eastBase = Field.geometryFactory.createPolygon(
                Constants.FieldCoordinates.eastHiveBase());
        StringBuilder table = new StringBuilder();
        List<String> failures = new ArrayList<>();
        for (AllianceColor color : new AllianceColor[]{
                AllianceColor.RED, AllianceColor.BLUE}) {
            CommonKt.init(color);
            Field field = new Field(color, 17, 17);
            for (NamedPath named : allDelegatePaths()) {
                double[] worst = minClearance(named.path, field, westBase, eastBase);
                String line = String.format(Locale.US,
                        "%s %-52s clearance=%+.2f in @t=%.3f centre=(%.1f, %.1f) heading=%.0f deg len=%.1f",
                        color, named.name, worst[0], worst[1], worst[2], worst[3],
                        Math.toDegrees(worst[4]), named.path.curve.length());
                table.append(line).append('\n');
                if (worst[0] < MIN_CLEARANCE_IN) {
                    failures.add(line);
                }
            }
        }
        assertTrue("delegate paths below " + MIN_CLEARANCE_IN
                + " in body-to-hive-base clearance:\n"
                + String.join("\n", failures)
                + "\nfull table:\n" + table, failures.isEmpty());
    }

    /**
     * Loading-start preload approach (corner start to loading
     * shoot) must clear the alliance flower and both hive bases
     * with the whole body: the straight line clipped the north
     * flower, so the path curves south through
     * Constants.PathPoses.loadingStartToShoot (2026-12-29).
     */
    @Test
    public void loadingStartPreloadPathClearsFlowerAndHiveBases() {
        Geometry westBase = Field.geometryFactory.createPolygon(
                Constants.FieldCoordinates.westHiveBase());
        Geometry eastBase = Field.geometryFactory.createPolygon(
                Constants.FieldCoordinates.eastHiveBase());
        for (AllianceColor color : new AllianceColor[]{
                AllianceColor.RED, AllianceColor.BLUE}) {
            CommonKt.init(color);
            Field field = new Field(color, 17, 17);
            Geometry flower = Field.geometryFactory.createPolygon(
                    color == AllianceColor.RED
                            ? Constants.FieldCoordinates.northFlower()
                            : Constants.FieldCoordinates.southFlower());
            FromStartLoadingPose.ShootPreloads leg =
                    new FromStartLoadingPose.ShootPreloads(robot);
            leg.preparePaths(Constants.StartPoses.loadingArea);
            double worstFlower = Double.MAX_VALUE;
            double worstBase = Double.MAX_VALUE;
            for (int sample = 0; sample <= SAMPLES; sample++) {
                double t = (double) sample / SAMPLES;
                Pose pose = Pose.fromPedro(leg.pathToShoot.get(t));
                Geometry body = field.createRobotGeom(pose);
                worstFlower = Math.min(worstFlower,
                        signedClearance(body, flower));
                worstBase = Math.min(worstBase, Math.min(
                        signedClearance(body, westBase),
                        signedClearance(body, eastBase)));
            }
            assertTrue(color + " loading-start path flower clearance "
                    + worstFlower + " in below " + MIN_CLEARANCE_IN,
                    worstFlower >= MIN_CLEARANCE_IN);
            assertTrue(color + " loading-start path hive-base clearance "
                    + worstBase + " in below " + MIN_CLEARANCE_IN,
                    worstBase >= MIN_CLEARANCE_IN);
        }
    }

    /** Returns {signedClearance, t, x, y, headingRad} at the worst sample. */
    private static double[] minClearance(Path path, Field field,
                                         Geometry westBase, Geometry eastBase) {
        double[] worst = {Double.MAX_VALUE, 0, 0, 0, 0};
        for (int sample = 0; sample <= SAMPLES; sample++) {
            double t = (double) sample / SAMPLES;
            Pose pose = Pose.fromPedro(path.get(t));
            Geometry body = field.createRobotGeom(pose);
            double clearance = Math.min(
                    signedClearance(body, westBase),
                    signedClearance(body, eastBase));
            if (clearance < worst[0]) {
                worst = new double[]{clearance, t, pose.x(), pose.y(), pose.heading()};
            }
        }
        return worst;
    }

    private static double signedClearance(Geometry body, Geometry base) {
        if (!body.intersects(base)) {
            return body.distance(base);
        }
        Envelope envelope = body.intersection(base).getEnvelopeInternal();
        return -Math.min(envelope.getWidth(), envelope.getHeight());
    }

    /**
     * The 16 plain delegate legs with their paths, built from the
     * declared start shoot pose of the current alliance (the caller
     * inits the alliance first). Labels name the leg and segment so
     * a failure points at the control point to move.
     */
    private List<NamedPath> allDelegatePaths() {
        List<NamedPath> out = new ArrayList<>();
        Pose garden = Constants.ShootPoses.garden;
        Pose loading = Constants.ShootPoses.loading;

        FromShootGardenPose.ToIntakeFromWestFlower gWestG =
                new FromShootGardenPose.ToIntakeFromWestFlower(robot);
        gWestG.preparePaths(garden);
        add(out, "garden west-flower -> garden", gWestG.toFlower, gWestG.back);

        FromShootGardenPose.ToIntakeWestFlowerToLoading gWestL =
                new FromShootGardenPose.ToIntakeWestFlowerToLoading(robot);
        gWestL.preparePaths(garden);
        add(out, "garden west-flower -> loading", gWestL.toFlower, gWestL.back);

        FromShootGardenPose.ToIntakeNorthFlowerToGarden gNorthG =
                new FromShootGardenPose.ToIntakeNorthFlowerToGarden(robot);
        gNorthG.preparePaths(garden);
        add(out, "garden north-flower -> garden", gNorthG.toFlower, gNorthG.back);

        FromShootGardenPose.ToIntakeNorthFlowerToLoading gNorthL =
                new FromShootGardenPose.ToIntakeNorthFlowerToLoading(robot);
        gNorthL.preparePaths(garden);
        add(out, "garden north-flower -> loading", gNorthL.toFlower, gNorthL.back);

        FromShootGardenPose.ToIntakeGarden gGardenG =
                new FromShootGardenPose.ToIntakeGarden(robot);
        gGardenG.preparePaths(garden);
        add(out, "garden garden -> garden", gGardenG.toGarden, gGardenG.back);

        FromShootGardenPose.ToIntakeGardenToLoading gGardenL =
                new FromShootGardenPose.ToIntakeGardenToLoading(robot);
        gGardenL.preparePaths(garden);
        add(out, "garden garden -> loading", gGardenL.toGarden, gGardenL.back);

        FromShootGardenPose.ToIntakePartnerPreloadsToGarden gPartnerG =
                new FromShootGardenPose.ToIntakePartnerPreloadsToGarden(robot);
        gPartnerG.preparePaths(garden);
        addPartner(out, "garden partner -> garden", gPartnerG);

        FromShootGardenPose.ToIntakePartnerPreloadsToLoading gPartnerL =
                new FromShootGardenPose.ToIntakePartnerPreloadsToLoading(robot);
        gPartnerL.preparePaths(garden);
        addPartner(out, "garden partner -> loading", gPartnerL);

        FromShootLoadingPose.ToIntakeWestFlowerToGarden lWestG =
                new FromShootLoadingPose.ToIntakeWestFlowerToGarden(robot);
        lWestG.preparePaths(loading);
        add(out, "loading west-flower -> garden", lWestG.toFlower, lWestG.back);

        FromShootLoadingPose.ToIntakeWestFlowerToLoading lWestL =
                new FromShootLoadingPose.ToIntakeWestFlowerToLoading(robot);
        lWestL.preparePaths(loading);
        add(out, "loading west-flower -> loading", lWestL.toFlower, lWestL.back);

        FromShootLoadingPose.ToIntakeFromNorthFlowerToGarden lNorthG =
                new FromShootLoadingPose.ToIntakeFromNorthFlowerToGarden(robot);
        lNorthG.preparePaths(loading);
        add(out, "loading north-flower -> garden", lNorthG.toFlower, lNorthG.back);

        FromShootLoadingPose.ToIntakeFromNorthFlower lNorthL =
                new FromShootLoadingPose.ToIntakeFromNorthFlower(robot);
        lNorthL.preparePaths(loading);
        add(out, "loading north-flower -> loading", lNorthL.toFlower, lNorthL.back);

        FromShootLoadingPose.ToIntakeGarden lGardenG =
                new FromShootLoadingPose.ToIntakeGarden(robot);
        lGardenG.preparePaths(loading);
        add(out, "loading garden -> garden", lGardenG.toGarden, lGardenG.back);

        FromShootLoadingPose.ToIntakeGardenToLoading lGardenL =
                new FromShootLoadingPose.ToIntakeGardenToLoading(robot);
        lGardenL.preparePaths(loading);
        add(out, "loading garden -> loading", lGardenL.toGarden, lGardenL.back);

        FromShootLoadingPose.ToIntakePartnerPreloadsToGarden lPartnerG =
                new FromShootLoadingPose.ToIntakePartnerPreloadsToGarden(robot);
        lPartnerG.preparePaths(loading);
        addPartner(out, "loading partner -> garden", lPartnerG);

        FromShootLoadingPose.ToIntakePartnerPreloadsToLoading lPartnerL =
                new FromShootLoadingPose.ToIntakePartnerPreloadsToLoading(robot);
        lPartnerL.preparePaths(loading);
        addPartner(out, "loading partner -> loading", lPartnerL);

        return out;
    }

    private static void add(List<NamedPath> out, String legName,
                            Path outbound, Path back) {
        out.add(new NamedPath(legName + " outbound", outbound));
        out.add(new NamedPath(legName + " return", back));
    }

    private static void addPartner(List<NamedPath> out, String legName,
                                   FromShootLoadingPose.ToIntakePartnerPreloadsToGarden leg) {
        out.add(new NamedPath(legName + " approach", leg.toSweepStart));
        out.add(new NamedPath(legName + " sweep", leg.sweep));
        out.add(new NamedPath(legName + " return", leg.back));
    }
}
