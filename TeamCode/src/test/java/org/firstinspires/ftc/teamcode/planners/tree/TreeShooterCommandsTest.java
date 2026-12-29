package org.firstinspires.ftc.teamcode.planners.tree;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.assertEquals;

import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.math.Pose;
import org.firstinspires.ftc.teamcode.pedro.FollowerTestRig;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.CommonKt;
import org.firstinspires.ftc.teamcode.testing.FtcSimulationRule;
import org.firstinspires.ftc.teamcode.util.game.Field;
import org.firstinspires.ftc.teamcode.util.shotcalc.ShotCalculator;
import org.firstinspires.ftc.teamcode.util.shotcalc.ShotContext;
import org.firstinspires.ftc.teamcode.util.shotcalc.ShotSolution;
import org.junit.Test;
import org.junit.Rule;

import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.teamcode.util.FakeClock;

public class TreeShooterCommandsTest {
    @Rule public final FtcSimulationRule simulation = new FtcSimulationRule();
    private static final long MS = 1_000_000L;

    @Test
    public void unmetSwitchPrerequisiteKeepsBlindFallbackRatherThanStartingUnsafeSwitch() {
        assertTrue(TreeShooterCommands.canSwitchSides(false, 1));
        assertFalse(TreeShooterCommands.canSwitchSides(false, 8));
        assertTrue(TreeShooterCommands.canSwitchSides(false, 0));
        assertFalse(TreeShooterCommands.canSwitchSides(true, 0));
        assertFalse(TreeShooterCommands.canSwitchSides(false, Double.NaN));
    }

    @Test
    public void decisionVerifiedArrivalSurvivesFeedEndDrift() {
        // PathPlannerTestSim 2026-12-27: decision error 0.0009 in, pose
        // drifted past the 2 in tolerance during align/feed. Arrival
        // was verified at the decision, so the shot still records its
        // side and the next leg is not stranded at GARDEN_START.
        assertTrue(TreeShooterCommands.positionVerified(0.0009, 5.0));
        // Verified only by feed end (hold pulled a short approach in).
        assertTrue(TreeShooterCommands.positionVerified(5.0, 0.5));
        // Boundary is inclusive, same as the old feed-end check.
        double tol = Constants.Tree.Shoot.POSITION_TOLERANCE_IN;
        assertTrue(TreeShooterCommands.positionVerified(tol, 99));
        assertTrue(TreeShooterCommands.positionVerified(99, tol));
        // Verified at neither moment still aborts the control path.
        assertFalse(TreeShooterCommands.positionVerified(5.0, 5.0));
        assertFalse(TreeShooterCommands.positionVerified(Double.NaN, Double.NaN));
        assertFalse(TreeShooterCommands.positionVerified(Double.NaN, 5.0));
    }

    @Test
    public void plainRuleTagSeenShootsWithoutWaiting() {
        assertEquals(TreeShooterCommands.VisionDecision.SHOOT,
                TreeShooterCommands.decideVisionAction(true, 0, false, 99));
        assertEquals(TreeShooterCommands.VisionDecision.SHOOT,
                TreeShooterCommands.decideVisionAction(true, 5000, true, 0));
    }

    @Test
    public void decisionWaitsBoundedOnlyForTheFirstFrameAfterACameraResume() {
        // A resumed camera with no frame yet has an empty latest
        // result, which reads as "no tag" and would switch sides.
        double grace = Constants.Tree.Shoot.VISION_WARMING_GRACE_MS;
        assertTrue(TreeShooterCommands.awaitFirstCameraFrame("warming", 0));
        assertTrue(TreeShooterCommands.awaitFirstCameraFrame("warming", grace - 1));
        // Bounded: a camera that never delivers still gets a decision.
        assertFalse(TreeShooterCommands.awaitFirstCameraFrame("warming", grace));
        // Frames landing, or no camera at all: decide immediately.
        assertFalse(TreeShooterCommands.awaitFirstCameraFrame("streaming", 0));
        assertFalse(TreeShooterCommands.awaitFirstCameraFrame("stopped", 0));
        assertFalse(TreeShooterCommands.awaitFirstCameraFrame("closed", 0));
    }

    @Test
    public void plainRuleNoTagSwitchesImmediately() {
        // 2026-12-28, Shlok: switch immediately, no lineup wait.
        assertEquals(0.0, Constants.Tree.Shoot.VISION_WAIT_MS, 0.0);
        assertEquals(TreeShooterCommands.VisionDecision.SWITCH,
                TreeShooterCommands.decideVisionAction(false, 0, false, 0));
    }

    @Test
    public void treeVisionWaitIsShortEnoughToSwitchInsideAuto() {
        // The tree wait must not reuse the plain-leg hive lineup timeout
        // (10 s): arriving at the wrong side around t=14 s, a 10 s wait
        // puts the switch decision at t=24 s and the park interrupt
        // cancels the switch/feed, so the robot never switches. Tags
        // normally appear in <1 s and the camera warmed up on the
        // approach leg, so 2 s in the VISION phase is the bound.
        assertEquals(0.0, Constants.Tree.Shoot.VISION_WAIT_MS, 0.0);
        assertEquals(TreeShooterCommands.VisionDecision.SWITCH,
                TreeShooterCommands.decideVisionAction(false, 0, false, 0));
    }

    @Test
    public void plainRuleNoTagAfterWaitSwitchesOnceWhenSafe() {
        double waitMs = Constants.Tree.Shoot.VISION_WAIT_MS;
        assertEquals(TreeShooterCommands.VisionDecision.SWITCH,
                TreeShooterCommands.decideVisionAction(false, waitMs, false, 0));
        assertEquals(TreeShooterCommands.VisionDecision.SWITCH,
                TreeShooterCommands.decideVisionAction(false, waitMs + 3000, false, 1));
    }

    @Test
    public void switchOnlyStartsWhenSwitchFeedAndParkFit() {
        // Garden Solo sim, 2026-12-20: at the garden shoot pose with
        // ~9 s remaining and no tag, the robot turned toward the side
        // switch and the park interrupt cancelled it -- corridor
        // 4.7 s + post-switch vision wait 1.5 s (cut from 2 s
        // 2026-12-28) + feed 0.9 s + park from the loading side
        // ~3.55 s needs ~10.65 s. The switch must not start then;
        // the VISION phase feeds blind instead.
        assertEquals(5.6, TreeShooterCommands.switchBudgetSeconds(), 1e-9);
        assertFalse(TreeShooterCommands.switchFitsInTime(9.0, 3.55));
        assertFalse(TreeShooterCommands.switchFitsInTime(9.14, 3.55));
        assertTrue(TreeShooterCommands.switchFitsInTime(9.16, 3.55));
        assertTrue(TreeShooterCommands.switchFitsInTime(20.0, 4.83));
    }

    @Test
    public void plainRuleNoTagAfterSwitchFeedsBlindInsteadOfSwitchingAgain() {
        double waitMs = Constants.Tree.Shoot.VISION_WAIT_MS;
        assertEquals(TreeShooterCommands.VisionDecision.BLIND_FEED,
                TreeShooterCommands.decideVisionAction(false, waitMs, true, 0));
    }

    @Test
    public void plainRuleNoTagWithoutSafeSwitchFeedsBlind() {
        double waitMs = Constants.Tree.Shoot.VISION_WAIT_MS;
        // Unsettled no longer blocks the switch (settled gate removed):
        // no tag + in-tolerance position now switches instead of blind-feeding.
        assertEquals(TreeShooterCommands.VisionDecision.SWITCH,
                TreeShooterCommands.decideVisionAction(false, waitMs, false, 0));
        assertEquals(TreeShooterCommands.VisionDecision.BLIND_FEED,
                TreeShooterCommands.decideVisionAction(false, waitMs, false, 8));
    }

    @Test
    public void shortApproachRecoversOnceInsteadOfBlindFeeding() {
        // ftcsim, 2026-12-20: PathPlannerTestSim reached the loading
        // VISION decision ~24 in short of the shoot pose (approach
        // timeout in the slow plant), tag seen false, side switch
        // allowed, TEST clock effectively infinite -- and blind-fed
        // at a clamped 108 in table distance. No tag + switch
        // allowed + pose past the 7 in switch tolerance must
        // recover to the intended pose and re-decide, once.
        double waitMs = Constants.Tree.Shoot.VISION_WAIT_MS;
        assertEquals(TreeShooterCommands.VisionDecision.RECOVER,
                TreeShooterCommands.decideVisionAction(false, waitMs, false, 24, true, false));
        // Second short arrival: no recovery loop, blind fallback.
        assertEquals(TreeShooterCommands.VisionDecision.BLIND_FEED,
                TreeShooterCommands.decideVisionAction(false, waitMs, false, 24, true, true));
        // Already switched: post-switch arrival is verified by the
        // corridor command, so a far pose blind-feeds, no recovery.
        assertEquals(TreeShooterCommands.VisionDecision.BLIND_FEED,
                TreeShooterCommands.decideVisionAction(false, waitMs, true, 24, true, false));
        // Preloads never recover/switch.
        assertEquals(TreeShooterCommands.VisionDecision.BLIND_FEED,
                TreeShooterCommands.decideVisionAction(false, waitMs, false, 24, false, false));
        // Non-finite pose: no trustworthy transit start.
        assertEquals(TreeShooterCommands.VisionDecision.BLIND_FEED,
                TreeShooterCommands.decideVisionAction(false, waitMs, false, Double.NaN, true, false));
        // In tolerance still switches directly; tag still shoots.
        assertEquals(TreeShooterCommands.VisionDecision.SWITCH,
                TreeShooterCommands.decideVisionAction(false, waitMs, false, 7, true, false));
        assertEquals(TreeShooterCommands.VisionDecision.SHOOT,
                TreeShooterCommands.decideVisionAction(true, waitMs, false, 24, true, false));
        // Recovery is also immediate at elapsed 0.
        assertEquals(TreeShooterCommands.VisionDecision.RECOVER,
                TreeShooterCommands.decideVisionAction(false, 0, false, 24, true, false));
    }

    @Test
    public void recoveryOnlyStartsWhenRecoverySwitchFeedAndParkFit() {
        // 24 in short: recovery 24/25 + settle/vision 3.0 = 3.96 s
        // (vision wait cut to 1.5 s 2026-12-28), switch+feed 7.1 s,
        // park from garden ~4.83 s -> ~15.89 s.
        assertEquals(2.46, TreeShooterCommands.recoveryBudgetSeconds(24), 1e-9);
        assertFalse(TreeShooterCommands.recoveryFitsInTime(9.0, 24, 4.83));
        assertFalse(TreeShooterCommands.recoveryFitsInTime(12.88, 24, 4.83));
        assertTrue(TreeShooterCommands.recoveryFitsInTime(12.90, 24, 4.83));
        // TEST harness clock: always fits.
        assertTrue(TreeShooterCommands.recoveryFitsInTime(2.1474836425260496E9, 24, 4.83));
    }

    @Test
    public void gardenShootPoseHasNonzeroFlywheelSolutionForBothMotors() {
        // Garden shoot pose (40, 10, 65 deg), mirroring Constants.ShootPoses.garden
        // for RED, to the red untipped hive goal (58.75, 60): ~53.40 in.
        // The table must return a real spin-up target for both motors, not 0.
        ShotContext ctx = new ShotContext();
        ctx.robotPose = new Pose(40, 10, Math.toRadians(65));
        ctx.hiveState = Field.HiveState.UNTIPPED;
        ctx.allianceColor = AllianceColor.RED;
        ctx.sotm = false;
        ctx.dt = 0;
        assertEquals(53.40, ctx.distanceToTarget(), 0.01);
        ShotSolution solution = ShotCalculator.table().calculateShot(ctx);
        assertTrue(solution.flywheelTicksPerSecond > 0);
        assertTrue(solution.counterRollerTicksPerSecond > 0);
    }

    @Test
    public void distantApproachDoesNotBecomeStraightLineDriveToShootingPose() {
        Pose actual = new Pose(20, 30, 0);
        Pose target = new Pose(60, 120, 1);
        Pose hold = TreeShooterCommands.shootingHoldPose(actual, target);
        assertEquals(20, hold.x(), 0);
        assertEquals(30, hold.y(), 0);
        assertEquals(1, hold.heading(), 0);
        assertEquals(0, actual.distance(hold), 0);
    }

    @Test
    public void earlyEndShortApproachHoldsIntendedPoseSoSettleClosesTheGap() {
        // Auto review e9d0485 finding 1: the garden return
        // early-ends ~5.13 in short of the loading shoot pose and
        // settle is supposed to close the gap. Holding the actual
        // pose there left the arrival unverified and aborted the
        // control path. Within the early-end distance (6 in) and
        // the switch tolerance (7 in) the hold must be the
        // intended pose; past 7 in it stays the actual pose.
        Pose target = new Pose(58.75, 120, -Math.PI / 2);
        for (double shortIn : new double[]{5.13, 6.0, 7.0}) {
            Pose actual = new Pose(target.x(), target.y() - shortIn, 0);
            Pose hold = TreeShooterCommands.shootingHoldPose(actual, target);
            assertEquals("short by " + shortIn, target.x(), hold.x(), 0);
            assertEquals("short by " + shortIn, target.y(), hold.y(), 0);
            assertEquals(target.heading(), hold.heading(), 0);
        }
        Pose farActual = new Pose(target.x(), target.y() - 7.1, 0);
        Pose farHold = TreeShooterCommands.shootingHoldPose(farActual, target);
        assertEquals(farActual.x(), farHold.x(), 0);
        assertEquals(farActual.y(), farHold.y(), 0);
        assertEquals(target.heading(), farHold.heading(), 0);
    }

    @Test
    public void nearbyApproachUsesPlainPedroTargetNotHiddenBaseFields() {
        Pose actual = new Pose(60.5, 120, 0);
        Pose hold = TreeShooterCommands.shootingHoldPose(actual, new Pose(60, 120, 1));
        assertEquals(60, hold.x(), 0);
        assertEquals(120, hold.y(), 0);
        assertEquals(1, hold.heading(), 0);
        assertEquals(0.5, actual.distance(hold), 0);
    }

    private static final class SwitchRig {
        final FollowerTestRig drive = new FollowerTestRig();
        final FakeClock now = new FakeClock();
        final List<String> warnings = new ArrayList<>();
        final TreeShooterCommands.SideSwitchCommand command;

        SwitchRig(Position from) {
            drive.pose = Pose.fromPedro(TreeState.poseFor(from));
            command = new TreeShooterCommands.SideSwitchCommand(
                    drive.follower, from, warnings::add, now);
        }

        void settleCurrentHold() {
            drive.pose = drive.follower.holdPose;
            drive.follower.update(0.02);
            assertTrue(command.execute());
            now.add(150 * MS);
            drive.follower.update(0.02);
            command.execute();
        }

        void enterCorridor() {
            assertTrue(command.execute());
            settleCurrentHold();
            assertTrue(drive.follower.following());
        }
    }

    @Test
    public void sideSwitchRejectsUnverifiedOrNonfiniteStartWithoutClaimingArrival() {
        for (double offset : new double[]{8, Double.NaN}) {
            SwitchRig rig = new SwitchRig(Position.GARDEN_SHOOT);
            Pose start = Pose.fromPedro(rig.drive.pose);
            rig.drive.pose = new Pose(start.x() + offset, start.y(), start.heading());
            rig.command.execute();
            assertEquals(TreeShooterCommands.SwitchOutcome.ABORTED, rig.command.outcome());
            assertFalse(rig.command.reachedDestination());
            assertTrue(rig.drive.follower.idle());
            assertFalse(rig.warnings.isEmpty());
        }
    }

    @Test
    public void sideSwitchTurnCannotFinishFromBusyFlagOrOldCompletion() {
        SwitchRig rig = new SwitchRig(Position.GARDEN_SHOOT);
        rig.command.execute();
        rig.drive.busy = false;
        rig.drive.atEnd = true;
        rig.drive.progress = 1;
        rig.now.set((long) TreeShooterCommands.SWITCH_TURN_IN_TIMEOUT_MS * MS);
        rig.command.execute();
        assertEquals(TreeShooterCommands.SwitchOutcome.ABORTED, rig.command.outcome());
        assertTrue(rig.drive.follower.idle());
        assertFalse(rig.command.reachedDestination());
    }

    @Test
    public void sideSwitchStageTimeoutsCapNearTheCorridorBudget() {
        // Finding 8: stage timeouts summed to 16.5 s against the
        // 4.7 s corridor budget. The caps now sum near it (each
        // stage ~10% over its measured sim time: turn-in 1.68 s,
        // traverse ~2.0 s, arrival settle ~0.7 s).
        double sum = TreeShooterCommands.SWITCH_TURN_IN_TIMEOUT_MS
                + TreeShooterCommands.SWITCH_TRAVERSE_CAP_MS
                + TreeShooterCommands.SWITCH_ARRIVAL_SETTLE_TIMEOUT_MS;
        assertTrue("stage caps sum " + sum + " ms vs budget "
                        + Constants.Tree.SideSwitch.CORRIDOR_BUDGET_MS,
                sum <= Constants.Tree.SideSwitch.CORRIDOR_BUDGET_MS + 500);
        assertTrue(TreeShooterCommands.SWITCH_TRAVERSE_CAP_MS
                < Constants.Tree.SideSwitch.SWITCH_TRAVERSE_TIMEOUT_MS);
    }

    @Test
    public void sideSwitchStalledCorridorIsBoundedAndStopsControl() {
        SwitchRig rig = new SwitchRig(Position.GARDEN_SHOOT);
        rig.enterCorridor();
        // Advance exactly the capped traverse timeout.
        rig.now.add((long) TreeShooterCommands.SWITCH_TRAVERSE_CAP_MS * MS);
        rig.command.execute();
        assertEquals(TreeShooterCommands.SwitchOutcome.ABORTED, rig.command.outcome());
        assertTrue(rig.drive.follower.idle());
        assertTrue(rig.command.failureReason().contains("traversal timed out"));
        assertFalse(rig.command.reachedDestination());
    }

    @Test
    public void parametricEndFarFromDestinationAbortsInsteadOfCuttingAcrossField() {
        SwitchRig rig = new SwitchRig(Position.GARDEN_SHOOT);
        rig.enterCorridor();
        rig.drive.atEnd = true;
        rig.drive.progress = 1;
        rig.drive.follower.update(0.02);
        rig.command.execute();
        assertEquals(TreeShooterCommands.SwitchOutcome.ABORTED, rig.command.outcome());
        assertFalse(rig.command.reachedDestination());
        assertTrue(rig.drive.follower.idle());
        assertTrue(rig.command.failureReason().contains("without measured destination"));
    }

    @Test
    public void replacedCorridorControlAbortsInsteadOfResumingOrShooting() {
        SwitchRig rig = new SwitchRig(Position.GARDEN_SHOOT);
        rig.enterCorridor();
        rig.drive.follower.manual(0, 0, 0);
        rig.command.execute();
        assertEquals(TreeShooterCommands.SwitchOutcome.ABORTED, rig.command.outcome());
        assertTrue(rig.drive.follower.idle());
        assertFalse(rig.command.reachedDestination());
    }

    @Test public void anExplicitMidCorridorStopAbortsImmediatelyRatherThanWaitingTheTraverseTimeout() {
        SwitchRig rig = new SwitchRig(Position.GARDEN_SHOOT);
        rig.enterCorridor();
        rig.drive.progress = 0.4;
        rig.drive.follower.update(0.02);
        rig.drive.follower.stop();
        rig.command.execute();
        assertEquals(TreeShooterCommands.SwitchOutcome.ABORTED, rig.command.outcome());
        assertFalse(rig.command.reachedDestination());
    }

    @Test public void bothSideSwitchDirectionsClearTheHiveWithTheWholeBodyForBothAlliances() {
        org.locationtech.jts.geom.Geometry hives = Field.geometryFactory.createPolygon(
                Constants.FieldCoordinates.westHiveBase()).union(Field.geometryFactory.createPolygon(
                Constants.FieldCoordinates.eastHiveBase()));
        for (AllianceColor color : new AllianceColor[]{AllianceColor.RED, AllianceColor.BLUE}) {
            CommonKt.init(color);
            Field field = new Field(color, 17, 17);
            for (Position from : new Position[]{Position.GARDEN_SHOOT, Position.LOADING_SHOOT}) {
                SwitchRig rig = new SwitchRig(from);
                rig.enterCorridor();
                com.pedropathing.paths.Path path = rig.drive.follower.currentPath();
                for (int sample = 0; sample <= 1000; sample++) {
                    Pose pose = Pose.fromPedro(path.get(sample / 1000.0));
                    assertFalse(color + " " + from + " intersects hive at " + sample + ": " + pose,
                            hives.intersects(field.createRobotGeom(pose)));
                }
            }
        }
    }

    @Test
    public void sideSwitchPathNeverOvershootsPastItsEndpointsOrFlipsHeading() {
        // Regression (2026-12-20): the Paths.through Bezier through
        // the corridor points overshot 13.6 in past the loading pose
        // with a heading-flip cusp at t~0.12; from loading the
        // follower oscillated at the cusp until the traverse timeout,
        // so Garden Solo parked without ever completing the switch.
        // The polyline must stay inside the endpoints'/waypoints'
        // bounding box and its heading must never step by 90+ deg.
        for (AllianceColor color : new AllianceColor[]{AllianceColor.RED, AllianceColor.BLUE}) {
            CommonKt.init(color);
            for (Position from : new Position[]{Position.GARDEN_SHOOT, Position.LOADING_SHOOT}) {
                SwitchRig rig = new SwitchRig(from);
                rig.enterCorridor();
                com.pedropathing.paths.Path path = rig.drive.follower.currentPath();
                Pose[] corners = {
                        TreeState.poseFor(from),
                        Constants.PathPoses.underHiveSouth,
                        Constants.PathPoses.underHiveNorth,
                        TreeState.poseFor(TreeState.otherShootPosition(from))};
                double minX = Double.MAX_VALUE, maxX = -Double.MAX_VALUE;
                double minY = Double.MAX_VALUE, maxY = -Double.MAX_VALUE;
                for (Pose corner : corners) {
                    minX = Math.min(minX, corner.x()); maxX = Math.max(maxX, corner.x());
                    minY = Math.min(minY, corner.y()); maxY = Math.max(maxY, corner.y());
                }
                double previousHeading = Pose.fromPedro(path.get(0)).heading();
                for (int sample = 0; sample <= 1000; sample++) {
                    Pose pose = Pose.fromPedro(path.get(sample / 1000.0));
                    assertTrue(color + " " + from + " overshoots at " + sample + ": " + pose,
                            pose.x() >= minX - 1e-6 && pose.x() <= maxX + 1e-6
                                    && pose.y() >= minY - 1e-6 && pose.y() <= maxY + 1e-6);
                    double step = Math.abs(Math.atan2(
                            Math.sin(pose.heading() - previousHeading),
                            Math.cos(pose.heading() - previousHeading)));
                    assertTrue(color + " " + from + " heading flips at " + sample,
                            step < Math.PI / 2);
                    previousHeading = pose.heading();
                }
            }
        }
    }

    @Test
    public void interruptedSwitchStopsWithoutSuccessfulDestinationOutcome() {
        SwitchRig rig = new SwitchRig(Position.LOADING_SHOOT);
        rig.enterCorridor();
        rig.command.invalidate();
        assertEquals(TreeShooterCommands.SwitchOutcome.INTERRUPTED, rig.command.outcome());
        assertFalse(rig.command.reachedDestination());
        assertTrue(rig.drive.follower.idle());
    }

    @Test
    public void bothSwitchDirectionsRequireArrivalAndFinalHeadingDwell() {
        for (Position from : new Position[]{Position.GARDEN_SHOOT, Position.LOADING_SHOOT}) {
            SwitchRig rig = new SwitchRig(from);
            rig.enterCorridor();
            rig.drive.pose = rig.drive.follower.currentPath().endPose();
            rig.drive.progress = 1;
            rig.drive.atEnd = true;
            rig.drive.follower.update(0.02);
            rig.command.execute();
            assertEquals(rig.command.failureReason() + " actual=" + rig.drive.pose
                            + " target=" + TreeState.poseFor(TreeState.otherShootPosition(from)),
                    TreeShooterCommands.SwitchOutcome.RUNNING,
                    rig.command.outcome());
            assertFalse(rig.command.reachedDestination());
            // One arrival-settle dwell on the destination pose
            // completes the switch: the old stage-3 re-hold of the
            // identical pose is removed (finding 8).
            rig.settleCurrentHold();
            assertEquals(TreeShooterCommands.SwitchOutcome.REACHED, rig.command.outcome());
            assertTrue(rig.command.reachedDestination());
            assertTrue(rig.warnings.isEmpty());
        }
    }

    @Test
    public void readinessRequiresContinuous150MillisecondDwell() {
        TreeShooterCommands.SettleWindow window = new TreeShooterCommands.SettleWindow(0, 1500);

        assertFalse(window.settled(true, 0));
        assertFalse(window.settled(true, 149 * MS));
        assertFalse(window.settled(true, 150 * MS - 1));
        assertTrue(window.settled(true, 150 * MS));
        assertTrue(window.settled(true, 151 * MS));
    }

    @Test
    public void dwellStartsAtFirstReadySampleNotWindowCreation() {
        TreeShooterCommands.SettleWindow window = new TreeShooterCommands.SettleWindow(0, 1500);

        assertFalse(window.settled(false, 0));
        assertFalse(window.settled(false, 500 * MS));
        assertFalse(window.settled(true, 1000 * MS));
        assertFalse(window.settled(true, 1150 * MS - 1));
        assertTrue(window.settled(true, 1150 * MS));
    }

    @Test
    public void badSampleDiscardsEntirePreviousDwell() {
        TreeShooterCommands.SettleWindow window = new TreeShooterCommands.SettleWindow(0, 1500);

        assertFalse(window.settled(true, 0));
        assertFalse(window.settled(true, 149 * MS));
        assertFalse(window.settled(false, 150 * MS));
        assertFalse(window.settled(false, 300 * MS));
        assertFalse(window.settled(true, 400 * MS));
        assertFalse(window.settled(true, 550 * MS - 1));
        assertTrue(window.settled(true, 550 * MS));
    }

    @Test
    public void badSampleAlsoRevokesPreviouslySettledState() {
        TreeShooterCommands.SettleWindow window = new TreeShooterCommands.SettleWindow(0, 1500);

        assertFalse(window.settled(true, 0));
        assertTrue(window.settled(true, 150 * MS));
        assertFalse(window.settled(false, 151 * MS));
        assertFalse(window.settled(true, 152 * MS));
        assertFalse(window.settled(true, 302 * MS - 1));
        assertTrue(window.settled(true, 302 * MS));
    }

    @Test
    public void repeatedSamplesAtSameTimeCannotAccumulateDwell() {
        TreeShooterCommands.SettleWindow window = new TreeShooterCommands.SettleWindow(0, 1500);

        for (int sample = 0; sample < 200; sample++) {
            assertFalse(window.settled(true, 100 * MS));
        }
        assertFalse(window.settled(true, 250 * MS - 1));
        assertTrue(window.settled(true, 250 * MS));
    }

    @Test
    public void timeoutIsBoundedAtExactDeadlineEvenWithoutReadiness() {
        long start = 25 * MS;
        TreeShooterCommands.SettleWindow window = new TreeShooterCommands.SettleWindow(start, 1500);

        assertFalse(window.timedOut(start));
        assertFalse(window.settled(false, start + 1499 * MS));
        assertFalse(window.timedOut(start + 1500 * MS - 1));
        assertTrue(window.timedOut(start + 1500 * MS));
        assertFalse(window.settled(false, start + 1500 * MS));
        assertTrue(window.timedOut(start + 2000 * MS));
    }

    @Test
    public void readinessFlappingNeverExtendsOriginalTimeout() {
        TreeShooterCommands.SettleWindow window = new TreeShooterCommands.SettleWindow(0, 1500);

        for (int millis = 0; millis < 1500; millis += 50) {
            assertFalse(window.settled(millis % 100 == 0, millis * MS));
            assertFalse(window.timedOut(millis * MS));
        }
        assertFalse(window.settled(true, 1500 * MS));
        assertTrue(window.timedOut(1500 * MS));
    }

    @Test
    public void timeoutPreservesFractionalMilliseconds() {
        TreeShooterCommands.SettleWindow window = new TreeShooterCommands.SettleWindow(0, 1500.5);

        assertFalse(window.timedOut(1500 * MS));
        assertFalse(window.timedOut(1500 * MS + MS / 2 - 1));
        assertTrue(window.timedOut(1500 * MS + MS / 2));
    }

    @Test
    public void monotonicNanosecondWrapPreservesDwellAndTimeout() {
        long start = Long.MAX_VALUE - 75 * MS;
        TreeShooterCommands.SettleWindow window = new TreeShooterCommands.SettleWindow(start, 1500);

        assertFalse(window.settled(true, start));
        assertFalse(window.settled(true, start + 150 * MS - 1));
        assertTrue(window.settled(true, start + 150 * MS));
        assertFalse(window.timedOut(start + 1500 * MS - 1));
        assertTrue(window.timedOut(start + 1500 * MS));
    }

    @Test
    public void badSampleAcrossMonotonicWrapStillRestartsDwell() {
        long start = Long.MAX_VALUE - 75 * MS;
        TreeShooterCommands.SettleWindow window = new TreeShooterCommands.SettleWindow(start, 1500);

        assertFalse(window.settled(true, start));
        assertFalse(window.settled(false, start + 100 * MS));
        assertFalse(window.settled(true, start + 110 * MS));
        assertFalse(window.settled(true, start + 260 * MS - 1));
        assertTrue(window.settled(true, start + 260 * MS));
    }

    @Test
    public void negativeNanosecondOriginIsNotAnUnstartedSentinel() {
        long start = -1000 * MS;
        TreeShooterCommands.SettleWindow window = new TreeShooterCommands.SettleWindow(start, 1500);

        assertFalse(window.settled(true, start));
        assertFalse(window.settled(true, start + 150 * MS - 1));
        assertTrue(window.settled(true, start + 150 * MS));
        assertFalse(window.timedOut(start + 1500 * MS - 1));
        assertTrue(window.timedOut(start + 1500 * MS));
    }
}
