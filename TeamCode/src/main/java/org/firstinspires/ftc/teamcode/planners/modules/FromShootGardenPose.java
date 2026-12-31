package org.firstinspires.ftc.teamcode.planners.modules;

import androidx.annotation.NonNull;

import com.pedropathing.api.Paths;
import com.pedropathing.paths.Path;
import com.rmsftc.cmd1.cmd.Command;
import com.rmsftc.cmd1.cmd.Commands;


import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.planners.CommonKt;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.PathPlanner;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.commands.DrivetrainCommands;
import org.firstinspires.ftc.teamcode.planners.commands.ShooterCommands;
import org.firstinspires.ftc.teamcode.util.game.Field;
import com.rmsftc.utils.math.Pose;

public class FromShootGardenPose {
    /**
     * Shared north-flower approach from the garden shoot pose, through
     * the corridor between the hive bases. Both garden-start north
     * flower legs use it; only their returns differ. The sequence
     * turns in place most of the way to north (90) first; this
     * path's blend starts at that turn-most heading and finishes
     * the turn while driving in (2026-12-28). Whole-body (17x17)
     * hive-base clearance is ~1.3 in red / ~2.7 in blue; the control
     * point bows the curve east of the corridor centre to get it
     * (see Constants.PathPoses.northFlowerFromGarden).
     */
    static Path northFlowerFromGardenApproach(Pose startPose) {
        return Paths
                .curve(startPose, Constants.PathPoses.northFlowerFromGarden, Constants.IntakePoses.northFlower)
                .heading(CommonKt.linearHeadingBlend(CommonKt.flowerTurnMostHeading(startPose.heading(), Constants.IntakePoses.northFlower.heading()), Constants.IntakePoses.northFlower.heading()));
    }

    /**
     * Shared garden-intake return to the loading shoot pose, up the
     * west side past the hive then across the top. Used by both
     * garden-intake legs that end at loading, whichever side they
     * started from. Whole-body (17x17) hive-base clearance is
     * verified in HiveBaseClearanceTest (see
     * Constants.PathPoses.gardenToLoading).
     */
    static Path gardenToLoadingReturn() {
        return Paths
                .curve(Constants.IntakePoses.gardenEnd, Constants.PathPoses.gardenToLoading, Constants.ShootPoses.loading)
                // Reverse tangent blended to the loading heading from
                // t=0.5 (2026-12-28; was a snap at t=0.8): arrives
                // facing the hive, no corner-facing timeout stop.
                .heading(CommonKt.blendedTangentHeading(Constants.ShootPoses.loading.heading(), true));
    }

    /**
     * Shared partner-preload approach from the garden shoot pose, up
     * the west side to the sweep start. Both garden-start partner legs
     * use it; only their returns differ.
     */
    static Path partnerApproachFromGardenPath(Pose startPose) {
        // Oriented-body clearance to the west hive base: 11.7 in (min at
        // t=0.42, center (24.9, 42.9); blue mirrors to 10.8 in); to the
        // red loading zone: 16.7 in. Hive clearance is the oriented
        // 17x17 in body sampled along the path (HiveBaseClearanceTest).
        // The curve is ~65 in under the 5 s approach timeout.
        return Paths
                .curve(startPose, Constants.PathPoses.partnerApproachFromGarden, Constants.PathPoses.partnerSweepStart)
                .heading(CommonKt.fastInterpolationDegraded(Constants.PathPoses.partnerSweepStart.heading(), Constants.Values.gardenIntakeConstantTValue, false));
    }

    public static class ToIntakeFromWestFlower extends PathPlanner {
        Path toFlower;
        Path back;

        public ToIntakeFromWestFlower(Robot robot) {
            super(robot, robot.follower, robot.shooter, robot.transfer, robot.intake);
        }

        @Override
        public Pose getEndPose() {
            return Constants.ShootPoses.garden;
        }

        @Override
        public Position from() {
            return Position.GARDEN_SHOOT;
        }

        @Override
        public Position to() {
            return Position.GARDEN_SHOOT;
        }

        /** Heading to turn to before shooting; a subclass ending at the
         * loading shoot pose overrides this. */
        protected double shootHeading() {
            return Constants.ShootPoses.garden.heading();
        }

        /**
         * Hive state to wait for before shooting. The garden shoot wants
         * UNTIPPED; a subclass that ends at the loading shoot pose
         * overrides this to TIPPED.
         */
        protected Field.HiveState lineupState() {
            return Field.HiveState.UNTIPPED;
        }

        /** Follow timeout for the outbound leg; a subclass whose
         * outbound curve is a long crossed segment overrides this to
         * crossedFollowTimeoutMs / longCrossedFollowTimeoutMs. */
        protected double outboundFollowTimeoutMs() {
            return Constants.Timings.flowerFollowTimeoutMs;
        }

        /** Follow timeout for the return leg; a subclass whose return
         * curve is a long crossed segment overrides this to
         * crossedFollowTimeoutMs / longCrossedFollowTimeoutMs. */
        protected double returnFollowTimeoutMs() {
            return Constants.Timings.flowerFollowTimeoutMs;
        }

        @Override
        protected Command buildCommand() {
            return Commands.sequence(
                    Commands.runOnce(robot.intake::setFullPower),
                    // Flower motion (2026-12-28, Shlok): deployer
                    // down (no pause), turn in place most of the
                    // way to west (180), drive in full speed while
                    // finishing the turn, jiggle +/-30 x3, drive
                    // back turning to the shoot heading, heading
                    // finish gate, then raise the deployer.
                    ShooterCommands.lowerDeployerForFlower(robot),
                    DrivetrainCommands.turnMostToFlowerHeading(robot, toString(), Constants.IntakePoses.westFlower.heading(), robot.clock),
                    DrivetrainCommands.followForFlowerIntake(robot, toString(), () -> toFlower, outboundFollowTimeoutMs(), 0, robot.clock),
                    DrivetrainCommands.jiggleAtFlower(robot, toString(), Constants.IntakePoses.westFlower.heading(), robot.clock),
                    ShooterCommands.warmUpArducam(robot),
                    DrivetrainCommands.followWithTimeout(robot, toString(), () -> back, returnFollowTimeoutMs(), robot.clock),
                    DrivetrainCommands.headingFinish(robot, toString(), shootHeading(), Constants.Timings.flowerTurnTimeoutMs, robot.clock),
                    ShooterCommands.raiseDeployerAfterFlowerReturn(robot),
                    ShooterCommands.waitForHiveLineup(robot, lineupState()),
                    ShooterCommands.shootAllPollen(robot)
            ).finallyDo(() -> {
                robot.intake.setDeployed(false);
                ShooterCommands.releaseArducam(robot);
            });
        }

        @Override
        protected void buildPaths() {
            // Whole-body hive-base clearance: 10.0 in out / 12.0 in back
            // red, 8.1 / 10.2 in blue (HiveBaseClearanceTest).
            toFlower = Paths
                    .curve(startPose, Constants.PathPoses.westFlowerFromGarden, Constants.IntakePoses.westFlower)
                    .heading(CommonKt.linearHeadingBlend(CommonKt.flowerTurnMostHeading(startPose.heading(), Constants.IntakePoses.westFlower.heading()), Constants.IntakePoses.westFlower.heading()));
            back = Paths
                    .curve(Constants.IntakePoses.westFlower, Constants.PathPoses.westFlowerReturn, Constants.ShootPoses.garden)
                    .heading(CommonKt.linearHeadingBlend(Constants.IntakePoses.westFlower.heading(), shootHeading()));
        }

        @NonNull
        @Override
        public String toString() {
            return "From Shoot Garden Pose to Intake West Flower";
        }
    }

    /**
     * West flower intake that ends at the loading shoot pose instead of
     * the garden one. Extends ToIntakeFromWestFlower: the outbound leg
     * and the run sequence are identical, so only the return leg is
     * replaced (the inherited {@code back} field is reused for the
     * loading return) and the end pose, shoot heading and lineup state
     * are flipped.
     */
    public static class ToIntakeWestFlowerToLoading extends ToIntakeFromWestFlower {
        public ToIntakeWestFlowerToLoading(Robot robot) {
            super(robot);
        }

        @Override
        public Pose getEndPose() {
            return Constants.ShootPoses.loading;
        }

        @Override
        public Position to() {
            return Position.LOADING_SHOOT;
        }

        @Override
        protected double shootHeading() {
            return Constants.ShootPoses.loading.heading();
        }

        @Override
        protected Field.HiveState lineupState() {
            return Field.HiveState.TIPPED;
        }

        @Override
        protected double returnFollowTimeoutMs() {
            // 100.8 in return curve: 28.8 in/s average at 3.5 s.
            return Constants.Timings.crossedFollowTimeoutMs;
        }

        @Override
        protected void buildPaths() {
            super.buildPaths();
            // Up the west side, then across the top to the loading shoot
            // pose. Single smooth curve; whole-body clearance to the west
            // hive base: 5.8 in (min at t=0.63, center (32.7, 107.8)
            // rounding the base's north-west corner; blue mirrors to
            // 7.4 in; HiveBaseClearanceTest). Reverse tangential
            // interpolation like the other long cross-field returns -- the nose trails south then
            // west, away from the hive -- so the sequence's turn step
            // only settles to the loading heading. The heading still
            // swings ~90 degrees off the west flower heading as the
            // follow starts; that happens beside the west wall, far
            // from the hive.
            back = Paths
                    .curve(Constants.IntakePoses.westFlower, Constants.PathPoses.westFlowerToLoading, Constants.ShootPoses.loading)
                    .heading(CommonKt.blendedTangentHeading(Constants.ShootPoses.loading.heading(), true));
        }

        @NonNull
        @Override
        public String toString() {
            return "From Shoot Garden Pose to Intake West Flower to Loading";
        }
    }

    /**
     * North flower intake from the garden shoot pose. Extends
     * ToIntakeFromNorthFlower (loading shoot version): the return leg,
     * the run sequence, the lineup state (TIPPED) and the end pose are
     * identical, so only the outbound leg is replaced -- the approach to
     * the flower goes through the corridor between the hive bases instead
     * of the short hop from the loading shoot pose.
     */
    public static class ToIntakeNorthFlowerToLoading extends FromShootLoadingPose.ToIntakeFromNorthFlower {
        public ToIntakeNorthFlowerToLoading(Robot robot) {
            super(robot);
        }

        @Override
        public Position from() {
            return Position.GARDEN_SHOOT;
        }

        @Override
        protected double outboundFollowTimeoutMs() {
            // 125.7 in corridor outbound: 21.0 in/s average at the 6 s
            // long-crossed timeout.
            return Constants.Timings.longCrossedFollowTimeoutMs;
        }

        @Override
        protected void buildPaths() {
            super.buildPaths();
            // Through the corridor between the hive bases, bowing east so
            // the whole body clears the base corners: 1.5 in red /
            // 1.6 in blue out, 5.4 / 7.9 in on the short return
            // (HiveBaseClearanceTest).
            toFlower = northFlowerFromGardenApproach(startPose);
        }

        @NonNull
        @Override
        public String toString() {
            return "From Shoot Garden Pose to Intake North Flower to Loading";
        }
    }

    /**
     * North flower intake from the garden shoot pose, ending back at
     * the garden shoot pose. Extends the loading-start north-to-garden
     * leg: the return leg, the run sequence, the lineup state
     * (UNTIPPED) and the end pose are identical, so only the outbound
     * leg is replaced with the shared corridor approach.
     */
    public static class ToIntakeNorthFlowerToGarden
            extends FromShootLoadingPose.ToIntakeFromNorthFlowerToGarden {
        public ToIntakeNorthFlowerToGarden(Robot robot) {
            super(robot);
        }

        @Override
        public Position from() {
            return Position.GARDEN_SHOOT;
        }

        @Override
        protected double outboundFollowTimeoutMs() {
            // 125.7 in corridor outbound: 21.0 in/s average at the 6 s
            // long-crossed timeout. The 118.2 in return's long-crossed
            // timeout is inherited from
            // ToIntakeFromNorthFlowerToGarden.
            return Constants.Timings.longCrossedFollowTimeoutMs;
        }

        @Override
        protected void buildPaths() {
            super.buildPaths();
            toFlower = northFlowerFromGardenApproach(startPose);
        }

        @NonNull
        @Override
        public String toString() {
            return "From Shoot Garden Pose to Intake North Flower to Garden";
        }
    }

    /**
     * Garden intake that ends at the loading shoot pose instead of the
     * garden one. Extends ToIntakeGarden: the outbound leg, the run
     * sequence and the power change are identical, so only the return leg
     * is replaced (the inherited {@code back} field is reused for the
     * loading return) and the end pose + lineup state are flipped.
     */
    public static class ToIntakeGardenToLoading extends ToIntakeGarden {
        public ToIntakeGardenToLoading(Robot robot) {
            super(robot);
        }

        @Override
        public Pose getEndPose() {
            return Constants.ShootPoses.loading;
        }

        @Override
        public Position to() {
            return Position.LOADING_SHOOT;
        }

        @Override
        protected Field.HiveState lineupState() {
            return Field.HiveState.TIPPED;
        }

        @Override
        protected double shootHeading() {
            return Constants.ShootPoses.loading.heading();
        }

        @Override
        protected double returnFollowTimeoutMs() {
            // 138.3 in return curve: 23.1 in/s average at the 6 s
            // long-crossed timeout.
            return Constants.Timings.longCrossedFollowTimeoutMs;
        }

        @Override
        protected void buildPaths() {
            super.buildPaths();
            // Up the west side past the hive, then across the top to the
            // loading shoot pose. Single smooth curve (passes (16.4, 54.9)
            // at t=0.25, (28.7, 92.8) at t=0.5, (42.8, 114.4) at t=0.75);
            // whole-body clearance to the west hive base is 1.8 in red /
            // 3.1 in blue rounding its north-west corner
            // (HiveBaseClearanceTest) -- the centre line alone staying
            // west of the base was not enough. Reverse tangential
            // interpolation so the robot backs up the west side instead
            // of spinning 180 degrees after the garden intake.
            back = gardenToLoadingReturn();
        }

        @NonNull
        @Override
        public String toString() {
            return "From Shoot Garden Pose to Intake Garden to Loading";
        }
    }

    public static class ToIntakeGarden extends PathPlanner {
        Path toGarden;
        Path back;

        public ToIntakeGarden(Robot robot) {
            super(robot, robot.follower, robot.shooter, robot.transfer, robot.intake);
        }

        @Override
        public Pose getEndPose() {
            return Constants.ShootPoses.garden;
        }

        @Override
        public Position from() {
            return Position.GARDEN_SHOOT;
        }

        @Override
        public Position to() {
            return Position.GARDEN_SHOOT;
        }

        /**
         * Hive state to wait for before shooting. The garden shoot wants
         * UNTIPPED; a subclass that ends at the loading shoot pose
         * overrides this to TIPPED.
         */
        protected Field.HiveState lineupState() {
            return Field.HiveState.UNTIPPED;
        }

        /** Heading to turn to before lineup; a subclass ending at the
         * loading shoot pose overrides this. The return's reverse
         * tangent faces the corner until t=0.8, then snaps -- without
         * this turn a timeout stop (or heading lag) leaves the robot
         * facing away during lineup, like the flower legs already
         * guard against (2026-12-28). */
        protected double shootHeading() {
            return Constants.ShootPoses.garden.heading();
        }

        /** Follow timeout for the outbound leg; a subclass whose
         * outbound curve is a long crossed segment overrides this to
         * longCrossedFollowTimeoutMs. */
        protected double outboundFollowTimeoutMs() {
            return Constants.Timings.gardenIntakeTimeoutMs;
        }

        /** Follow timeout for the return leg; a subclass whose return
         * curve is a long crossed segment overrides this to
         * longCrossedFollowTimeoutMs. */
        protected double returnFollowTimeoutMs() {
            return Constants.Timings.gardenIntakeTimeoutMs;
        }

        @Override
        protected Command buildCommand() {
            return Commands.sequence(
                    Commands.runOnce(robot.intake::setFullPower),
                    DrivetrainCommands.followForIntake(robot, toString(), () -> toGarden,
                            outboundFollowTimeoutMs(), Constants.Timings.gardenIntakeTimeMs, robot.clock),
                    // Bounded like the tree version: an unbounded
                    // follow() would hang the whole auto on a wedged robot
                    // until the 5 s park window.
                    ShooterCommands.warmUpArducam(robot),
                    DrivetrainCommands.followWithTimeout(robot, toString(), () -> back, returnFollowTimeoutMs(), robot.clock),
                    DrivetrainCommands.headingFinish(robot, toString(), shootHeading(), Constants.Timings.flowerTurnTimeoutMs, robot.clock),
                    ShooterCommands.lineupAndShootIfAtPose(robot, toString(), getEndPose(), lineupState())
            ).finallyDo(() -> ShooterCommands.releaseArducam(robot));
        }

        @Override
        protected void buildPaths() {
            toGarden = Paths
                    .curve(startPose, Constants.IntakePoses.gardenControl1, Constants.IntakePoses.gardenEnd)
                    .heading(CommonKt.blendedTangentHeading(Constants.IntakePoses.gardenEnd.heading(), false));
            back = Paths
                    .curve(Constants.IntakePoses.gardenEnd, Constants.IntakePoses.gardenControl1, Constants.ShootPoses.garden)
                    .heading(CommonKt.blendedTangentHeading(Constants.ShootPoses.garden.heading(), true));
        }

        @NonNull
        @Override
        public String toString() {
            return "From Shoot Garden Pose to Intake Garden";
        }
    }

    /**
     * Partner-preload sweep from the garden shoot pose, ending back at
     * the garden shoot pose. Extends the loading-start partner leg:
     * the sweep, the return leg, the run sequence, the lineup state
     * (UNTIPPED) and the end pose are identical, so only the approach
     * is replaced with the shared garden-side approach.
     */
    public static class ToIntakePartnerPreloadsToGarden
            extends FromShootLoadingPose.ToIntakePartnerPreloadsToGarden {
        public ToIntakePartnerPreloadsToGarden(Robot robot) {
            super(robot);
        }

        @Override
        public Position from() {
            return Position.GARDEN_SHOOT;
        }

        @Override
        protected void buildPaths() {
            super.buildPaths();
            toSweepStart = partnerApproachFromGardenPath(startPose);
        }

        @NonNull
        @Override
        public String toString() {
            return "From Shoot Garden Pose to Intake Partner Preloads to Garden";
        }
    }

    /**
     * Partner-preload sweep from the garden shoot pose, ending at the
     * loading shoot pose. Extends the loading-start partner-to-loading
     * leg: the sweep, the return leg, the run sequence, the lineup
     * state (TIPPED) and the end pose are identical, so only the
     * approach is replaced with the shared garden-side approach.
     */
    public static class ToIntakePartnerPreloadsToLoading
            extends FromShootLoadingPose.ToIntakePartnerPreloadsToLoading {
        public ToIntakePartnerPreloadsToLoading(Robot robot) {
            super(robot);
        }

        @Override
        public Position from() {
            return Position.GARDEN_SHOOT;
        }

        @Override
        protected void buildPaths() {
            super.buildPaths();
            toSweepStart = partnerApproachFromGardenPath(startPose);
        }

        @NonNull
        @Override
        public String toString() {
            return "From Shoot Garden Pose to Intake Partner Preloads to Loading";
        }
    }
}
