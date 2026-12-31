package org.firstinspires.ftc.teamcode.planners.modules;

import androidx.annotation.NonNull;

import com.pedropathing.api.Paths;
import com.pedropathing.paths.Path;
import com.rmsftc.cmd1.cmd.Command;
import com.rmsftc.cmd1.cmd.Commands;
import com.rmsftc.cmd1.cmd.WaitCommand;


import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.planners.CommonKt;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.PathPlanner;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.commands.DrivetrainCommands;
import org.firstinspires.ftc.teamcode.planners.commands.ShooterCommands;
import org.firstinspires.ftc.teamcode.util.game.Field;
import com.rmsftc.utils.math.Pose;

public class FromShootLoadingPose {
    /**
     * Shared west-flower approach from the loading shoot pose, the long
     * diagonal down the west side. Both loading-start west flower legs
     * use it; only their returns differ. The sequence turns in
     * place most of the way to west (180) first; this path's blend
     * starts at that turn-most heading and finishes the turn
     * while driving in (2026-12-28).
     */
    static Path westFlowerFromLoadingApproach(Pose startPose) {
        return Paths
                .curve(startPose, Constants.PathPoses.westFlowerFromLoading, Constants.IntakePoses.westFlower)
                .heading(CommonKt.linearHeadingBlend(CommonKt.flowerTurnMostHeading(startPose.heading(), Constants.IntakePoses.westFlower.heading()), Constants.IntakePoses.westFlower.heading()));
    }

    public static class ToIntakeFromNorthFlower extends PathPlanner {
        Path toFlower;
        Path back;

        public ToIntakeFromNorthFlower(Robot robot) {
            super(robot, robot.follower, robot.shooter, robot.transfer, robot.intake);
        }

        @Override
        public Pose getEndPose() {
            return Constants.ShootPoses.loading;
        }

        @Override
        public Position from() {
            return Position.LOADING_SHOOT;
        }

        @Override
        public Position to() {
            return Position.LOADING_SHOOT;
        }

        /** Heading to turn to before shooting; a subclass ending at the
         * garden shoot pose overrides this. */
        protected double shootHeading() {
            return Constants.ShootPoses.loading.heading();
        }

        /**
         * Hive state to wait for before shooting. The loading shoot wants
         * TIPPED; a subclass that ends at the garden shoot pose
         * overrides this to UNTIPPED.
         */
        protected Field.HiveState lineupState() {
            return Field.HiveState.TIPPED;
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
                    // way to north (90), drive in full speed while
                    // finishing the turn, jiggle +/-30 x3, drive
                    // back turning to the shoot heading, heading
                    // finish gate, then raise the deployer.
                    ShooterCommands.lowerDeployerForFlower(robot),
                    DrivetrainCommands.turnMostToFlowerHeading(robot, toString(), Constants.IntakePoses.northFlower.heading(), robot.clock),
                    DrivetrainCommands.followForFlowerIntake(robot, toString(), () -> toFlower, outboundFollowTimeoutMs(), 0, robot.clock),
                    DrivetrainCommands.jiggleAtFlower(robot, toString(), Constants.IntakePoses.northFlower.heading(), robot.clock),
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
            // Short hop north; whole-body hive-base clearance 7.7 in out /
            // 5.4 in back red, 10.2 / 7.9 in blue (HiveBaseClearanceTest).
            // Turn-most in place first (2026-12-28): -90 -> 60 in
            // place, blend 60 -> 90 while driving in, 90 -> shoot
            // heading back. Blend completes by t=0.5, so arrival is
            // constant-heading. The clearance above is sampled with the
            // blend heading, so it already covers the square body
            // rotating through intermediate headings.
            toFlower = Paths
                    .curve(startPose, Constants.PathPoses.northFlowerFromLoading, Constants.IntakePoses.northFlower)
                    .heading(CommonKt.linearHeadingBlend(CommonKt.flowerTurnMostHeading(startPose.heading(), Constants.IntakePoses.northFlower.heading()), Constants.IntakePoses.northFlower.heading()));
            back = Paths
                    .curve(Constants.IntakePoses.northFlower, Constants.PathPoses.northFlowerFromLoading, Constants.ShootPoses.loading)
                    .heading(CommonKt.linearHeadingBlend(Constants.IntakePoses.northFlower.heading(), shootHeading()));
        }

        @NonNull
        @Override
        public String toString() {
            return "From Shoot Loading Pose to Intake North Flower";
        }
    }

    /**
     * North flower intake that ends at the garden shoot pose instead of
     * the loading one. Extends ToIntakeFromNorthFlower: the outbound leg
     * and the run sequence are identical, so only the return leg is
     * replaced (the inherited {@code back} field is reused for the
     * garden return) and the end pose, shoot heading and lineup state
     * are flipped.
     */
    public static class ToIntakeFromNorthFlowerToGarden extends ToIntakeFromNorthFlower {
        public ToIntakeFromNorthFlowerToGarden(Robot robot) {
            super(robot);
        }

        @Override
        public Pose getEndPose() {
            return Constants.ShootPoses.garden;
        }

        @Override
        public Position to() {
            return Position.GARDEN_SHOOT;
        }

        @Override
        protected double shootHeading() {
            return Constants.ShootPoses.garden.heading();
        }

        @Override
        protected Field.HiveState lineupState() {
            return Field.HiveState.UNTIPPED;
        }

        @Override
        protected double returnFollowTimeoutMs() {
            // 118.2 in return curve: 33.8 in/s average at 3.5 s,
            // 23.6 in/s at 5 s.
            return Constants.Timings.longCrossedFollowTimeoutMs;
        }

        @Override
        protected void buildPaths() {
            super.buildPaths();
            // Down the west side past the hive, then east along the
            // bottom to the garden shoot pose. Single smooth curve;
            // whole-body clearance to the west hive base: 5.1 in (min at
            // t=0.77, center (28.9, 41.8) on the south stretch, heading
            // blending to the garden heading; blue mirrors to 4.4 in;
            // HiveBaseClearanceTest). Reverse
            // tangential interpolation like the other long cross-field
            // returns -- the nose trails north-east then east, away
            // from the hive -- so the sequence's turn step only settles
            // to the garden heading. Holding the north flower heading
            // instead would clip the base's north-west corner (the
            // axis-aligned body reaches x=43.5 at y=102.5), which is
            // why this return does not hold constant heading like the
            // short flower returns.
            back = Paths
                    .curve(Constants.IntakePoses.northFlower, Constants.PathPoses.northFlowerToGarden, Constants.ShootPoses.garden)
                    .heading(CommonKt.blendedTangentHeading(Constants.ShootPoses.garden.heading(), true));
        }

        @NonNull
        @Override
        public String toString() {
            return "From Shoot Loading Pose to Intake North Flower to Garden";
        }
    }
    /**
     * Intake the alliance partner's preloads, then shoot them at the
     * garden. The partner lays his 4 POLLEN in one row at y = 70.75
     * (2.8 in balls touching, centres x = 1.4, 4.2, 7.0, 9.8 -- west
     * edge at the wall) and parks under the loading zone; no parking
     * spot is assumed, and our paths never touch the red loading zone
     * (x 0..12, y 96..120). Geometry (red; blue mirrors via red()):
     * approach from the loading shoot pose to the sweep start
     * (20, 70.75), then sweep straight west to (8.5, 70.75) with the
     * intake deployed -- the intake front edge reaches the wall, so
     * all 4 balls pass under it -- settle 300 ms, and return to the
     * garden shoot pose. The sweep starts 8.8 in east of the row
     * (x = 20 is 2.8*4 + buffer).
     *
     * Keeps its own run(): unlike the flower planners it has three legs
     * (approach, sweep, return) and a 300 ms settle instead of a 2 s
     * dwell, so it does not extend the flower run sequence.
     */
    public static class ToIntakePartnerPreloadsToGarden extends PathPlanner {
        Path toSweepStart;
        Path sweep;
        Path back;

        public ToIntakePartnerPreloadsToGarden(Robot robot) {
            super(robot, robot.follower, robot.shooter, robot.transfer, robot.intake);
        }

        @Override
        public Pose getEndPose() {
            return Constants.ShootPoses.garden;
        }

        @Override
        public Position from() {
            return Position.LOADING_SHOOT;
        }

        @Override
        public Position to() {
            return Position.GARDEN_SHOOT;
        }

        /** Heading the return leg arrives at; a subclass ending at the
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

        @Override
        protected Command buildCommand() {
            // The follow legs are bounded at 5 s (Constants.Timings.gardenIntakeTimeoutMs):
            // an unbounded follow() would hang the whole auto on a wedged
            // robot until the 5 s park window.
            return Commands.sequence(
                    // Deployer stays STOWED for partner preloads
                    // (2026-12-29, Shlok): only flower legs deploy
                    // the ramp. Explicit stow at leg start in case
                    // a preceding flower leg was interrupted.
                    Commands.runOnce(() -> {
                        robot.intake.setFullPower();
                        robot.intake.setDeployed(false);
                    }),
                    DrivetrainCommands.followWithTimeout(robot, toString(), () -> toSweepStart, Constants.Timings.gardenIntakeTimeoutMs, robot.clock),
                    DrivetrainCommands.followWithTimeout(robot, toString(), () -> sweep, Constants.Timings.gardenIntakeTimeoutMs, robot.clock),
                    new WaitCommand(Constants.Timings.gardenIntakeTimeMs, robot.clock),
                    ShooterCommands.warmUpArducam(robot),
                    DrivetrainCommands.followWithTimeout(robot, toString(), () -> back, Constants.Timings.gardenIntakeTimeoutMs, robot.clock),
                    ShooterCommands.waitForHiveLineup(robot, lineupState()),
                    ShooterCommands.shootAllPollen(robot)
            // Same interrupt cleanup as the side-switch partner
            // leg: stow the deployer and stop the intake, not
            // just release the camera (finding 12).
            ).finallyDo(() -> {
                robot.intake.setDeployed(false);
                robot.intake.stopImmediately();
                ShooterCommands.releaseArducam(robot);
            });
        }

        @Override
        protected void buildPaths() {
            // Down the west side to the sweep start, ending facing west
            // for the sweep. Oriented-body clearance to the west hive
            // base: 4.4 in (min at t=0.44, centre (34.2, 102.6)
            // rounding the base's north-west corner; blue mirrors to
            // 6.0 in; HiveBaseClearanceTest); to the red loading zone:
            // 4.7 in (min at t=0.80, centre (22.8, 83.4)). The curve is
            // ~66 in under the 5 s approach timeout.
            toSweepStart = Paths
                    .curve(startPose, Constants.PathPoses.partnerApproach, Constants.PathPoses.partnerSweepStart)
                    .heading(CommonKt.fastInterpolationDegraded(Constants.PathPoses.partnerSweepStart.heading(), Constants.Values.gardenIntakeConstantTValue, false));
            // Straight west along the row, intake deployed. Centre stops
            // at x = 8.5; the front edge reaches the wall (x = 0), 1.4 in
            // past the last ball centre. Oriented-body clearance to the
            // west hive base: 15.3 in; to the red loading zone: 16.7 in
            // (blue mirrors both).
            sweep = Paths
                    .curve(Constants.PathPoses.partnerSweepStart, Constants.PathPoses.partnerSweepMid, Constants.PathPoses.partnerSweepEnd)
                    .heading(CommonKt.fastInterpolationDegraded(Constants.PathPoses.partnerSweepEnd.heading(), Constants.Values.gardenIntakeConstantTValue, false));
            // Back to the garden shoot pose: down the west side past the
            // hive, then east along the bottom. Oriented-body clearance
            // to the west hive base: 3.3 in (min at t=0.47, centre
            // (36.1, 37.0); blue mirrors to 1.8 in, the tightest
            // non-fixed delegate path; HiveBaseClearanceTest); to the red
            // loading zone: 13.2 in. Reverse tangential interpolation, as on
            // the other return legs.
            back = Paths
                    .curve(Constants.PathPoses.partnerSweepEnd, Constants.PathPoses.loadingToGarden, Constants.ShootPoses.garden)
                    .heading(CommonKt.blendedTangentHeading(shootHeading(), true));
        }

        @NonNull
        @Override
        public String toString() {
            return "From Shoot Loading Pose to Intake Partner Preloads to Garden";
        }
    }

    /**
     * Partner-preload sweep that ends at the loading shoot pose
     * instead of the garden one. Extends ToIntakePartnerPreloadsToGarden:
     * the approach, the sweep and the run sequence are identical, so
     * only the return leg is replaced (the inherited {@code back} field
     * is reused for the loading return) and the end pose, shoot heading
     * and lineup state are flipped.
     */
    public static class ToIntakePartnerPreloadsToLoading extends ToIntakePartnerPreloadsToGarden {
        public ToIntakePartnerPreloadsToLoading(Robot robot) {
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
        protected void buildPaths() {
            super.buildPaths();
            // East from the sweep end, then up to the loading shoot pose.
            // Oriented-body clearance to the west hive base: 2.6 in (min
            // at t=0.58, centre (38.5, 107.5) rounding the base's
            // north-west corner; blue mirrors to 4.7 in;
            // HiveBaseClearanceTest); to the red
            // loading zone: 3.0 in (min at t=0.34, centre (26.3, 95.1)
            // rounding the zone's south-east corner; blue mirrors).
            // Reverse tangential interpolation like the other returns,
            // so the nose trails west as the drive starts due east.
            back = Paths
                    .curve(Constants.PathPoses.partnerSweepEnd, Constants.PathPoses.partnerToLoading, Constants.ShootPoses.loading)
                    .heading(CommonKt.blendedTangentHeading(shootHeading(), true));
        }

        @NonNull
        @Override
        public String toString() {
            return "From Shoot Loading Pose to Intake Partner Preloads to Loading";
        }
    }

    /**
     * Garden intake from the loading shoot pose, ending back at the
     * garden shoot pose. Extends the garden-start garden leg: the
     * return leg, the run sequence, the lineup state (UNTIPPED) and
     * the end pose are identical, so only the outbound leg is replaced
     * -- west across the top, then down the west side to the garden
     * intake end instead of the short hop from the garden shoot pose.
     */
    public static class ToIntakeGarden extends FromShootGardenPose.ToIntakeGarden {
        public ToIntakeGarden(Robot robot) {
            super(robot);
        }

        @Override
        public Position from() {
            return Position.LOADING_SHOOT;
        }

        @Override
        protected double outboundFollowTimeoutMs() {
            // 138.3 in outbound curve: 27.7 in/s average at 5 s.
            return Constants.Timings.longCrossedFollowTimeoutMs;
        }

        @Override
        protected void buildPaths() {
            super.buildPaths();
            // Oriented-body clearance to the west hive base: 5.4 in
            // (min at t=0.36, center (32.3, 102.0) rounding the base's
            // north-west corner; blue mirrors to 6.8 in;
            // HiveBaseClearanceTest).
            // The ~138 in curve runs under longCrossedFollowTimeoutMs
            // (6 s); on timeout the intake dwell starts wherever the
            // robot has reached, short of the garden intake end, and
            // the return leg then drives from there. Same heading
            // pattern as the garden-start outbound: tangent until
            // t=0.8, then the garden-end heading.
            toGarden = Paths
                    .curve(startPose, Constants.PathPoses.gardenFromLoading, Constants.IntakePoses.gardenEnd)
                    .heading(CommonKt.blendedTangentHeading(Constants.IntakePoses.gardenEnd.heading(), false));
        }

        @NonNull
        @Override
        public String toString() {
            return "From Shoot Loading Pose to Intake Garden";
        }
    }

    /**
     * Garden intake from the loading shoot pose that ends back at the
     * loading shoot pose. Extends the loading-start garden leg: the
     * outbound leg and the run sequence are identical, so only the
     * return leg is replaced with the shared garden-to-loading return
     * and the end pose + lineup state are flipped.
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
            // long-crossed timeout. The
            // 138.3 in outbound's long-crossed timeout is inherited
            // from ToIntakeGarden.
            return Constants.Timings.longCrossedFollowTimeoutMs;
        }

        @Override
        protected void buildPaths() {
            super.buildPaths();
            back = FromShootGardenPose.gardenToLoadingReturn();
        }

        @NonNull
        @Override
        public String toString() {
            return "From Shoot Loading Pose to Intake Garden to Loading";
        }
    }

    /**
     * West flower intake from the loading shoot pose. Extends
     * ToIntakeFromWestFlower (garden shoot version): the return leg, the
     * run sequence, the lineup state (UNTIPPED) and the end pose are
     * identical, so only the outbound leg is replaced -- the approach
     * comes down the west side from the loading shoot pose instead of
     * out from the garden shoot pose.
     */
    public static class ToIntakeWestFlowerToGarden extends FromShootGardenPose.ToIntakeFromWestFlower {
        public ToIntakeWestFlowerToGarden(Robot robot) {
            super(robot);
        }

        @Override
        public Position from() {
            return Position.LOADING_SHOOT;
        }

        @Override
        protected double outboundFollowTimeoutMs() {
            // 98.6 in diagonal outbound: 28.2 in/s average at 3.5 s.
            return Constants.Timings.crossedFollowTimeoutMs;
        }

        @Override
        protected void buildPaths() {
            super.buildPaths();
            // Long diagonal past the north-west corner of the west hive
            // base; control (28, 125) rounds the corner with the whole
            // body clear (HiveBaseClearanceTest; the old (50, 118)
            // control overlapped the hive by 6.0 in). The back leg is inherited
            // and uses westFlowerReturn, not this control point.
            toFlower = westFlowerFromLoadingApproach(startPose);
        }

        @NonNull
        @Override
        public String toString() {
            return "From Shoot Loading Pose to Intake West Flower to Garden";
        }
    }

    /**
     * West flower intake from the loading shoot pose, ending back at
     * the loading shoot pose. Extends the garden-start west-to-loading
     * leg: the return leg, the run sequence, the lineup state (TIPPED)
     * and the end pose are identical, so only the outbound leg is
     * replaced with the shared diagonal approach.
     */
    public static class ToIntakeWestFlowerToLoading
            extends FromShootGardenPose.ToIntakeWestFlowerToLoading {
        public ToIntakeWestFlowerToLoading(Robot robot) {
            super(robot);
        }

        @Override
        public Position from() {
            return Position.LOADING_SHOOT;
        }

        @Override
        protected double outboundFollowTimeoutMs() {
            // 98.6 in diagonal outbound: 28.2 in/s average at 3.5 s.
            // The 100.8 in return's crossed timeout is inherited from
            // ToIntakeWestFlowerToLoading.
            return Constants.Timings.crossedFollowTimeoutMs;
        }

        @Override
        protected void buildPaths() {
            super.buildPaths();
            toFlower = westFlowerFromLoadingApproach(startPose);
        }

        @NonNull
        @Override
        public String toString() {
            return "From Shoot Loading Pose to Intake West Flower to Loading";
        }
    }
}
