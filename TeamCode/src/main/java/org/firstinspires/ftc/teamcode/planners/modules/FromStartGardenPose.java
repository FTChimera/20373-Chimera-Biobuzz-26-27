package org.firstinspires.ftc.teamcode.planners.modules;

import androidx.annotation.NonNull;

import com.pedropathing.api.Paths;
import com.pedropathing.paths.Path;
import com.rmsftc.cmd1.cmd.Command;
import com.rmsftc.cmd1.cmd.Commands;

import static org.firstinspires.ftc.teamcode.planners.commands.DrivetrainCommands.follow;

import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.planners.PathPlanner;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.commands.ShooterCommands;
import org.firstinspires.ftc.teamcode.planners.tree.TreeState;
import org.firstinspires.ftc.teamcode.util.game.Field;
import com.rmsftc.utils.math.Pose;

public class FromStartGardenPose {
    public static class ShootPreloads extends PathPlanner {
        Path pathToShoot;
        // Null in the plain form: no tree state to keep truthful.
        // The (robot, state) form sequences a position write-back
        // after the shot for autos that chain runtime legs after
        // this plain leg (GardenTwoTipAuto); see
        // TreeState.recordPlainPreloadShot for what stays stale.
        private final TreeState state;

        public ShootPreloads(Robot robot) {
            this(robot, null);
        }

        public ShootPreloads(Robot robot, TreeState state) {
            super(robot, robot.follower, robot.shooter, robot.transfer, robot.intake);
            this.state = state;
        }

        /**
         * Sequences the TreeState write-back after {@code command}:
         * only reached on natural finish, never on interrupt (same
         * semantics as FromShootAnyPosition.withStateWriteBack).
         * Package-private so tests can exercise it directly.
         */
        static Command withStateWriteBack(Command command, TreeState state) {
            return Commands.sequence(command,
                    Commands.runOnce(state::recordPlainPreloadShot));
        }

        @Override
        public Pose getEndPose() {
            return Constants.ShootPoses.garden;
        }

        @Override
        public Position from() {
            return Position.GARDEN_START;
        }

        @Override
        public Position to() {
            return Position.GARDEN_SHOOT;
        }

        @Override
        protected Command buildCommand() {
            Command command = Commands.sequence(
                    // Warm up the ArduCam on the approach so frames are
                    // fresh when lineup starts (demand-gated streaming).
                    ShooterCommands.warmUpArducam(robot),
                    follow(robot.follower, () -> pathToShoot, robot.clock),
                    ShooterCommands.waitForHiveLineup(robot, Field.HiveState.UNTIPPED),
                    ShooterCommands.shootAllPollen(robot));
            if (state != null) {
                command = withStateWriteBack(command, state);
            }
            return command.finallyDo(() -> ShooterCommands.releaseArducam(robot));
        }

        @Override
        protected void buildPaths() {
            pathToShoot = Paths.line(startPose, Constants.ShootPoses.garden).linear(startPose, Constants.ShootPoses.garden);
        }

        @NonNull
        @Override
        public String toString() {
            return "Shoot Preloads at Garden";
        }
    }

    public static class ShootPreloadsToVision extends ShootPreloads {
        Path toVision;

        public ShootPreloadsToVision(Robot robot) {
            super(robot);
        }

        @Override
        protected void buildPaths() {
            super.buildPaths();
            toVision = Paths.line(Constants.ShootPoses.garden, Constants.StartPoses.visionAnchorGarden).linear(Constants.ShootPoses.garden, Constants.StartPoses.visionAnchorGarden);
        }

        @Override
        public Pose getEndPose() {
            return Constants.StartPoses.visionAnchorGarden;
        }

        @Override
        public Position to() {
            return Position.GARDEN_VISION_SEARCH;
        }

        @Override
        protected Command buildCommand() {
            return Commands.sequence(
                    super.buildCommand(),
                    follow(robot.follower, () -> toVision, robot.clock)
            );
        }

        @NonNull
        @Override
        public String toString() {
            return "Shoot Preloads to Vision at Garden";
        }
    }

    public static class ShootPreloadsToLoadingArea extends ShootPreloads {
        Path toLoading;

        public ShootPreloadsToLoadingArea(Robot robot) {
            super(robot);
        }

        @Override
        protected void buildPaths() {
            super.buildPaths();
            toLoading = robot.field.generateTransitPath(Constants.ShootPoses.garden, Constants.ShootPoses.loading);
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
        protected Command buildCommand() {
            return Commands.sequence(
                    super.buildCommand(),
                    follow(robot.follower, () -> toLoading, robot.clock)
            );
        }

        @NonNull
        @Override
        public String toString() {
            return "Shoot Preloads to Loading from Garden";
        }
    }
}
