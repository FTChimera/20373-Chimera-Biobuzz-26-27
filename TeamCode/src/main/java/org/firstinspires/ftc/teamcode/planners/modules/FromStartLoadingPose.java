package org.firstinspires.ftc.teamcode.planners.modules;

import androidx.annotation.NonNull;

import com.pedropathing.api.Paths;
import com.pedropathing.paths.Path;
import com.rmsftc.cmd1.cmd.Command;
import com.rmsftc.cmd1.cmd.Commands;

import static org.firstinspires.ftc.teamcode.planners.commands.DrivetrainCommands.follow;

import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.planners.CommonKt;
import org.firstinspires.ftc.teamcode.planners.PathPlanner;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.commands.ShooterCommands;
import org.firstinspires.ftc.teamcode.util.game.Field;
import com.rmsftc.utils.math.Pose;

public class FromStartLoadingPose {
    public static class ShootPreloads extends PathPlanner {
        Path pathToShoot;

        public ShootPreloads(Robot robot) {
            super(robot, robot.follower, robot.shooter, robot.transfer, robot.intake);
        }

        @Override
        public Pose getEndPose() {
            return Constants.ShootPoses.loading;
        }

        @Override
        public Position from() {
            return Position.LOADING_START;
        }

        @Override
        public Position to() {
            return Position.LOADING_SHOOT;
        }

        @Override
        protected Command buildCommand() {
            return Commands.sequence(
                    // Warm up the ArduCam on the approach so frames are
                    // fresh when lineup starts (demand-gated streaming).
                    ShooterCommands.warmUpArducam(robot),
                    follow(robot.follower, () -> pathToShoot, robot.clock),
                    ShooterCommands.waitForHiveLineup(robot, Field.HiveState.TIPPED),
                    ShooterCommands.shootAllPollen(robot)
            ).finallyDo(() -> ShooterCommands.releaseArducam(robot));
        }

        @Override
        protected void buildPaths() {
            // Curve bowing south through loadingStartToShoot, not a
            // straight line: from the corner start (9, 130, 0) the
            // straight drive's rotating body clipped the north
            // flower (2026-12-29). Heading still blends linearly
            // start -> loading over the whole path, as before.
            pathToShoot = Paths
                    .curve(startPose, Constants.PathPoses.loadingStartToShoot, Constants.ShootPoses.loading)
                    .heading(CommonKt.linearHeadingBlend(startPose.heading(), Constants.ShootPoses.loading.heading(), 1.0));
        }

        @NonNull
        @Override
        public String toString() {
            return "Shoot Preloads at Loading";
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
            toVision = Paths.line(Constants.ShootPoses.loading, Constants.StartPoses.visionAnchorLoading).linear(Constants.ShootPoses.loading, Constants.StartPoses.visionAnchorLoading);
        }

        @Override
        public Pose getEndPose() {
            return Constants.StartPoses.visionAnchorLoading;
        }

        @Override
        public Position to() {
            return Position.LOADING_VISION_SEARCH;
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
            return "Shoot Preloads to Vision at Loading";
        }
    }

    public static class ShootPreloadsToGardenArea extends ShootPreloads {
        Path toGarden;

        public ShootPreloadsToGardenArea(Robot robot) {
            super(robot);
        }

        @Override
        protected void buildPaths() {
            super.buildPaths();
            toGarden = robot.field.generateTransitPath(Constants.ShootPoses.loading, Constants.ShootPoses.garden);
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
        protected Command buildCommand() {
            return Commands.sequence(
                    super.buildCommand(),
                    follow(robot.follower, () -> toGarden, robot.clock)
            );
        }

        @NonNull
        @Override
        public String toString() {
            return "Shoot Preloads to Garden from Loading";
        }
    }
}
