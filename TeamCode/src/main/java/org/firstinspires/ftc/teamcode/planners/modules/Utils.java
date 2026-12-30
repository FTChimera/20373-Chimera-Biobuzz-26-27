package org.firstinspires.ftc.teamcode.planners.modules;

import androidx.annotation.NonNull;

import com.pedropathing.paths.Path;
import com.rmsftc.cmd1.cmd.Command;
import com.rmsftc.cmd1.cmd.Commands;
import com.rmsftc.cmd1.cmd.WaitCommand;

import static org.firstinspires.ftc.teamcode.planners.commands.DrivetrainCommands.followWithTimeout;

import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.planners.PathPlanner;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.util.poses.PoseFactory;
import com.rmsftc.utils.math.Pose;

public class Utils {
    public static class NullPlanner extends PathPlanner {
        public NullPlanner() {
            super(null);
        }

        public NullPlanner(Pose startPose) {
            this();
            setStartPose(startPose);
        }

        @Override
        public Pose getEndPose() {
            return startPose;
        }

        @Override
        public Position from() {
            return Position.ANY;
        }

        @Override
        public Position to() {
            return Position.ANY;
        }

        @Override
        protected Command buildCommand() {
            return Commands.none();
        }

        @Override
        protected void buildPaths() {

        }

        @NonNull
        @Override
        public String toString() {
            return "Null Planner";
        }
    }

    public static class WaitMs extends PathPlanner {
        double time;

        public WaitMs(Robot robot, double timeMs) {
            super(robot);
            time = timeMs;
        }

        @Override
        public Pose getEndPose() {
            return startPose;
        }

        @Override
        public Position from() {
            return Position.ANY;
        }

        @Override
        public Position to() {
            return Position.ANY;
        }

        @Override
        protected Command buildCommand() {
            return new WaitCommand((long) time, robot.clock);
        }

        @Override
        protected void buildPaths() {

        }

        @NonNull
        @Override
        public String toString() {
            return "Wait, " + time + " ms";
        }
    }

    public static class CustomPath extends PathPlanner {
        /** Default bound so a stuck custom path cannot burn the
         * whole auto; the timeout is latched on telemetry. */
        public static final double DEFAULT_TIMEOUT_MS = 10000;
        Path path;
        double timeoutMs;

        public CustomPath(Robot robot, Path path) {
            this(robot, path, DEFAULT_TIMEOUT_MS);
        }

        public CustomPath(Robot robot, Path path, double timeoutMs) {
            super(robot, robot.follower);
            this.path = path;
            this.timeoutMs = timeoutMs;
        }

        @Override
        public Pose getEndPose() {
            return PoseFactory.of(path.endPose());
        }

        @Override
        public Position from() {
            return Position.ANY;
        }

        @Override
        public Position to() {
            return Position.ANY;
        }

        @Override
        protected Command buildCommand() {
            return followWithTimeout(robot, "CustomPath", () -> path, timeoutMs, robot.clock);
        }

        @Override
        protected void buildPaths() {

        }

        @NonNull
        @Override
        public String toString() {
            return "Path Follower";
        }
    }
}
