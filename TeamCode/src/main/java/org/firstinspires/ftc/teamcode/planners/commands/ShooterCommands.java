package org.firstinspires.ftc.teamcode.planners.commands;

import com.pedropathing.utils.Angle;
import com.rmsftc.cmd1.EndCondition;
import com.rmsftc.cmd1.cmd.Command;
import com.rmsftc.cmd1.cmd.Commands;
import com.rmsftc.utils.Clock;
import com.rmsftc.utils.RobotMode;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.util.Timer;
import org.firstinspires.ftc.teamcode.util.game.Field;
import com.rmsftc.utils.math.Pose;

import java.util.concurrent.TimeUnit;

public class ShooterCommands {

    /**
     * A completed timed feed is an attempted batch, never a confirmed score.
     * SKIPPED is a zero velocity target: nothing was fed, so it is neither
     * an attempt nor an interruption — the sequence moves on with the pollen
     * still loaded.
     */
    public enum ShotOutcome {
        NOT_STARTED,
        WAITING_FOR_SPEED,
        FEEDING,
        ATTEMPTED,
        ATTEMPTED_SPINUP_TIMEOUT,
        SKIPPED,
        INTERRUPTED
    }

    static final class ShotLifecycle {
        private ShotOutcome outcome = ShotOutcome.NOT_STARTED;
        private boolean spinupTimedOut;

        ShotOutcome outcome() {
            return outcome;
        }

        boolean attempted() {
            return outcome == ShotOutcome.ATTEMPTED
                    || outcome == ShotOutcome.ATTEMPTED_SPINUP_TIMEOUT;
        }

        void start() {
            outcome = ShotOutcome.WAITING_FOR_SPEED;
            spinupTimedOut = false;
        }

        void feed(boolean timedOut) {
            if (outcome != ShotOutcome.WAITING_FOR_SPEED) {
                throw new IllegalStateException("Feeding requires waiting for shooter speed");
            }
            spinupTimedOut = timedOut;
            outcome = ShotOutcome.FEEDING;
        }

        void end(boolean interrupted) {
            if (attempted() || outcome == ShotOutcome.INTERRUPTED || outcome == ShotOutcome.SKIPPED) {
                return;
            }
            outcome = !interrupted && outcome == ShotOutcome.FEEDING
                    ? (spinupTimedOut ? ShotOutcome.ATTEMPTED_SPINUP_TIMEOUT : ShotOutcome.ATTEMPTED)
                    : ShotOutcome.INTERRUPTED;
        }

        /**
         * Ends the shot as skipped (zero velocity target): nothing was fed,
         * so this is neither an attempt nor an interruption. Only valid
         * while waiting for speed, like {@link #feed(boolean)}. Terminal:
         * later end() calls leave SKIPPED in place.
         */
        void skip() {
            if (outcome != ShotOutcome.WAITING_FOR_SPEED) {
                throw new IllegalStateException("Skipping requires waiting for shooter speed");
            }
            outcome = ShotOutcome.SKIPPED;
        }
    }

    /**
     * Hive lineup is about the hive STATE (tipped / untipped), not aiming:
     * waits until the hive is actually in {@code wantedState} - the state
     * whose scoring face is on the side the robot is launching from
     * (garden shoot -> UNTIPPED, loading shoot -> TIPPED, for either
     * alliance). Each cycle applies Vision's inferred state to the field,
     * so the shooter and auto-aimer aim at the face that will actually
     * score. There is no tx check here - tx is for aiming, and aiming is
     * the auto-aligner's job. If the hive never reaches the wanted state
     * (or Vision cannot see the tags), the last known state stands and the
     * command ends on timeout.
     */
    /**
     * Demand ArduCam streaming ahead of hive lineup. The portal only
     * streams on demand (AprilTag processing is expensive and tags are
     * read nowhere else), so lineup legs run this on their final approach
     * leg — at least Vision.ARDUCAM_WARMUP_SEC before the lineup wait —
     * and waitForHiveLineup releases the demand when lineup ends. Legs
     * also release it in finallyDo, so an interrupt on the approach leg
     * cannot leak demand into the rest of the auto.
     */
    /**
     * Command the flower deployer down with NO stationary wait
     * (2026-12-28 redesign, Shlok: smooth, no pause; lowering
     * during the preceding motion). Sequenced immediately before
     * the turn-most step, so servo travel overlaps the in-place
     * turn and the drive-in -- both far longer than
     * flowerDeployerServoTravelMs -- and the deployer is fully
     * down and stationary long before flower contact, through
     * collection and the jiggle. Never commanded next to the
     * flower.
     */
    public static Command lowerDeployerForFlower(Robot robot) {
        return Commands.runOnce(() -> {
            robot.intake.setDeployed(true);
            robot.recordLegTiming("Flower deployer lowering (overlaps turn)");
        });
    }

    /**
     * Raise the flower deployer only after the return follow --
     * the turn away from the flower -- has completed
     * (2026-12-28, Shlok: not lifted on arrival after the dwell).
     */
    public static Command raiseDeployerAfterFlowerReturn(Robot robot) {
        return Commands.runOnce(() -> {
            robot.intake.setDeployed(false);
            robot.recordLegTiming("Flower deployer raised after return turn");
        });
    }

    public static Command warmUpArducam(Robot robot) {
        return Commands.runOnce(() -> robot.vision.setArducamStreamingNeeded(true));
    }

    /** Release ArduCam streaming demand; safe to run unconditionally. */
    public static void releaseArducam(Robot robot) {
        if (robot.vision != null) {
            robot.vision.setArducamStreamingNeeded(false);
        }
    }

    public static Command waitForHiveLineupOld(Robot robot, Field.HiveState wantedState) {
        return new Command() {
            private Timer timer;
            private boolean done;

            @Override
            public void start() {
                if (robot.vision == null) {
                    throw new IllegalStateException("Robot vision subsystem is required for hive lineup.");
                }
                if (wantedState == null) {
                    throw new IllegalArgumentException("A wanted hive state is required for hive lineup.");
                }
                timer = new Timer(TimeUnit.SECONDS, robot.clock);
                done = false;
                // Demand streaming for lineup (warmUpArducam on the
                // approach leg normally beat us to it; idempotent).
                robot.vision.setArducamStreamingNeeded(true);
            }

            @Override
            public void loop() {
                if (done) {
                    return;
                }
                robot.vision.applyInferredHiveState(robot.field);
                if (robot.vision.anyAllianceFiducial()
                        && robot.field.getHiveState() == wantedState) {
                    done = true;
                    return;
                }
                if (timer.past(Constants.Timings.hiveLineupTimeoutTime)) {
                    done = true;
                    robot.telemetry.addData(
                            "Hive lineup timeout",
                            "state=%s wanted=%s",
                            robot.field.getHiveState(),
                            wantedState
                    );
                }
            }

            @Override
            public boolean isRunning() {
                return !done;
            }

            @Override
            public void end(EndCondition endCondition) {
                // Lineup over on every exit path: stop paying for
                // AprilTag processing until the next lineup.
                releaseArducam(robot);
            }
        };
    }

    public static ShotCommand shootAllPollen(Robot robot) {
        return new ShotCommand(robot);
    }

    public static final class ShotCommand extends Command {
        private final Robot robot;
        private final ShotLifecycle lifecycle = new ShotLifecycle();
        private Timer timer;
        private Timer alignTimer;
        private boolean aligning;
        private long alignedSinceNanos;

        private ShotCommand(Robot robot) {
            this.robot = robot;
            addRequirements(robot.shooter, robot.transfer, robot.intake);
        }

        public ShotOutcome outcome() {
            return lifecycle.outcome();
        }

        /** True only after a full timed feed, not proof that any pollen scored. */
        public boolean attempted() {
            return lifecycle.attempted();
        }

        @Override
        public void start() {
            lifecycle.start();
            // No throw on a zero velocity target: the smart-shooter update
            // can legitimately set a (0, 0) target for an infeasible shot
            // (e.g. SOTM over-speed degrades to 0 ticks, "do not shoot"),
            // and that must degrade, not kill the OpMode — BA does not catch
            // exceptions from start(). A zero target simply never reaches
            // up-to-speed, so loop() below times out without feeding.
            timer = new Timer(TimeUnit.MILLISECONDS, robot.clock);
            // Auto-align first: turn to face the aim heading before the
            // spin-up wait, so the shot leaves from a measured aim rather
            // than wherever the approach path left the heading. A zero
            // velocity target is an infeasible shot that will be skipped,
            // so there is nothing to aim at.
            aligning = robot.shooter.hasNonzeroVelocityTarget();
            alignedSinceNanos = 0;
            if (aligning) {
                alignTimer = new Timer(TimeUnit.SECONDS, robot.clock);
            }
        }

        @Override
        public void loop() {
            if (aligning) {
                // setAutoAlign must be called every tick: Robot.update()
                // drops the heading override when it is not requested.
                robot.setAutoAlign();
                double error = Angle.normalizeSigned(
                        robot.autoAimerCalculator.getTargetHeading() - robot.getHeading());
                long now = robot.clock.nowNanos();
                if (Math.abs(error) <= Math.toRadians(Constants.Tree.Shoot.HEADING_TOLERANCE_DEG)) {
                    if (alignedSinceNanos == 0) alignedSinceNanos = now;
                    if ((now - alignedSinceNanos) / 1e6 >= Constants.Tree.Shoot.SETTLE_DWELL_MS) {
                        aligning = false;
                        // The spin-up wait starts after aiming, not at
                        // command start: the wheels were chasing a moving
                        // target while the robot turned.
                        timer = new Timer(TimeUnit.MILLISECONDS, robot.clock);
                    }
                } else {
                    alignedSinceNanos = 0;
                }
                if (aligning && alignTimer.past(Constants.Timings.autoAlignTimeoutTime)) {
                    robot.telemetry.addData("Shooter auto-align timeout",
                            "WARNING: feeding without confirmed aim");
                    aligning = false;
                    timer = new Timer(TimeUnit.MILLISECONDS, robot.clock);
                }
                if (aligning) return;
            }
            if (outcome() == ShotOutcome.FEEDING) {
                if (timer.past(Constants.Timings.shootingTimeMs)) {
                    lifecycle.end(false);
                }
                return;
            }
            if (outcome() != ShotOutcome.WAITING_FOR_SPEED) {
                return;
            }
            boolean upToSpeed = robot.shooter.upToSpeed();
            if (!upToSpeed && !timer.past(Constants.Timings.upToSpeedShooterTimeoutTimeMs)) {
                return;
            }
            if (!upToSpeed && !robot.shooter.hasNonzeroVelocityTarget()) {
                // Infeasible shot (zero target — e.g. SOTM over-speed): never
                // feed balls into a stopped flywheel. End as skipped, not
                // interrupted: the sequence moves on with the pollen still
                // loaded, and the tree must not abort on a skipped batch.
                robot.telemetry.addData("Shooter spinup timeout",
                        "WARNING: zero shooter velocity target; shot skipped, no feed");
                lifecycle.skip();
                return;
            }
            if (!upToSpeed) {
                robot.telemetry.addData("Shooter spinup timeout",
                        "WARNING: feeding without speed confirmation; batch attempt only");
            }
            robot.intake.setFullPower();
            robot.transfer.shootAll();
            timer = new Timer(TimeUnit.MILLISECONDS, robot.clock);
            lifecycle.feed(!upToSpeed);
        }

        @Override
        public boolean isRunning() {
            return !attempted() && outcome() != ShotOutcome.INTERRUPTED
                    && outcome() != ShotOutcome.SKIPPED;
        }

        @Override
        public void end(EndCondition endCondition) {
            lifecycle.end(endCondition != EndCondition.NATURALLY);
            try {
                robot.transfer.stopImmediately();
            } finally {
                // Clear eject mode too, so its override guard cannot restart intake next update.
                robot.intake.stopEjecting(Intake.Mode.IDLE);
                robot.intake.stopImmediately();
            }
        }
    }

    /**
     * Extra settle after hive lineup, in milliseconds. "Already lined
     * up" means a fresh alliance tag was seen before the lineup
     * timeout: the hive's scoring face is toward the robot, so only a
     * short settle remains (ShotCommand still gates heading after
     * this). The blind timeout path keeps the full extra wait, which
     * is its only position-settle guarantee.
     */
    static long hiveLineupExtraMs(boolean linedUp) {
        double sec = linedUp
                ? Constants.Timings.hiveLineupExtraTimeLinedUpSec
                : Constants.Timings.hiveLineupExtraTimeSec;
        return Math.round(sec * 1000.0);
    }

    /**
     * Plain-leg lineup wait bound. In a match (AUTONOMOUS) it is
     * capped near 2 s: the camera warmed up on the approach leg
     * and tags normally appear in under 1 s, so the old 10 s
     * bound plus the 2 s blind extra could burn 12 s of a 30 s
     * auto on one no-tag lineup (auto review e9d0485, finding
     * 11). The conditional extra settle after the wait is
     * unchanged (0.25 s lined up, full 2 s blind). Dev/TEST and
     * teleop keep the Common.kt bound so harnesses can observe a
     * slow lineup. Pure.
     */
    static double hiveLineupTimeoutSec(RobotMode mode) {
        double bound = Constants.Timings.hiveLineupTimeoutTime;
        return mode == RobotMode.AUTONOMOUS ? Math.min(2.0, bound) : bound;
    }

    public static Command waitForHiveLineup(Robot robot, Field.HiveState unused) {
        return new Command() {
            private Timer timer;
            private Timer extraTimer;
            private boolean linedUp;
            private boolean done;
            private long nanoBoundary;

            @Override
            public void start() {
                // Vision's frame observations use SYSTEM; only command durations use robot.clock.
                nanoBoundary = Clock.SYSTEM.nowNanos();
                if (robot.vision == null) {
                    throw new IllegalStateException("Robot vision subsystem is required for hive lineup.");
                }
                timer = new Timer(TimeUnit.SECONDS, robot.clock);
                extraTimer = null;
                linedUp = false;
                done = false;
                // Demand streaming for lineup (warmUpArducam on the
                // approach leg normally beat us to it; idempotent).
                robot.vision.setArducamStreamingNeeded(true);
            }

            @Override
            public void loop() {
                if (done) {
                    return;
                }
                if (extraTimer != null) {
                    // Extra settle: tags are not read here (demand was
                    // released at the transition below). Overlap
                    // auto-align with this wait (2026-12-28) so
                    // ShotCommand's align gate is already satisfied;
                    // it still re-gates dwell + up-to-speed.
                    if (robot.shooter.hasNonzeroVelocityTarget()) robot.setAutoAlign();
                    if (extraTimer.past(hiveLineupExtraMs(linedUp))) {
                        done = true;
                    }
                    return;
                }
                if (robot.vision.anyAllianceFiducialAfter(nanoBoundary)) {
                    linedUp = true;
                    beginExtraSettle();
                    return;
                }
                if (timer.past(hiveLineupTimeoutSec(robot.robotMode))) {
                    robot.telemetry.addData("Hive lineup timeout",
                            "WARNING: no fresh post-start alliance frame; continuing blind");
                    beginExtraSettle();
                }
            }

            private void beginExtraSettle() {
                // Lineup over: stop paying for AprilTag processing. The
                // extra settle wait does not read tags.
                releaseArducam(robot);
                extraTimer = new Timer(TimeUnit.MILLISECONDS, robot.clock);
                robot.telemetry.addData("Hive lineup extra",
                        "linedUp=%s extraMs=%d", linedUp, hiveLineupExtraMs(linedUp));
            }

            @Override
            public boolean isRunning() {
                return !done;
            }

            @Override
            public void end(EndCondition endCondition) {
                // Release on every exit path (interrupt during lineup
                // or extra settle included); idempotent.
                releaseArducam(robot);
            }
        };
    }

    /**
     * Strict completion gate before a plain leg's lineup + shoot: if
     * the return follow timed out far from the shoot pose, do not burn
     * the 12 s blind lineup and feed from the wrong place (Garden Solo
     * Partner, 2026-12-28: timed out facing the corner near park, then
     * blind lineup ate the remaining legs). Skipping keeps the pollen
     * loaded and the clock for the next leg/park; a bounded recovery
     * drive was rejected -- it risks collision and clock for a shot
     * whose position is already wrong. 6 in separates a normal
     * parametric-end arrival (a few inches) from a timeout stop
     * (15-30 in short on the long crossed returns).
     */
    public static final double LINEUP_GATE_MAX_ERROR_IN = 6.0;

    static boolean lineupGateAllows(double positionErrorIn) {
        return Double.isFinite(positionErrorIn)
                && positionErrorIn <= LINEUP_GATE_MAX_ERROR_IN;
    }

    public static Command lineupAndShootIfAtPose(Robot robot, String label,
                                                 Pose shootPose, Field.HiveState hiveState) {
        return new LineupGateCommand(robot, label, shootPose, hiveState);
    }

    /** See {@link #lineupAndShootIfAtPose}. Named (not anonymous) so
     * plan-walking tests can find the planned shot inside it. */
    public static final class LineupGateCommand extends Command {
        private final Robot robot;
        private final String label;
        private final Pose shootPose;
        // Built eagerly so the planned shot exists in the command
        // tree; start() only decides whether it runs.
        private final Command inner;
        private boolean skipped;
        private boolean innerRunning = true;

        private LineupGateCommand(Robot robot, String label, Pose shootPose,
                                  Field.HiveState hiveState) {
            this.robot = robot;
            this.label = label;
            this.shootPose = shootPose;
            this.inner = Commands.sequence(
                    waitForHiveLineup(robot, hiveState), shootAllPollen(robot));
            addRequirements(robot.follower, robot.shooter, robot.transfer, robot.intake);
        }

        @Override public void start() {
            double error = robot.getPose().distance(shootPose);
            skipped = !lineupGateAllows(error);
            if (skipped) {
                robot.latchSkippedLineup(String.format(
                        "%s: skipped lineup/shoot, %.1f in from shoot pose (gate %.1f in)",
                        label, error, LINEUP_GATE_MAX_ERROR_IN));
            }
            innerRunning = !skipped;
        }

        @Override public void loop() {
            if (!skipped) innerRunning = inner.execute();
        }

        @Override public boolean isRunning() { return innerRunning; }

        @Override public void end(EndCondition condition) {
            if (condition == EndCondition.INTERRUPTED) inner.invalidate();
        }
    }

    public static Command shootCmd(Robot robot, Field.HiveState hiveState) {
        return Commands.sequence(
                Commands.runOnce(() -> robot.follower.hold(robot.getPose().withHeading(robot.autoAimerCalculator.getTargetHeading()))),
                waitForHiveLineup(robot, hiveState),
                shootAllPollen(robot)
        );
    }
}
