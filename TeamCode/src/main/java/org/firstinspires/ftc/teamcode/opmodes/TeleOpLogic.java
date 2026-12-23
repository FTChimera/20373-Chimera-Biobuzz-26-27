package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.rmsftc.utils.DriveVector;

import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.util.shotcalc.SotmTuning;

/**
 * TeleOp behavior shared by the cmd1 {@link TeleOpCommands} and the
 * cmd2 {@link StreamTeleOpCommands}: drive, outtake arbitration, and
 * park logic exist once here; each command layer only schedules
 * these loops and supplies its own park schedule/cancel actions.
 * Held-button levels are read live from the pads, giving same-tick
 * sampling regardless of scheduler execution order.
 */
final class TeleOpLogic {

    enum ShooterMode { OFF, SMART, PANIC, REVERSE }
    enum FeedMode { STOP, FAST, SLOW, PANIC, EJECT }

    static final class State {
        boolean intakeDesired = true;
        boolean ejectHeld;
        boolean alignHeld;
        boolean panicHeld;
        boolean reverseHeld;
        boolean fastHeld;
        boolean slowHeld;
        boolean keepShooterOn;
        boolean parkingRequested;
        boolean parkingInitiated;
        boolean parkingManual;
        boolean automaticParkingCancelled;
        double lastParkAttemptTimeSec = Double.NEGATIVE_INFINITY;
        ShooterMode shooterMode = ShooterMode.OFF;
        FeedMode feedMode = FeedMode.STOP;
        boolean manualFastStarted;
    }

    final Robot robot;
    final Gamepad primary;
    final Gamepad secondary;
    final State state = new State();

    TeleOpLogic(Robot robot, Gamepad primary, Gamepad secondary) {
        this.robot = robot;
        this.primary = primary;
        this.secondary = secondary;
    }

    boolean stopParkHeld() { return primary.dpad_down; }
    boolean alignHeld() { return secondary.y; }
    boolean panicHeld() { return secondary.b; }
    boolean reverseHeld() { return secondary.left_stick_button; }
    boolean ejectHeld() { return secondary.back; }
    boolean fastHeld() {
        return secondary.right_trigger > Constants.TeleOp.Controls.TRIGGER_THRESHOLD;
    }
    boolean slowHeld() {
        return secondary.left_trigger > Constants.TeleOp.Controls.TRIGGER_THRESHOLD;
    }

    void flipIntakeDesired() {
        state.intakeDesired = !state.intakeDesired;
        if (state.intakeDesired) robot.lights.onIntakeOn();
        else robot.lights.onIntakeOff();
    }

    void setDeployed(boolean deployed) {
        robot.intake.setDeployed(deployed);
        robot.lights.onDeployerToggle(deployed);
    }

    /** Marks a manual park request; false if stop-park is held (down wins). */
    boolean requestManualPark() {
        if (stopParkHeld()) return false;
        state.parkingRequested = true;
        state.parkingManual = true;
        state.parkingInitiated = false;
        state.automaticParkingCancelled = false;
        return true;
    }

    void cancelParkState() {
        robot.cancelPark();
        state.parkingRequested = false;
        state.parkingManual = false;
        state.parkingInitiated = false;
        state.automaticParkingCancelled = true;
    }

    private DriveVector driveVector() {
        return new DriveVector(-primary.left_stick_y,
                -primary.left_stick_x, -primary.right_stick_x);
    }

    private boolean driverOverridesPark(DriveVector drive) {
        boolean parkHold = state.parkingInitiated && robot.follower.holding();
        boolean neutral = !robot.follower.hasInput(drive, Constants.Robot.Drive.INPUT_DEADBAND);
        return parkHold && (!neutral || alignHeld());
    }

    /** Field-centric drive; align caps speed and holds aim heading. */
    void driveLoop(Runnable cancelParking) {
        DriveVector drive = driveVector();
        boolean aligning = alignHeld();
        if (aligning) drive.scale(SotmTuning.DRIVE_SPEED_CAP_WHILE_ALIGNING.get());
        // Preserve a settled park endpoint hold against neutral
        // sticks; real input or align takes the robot back.
        boolean parkHold = state.parkingInitiated && robot.follower.holding();
        boolean override = driverOverridesPark(drive);
        if (!parkHold || override) {
            if (override) cancelParking.run();
            robot.setTeleOpDrive(drive, true, false);
        }
        if (aligning) robot.setAutoAlign();
    }

    /**
     * Outtake arbitration, MainTeleOp's outtakeLoop verbatim:
     * shooter REVERSE &gt; PANIC &gt; SMART &gt; OFF, feed follows
     * with eject, auto-fire gates, slow, manual fast burst.
     */
    void outtakeLoop() {
        ShooterMode previous = state.shooterMode;
        boolean reverse = reverseHeld();
        boolean panic = panicHeld();
        boolean shooterEnabled = state.keepShooterOn || alignHeld();
        boolean fast = fastHeld();
        boolean slow = slowHeld();
        boolean eject = ejectHeld();
        boolean upToSpeed = robot.shooter.upToSpeed();
        boolean headingReady = MainTeleOp.headingReady(robot.aimHeading(),
                robot.predictedHeadingAtRelease(),
                MainTeleOp.AUTO_FIRE_HEADING_TOLERANCE_DEGREES.get());
        boolean headingRateReady = Math.abs(Math.toDegrees(robot.getSotmVelocity().omega))
                <= SotmTuning.HEADING_RATE_GATE_DEG_PER_SEC.get();

        state.shooterMode = reverse ? ShooterMode.REVERSE
                : panic ? ShooterMode.PANIC
                : shooterEnabled ? ShooterMode.SMART : ShooterMode.OFF;
        boolean smart = state.shooterMode == ShooterMode.SMART;
        boolean wasSmart = previous == ShooterMode.SMART;
        if (!fast || !smart || eject || !wasSmart
                || !robot.shooter.hasNonzeroVelocityTarget()) {
            state.manualFastStarted = false;
        }
        if (fast && smart && !eject && wasSmart && upToSpeed) {
            state.manualFastStarted = true;
        }

        if (state.shooterMode == ShooterMode.REVERSE) state.feedMode = FeedMode.STOP;
        else if (state.shooterMode == ShooterMode.PANIC) state.feedMode = FeedMode.PANIC;
        else if (eject) state.feedMode = FeedMode.EJECT;
        else if (smart && wasSmart && alignHeld() && upToSpeed
                && headingReady && headingRateReady) state.feedMode = FeedMode.FAST;
        else if (slow) state.feedMode = FeedMode.SLOW;
        else if (state.manualFastStarted) state.feedMode = FeedMode.FAST;
        else state.feedMode = FeedMode.STOP;

        if (previous != state.shooterMode) {
            if (previous == ShooterMode.REVERSE) robot.endReverseOuttake();
            if (previous == ShooterMode.PANIC) robot.endPanicShoot();
        }
        robot.setSmartShooterControl(smart);
        switch (state.shooterMode) {
            case REVERSE:
                robot.reverseOuttake();
                if (previous != state.shooterMode) robot.lights.onReverseOuttakeStart();
                break;
            case PANIC:
                robot.panic();
                if (previous != state.shooterMode) robot.lights.onPanicStart();
                break;
            case OFF:
                robot.shooter.setVelocity(0, 0);
                break;
            case SMART:
                if (previous != state.shooterMode) robot.lights.onShootStart();
                break;
        }
        switch (state.feedMode) {
            case FAST: robot.transfer.shootAll(); break;
            case SLOW: robot.transfer.slow(); break;
            case PANIC: robot.transfer.panicShoot(); break;
            case EJECT: robot.transfer.reverse(); break;
            case STOP: robot.transfer.stop(); break;
        }
    }

    /**
     * Park drive loop: retries the park start every retry interval
     * until it starts, watches for settle/short-end, and yields to
     * driver input or align once holding the endpoint. Returns true
     * when the park command is done. Automatic parking never
     * interrupts a feed; manual does.
     */
    boolean parkLoop(Runnable cancelParking) {
        if (stopParkHeld()) return false; // down binding cancels
        if (driverOverridesPark(driveVector())) {
            cancelParking.run();
            return true;
        }
        if (state.parkingInitiated && !robot.follower.following()
                && robot.settledAtSelectedParkPose()) {
            state.parkingRequested = false;
            state.parkingManual = false;
            return true;
        } else if (state.parkingInitiated && robot.follower.idle()
                && !robot.atSelectedParkPose()) {
            state.parkingInitiated = false;
            state.parkingRequested = true;
        }
        if (state.parkingRequested && !state.parkingInitiated
                && (state.parkingManual || !robot.isFeeding())) {
            double now = robot.getOpModeTimeSeconds();
            if (now - state.lastParkAttemptTimeSec >= Constants.Robot.Park.RETRY_INTERVAL_SEC) {
                state.lastParkAttemptTimeSec = now;
                state.parkingInitiated = robot.moveToParkZone();
                if (state.parkingInitiated) robot.lights.onParkStart();
            }
        }
        return false;
    }

    /** Endgame autopark watcher with feeding guard. */
    void parkWatchLoop(boolean parkScheduled, Runnable schedulePark) {
        if (state.automaticParkingCancelled || state.parkingInitiated
                || parkScheduled || stopParkHeld()) return;
        if (robot.shouldPark() && !robot.isFeeding()) {
            state.parkingRequested = true;
            state.parkingManual = false;
            schedulePark.run();
        }
    }
}
