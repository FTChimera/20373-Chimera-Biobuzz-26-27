package org.firstinspires.ftc.teamcode.robotDev.drivetrain;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.planners.CommonKt;
import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.RobotMode;
import org.firstinspires.ftc.teamcode.util.SimEnvironment;
import org.firstinspires.ftc.teamcode.util.Timer;
import org.firstinspires.ftc.teamcode.util.game.LeaveZone;
import com.rmsftc.utils.DriveVector;
import org.firstinspires.ftc.teamcode.util.hardware.gamepad.FancyButton;
import org.firstinspires.ftc.teamcode.util.hardware.gamepad.GpFancyButton;
import com.rmsftc.utils.math.Pose;

import java.util.Locale;
import java.util.concurrent.TimeUnit;

@Config
@Utility(name = "Leave Test", description = "Manual drive with on-demand leave-the-wall diagnostics")
public class LeaveTest extends LinearOpMode {
    public enum StartPosePreset {
        GARDEN,
        LOADING
    }

    private enum LeaveState {
        MANUAL,
        FOLLOWING,
        ARRIVED,
        FAILED
    }

    public static boolean USE_OPMODE_STORAGE = false;
    public static boolean RED_ALLIANCE = false;
    public static StartPosePreset START_POSE_PRESET = StartPosePreset.GARDEN;
    public static boolean USE_CUSTOM_START_POSE = false;

    private Robot robot;
    private AllianceColor selectedAlliance;
    private Pose selectedStartPose;

    private final LeaveZone leaveZone = new LeaveZone();

    private GpFancyButton requestLeave;
    private GpFancyButton retryLeave;
    private GpFancyButton cancelLeave;

    private LeaveState leaveState = LeaveState.MANUAL;
    private String leaveStatusReason = "Waiting for leave request.";
    private boolean leavePathStarted;
    private boolean leaveArrived;
    private boolean lastLeaveStartSucceeded;
    private int leaveAttempts;
    private double leaveElapsedAtArrivalSec = Double.NaN;
    private Pose lastLeaveTarget;

    private Timer leaveTimer;

    @Override
    public void runOpMode() throws InterruptedException {
        setupRobot();
        setupControls();

        telemetry = SimEnvironment.isSimulation()
                ? new MultipleTelemetry(telemetry)
                : new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.addLine("Leave Test ready");
        telemetry.addData("Alliance", selectedAlliance);
        telemetry.addData("Start Pose", selectedStartPose);
        telemetry.addLine("Controls: LS=drive, RSX=turn, A=request leave, X=retry failed leave, B=cancel leave");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            cleanupRobot();
            return;
        }

        robot.start();

        try {
            while (opModeIsActive()) {
                requestLeave.update();
                retryLeave.update();
                cancelLeave.update();

                if (cancelLeave.isPressed()) {
                    cancelLeaving("Driver canceled leave; manual control restored.");
                }

                if (requestLeave.isPressed() && leaveState == LeaveState.MANUAL) {
                    requestLeaving("A button request");
                }

                if (retryLeave.isPressed() && leaveState == LeaveState.FAILED) {
                    requestLeaving("X button retry");
                }

                if (isManualDriveEnabled()) {
                    robot.setTeleOpDrive(
                            new DriveVector(
                                    -gamepad1.left_stick_y,
                                    -gamepad1.left_stick_x,
                                    -gamepad1.right_stick_x
                            ),
                            true,
                            false
                    );
                }

                robot.update();
                evaluateLeaveProgress();
                sendTelemetry();
            }
        } finally {
            cleanupRobot();
        }
    }

    private void setupRobot() {
        if (!OpModeStorage.initialized.get()) {
            OpModeStorage.resetToDefault();
        }

        selectedAlliance = USE_OPMODE_STORAGE
                ? OpModeStorage.allianceColor.get()
                : AllianceColor.Companion.from(RED_ALLIANCE);

        CommonKt.init(selectedAlliance);
        selectedStartPose = resolveStartPose();

        robot = new Robot(telemetry, hardwareMap, selectedAlliance, RobotMode.TEST, selectedStartPose);
        robot.debug = false;
        robot.setManualBrake(false);
        robot.setSmartIntakeControl(false);
        robot.setSmartShooterControl(false);

        leaveTimer = new Timer(TimeUnit.SECONDS);
        leavePathStarted = false;
        leaveArrived = false;
        leaveAttempts = 0;
        lastLeaveStartSucceeded = false;
        leaveElapsedAtArrivalSec = Double.NaN;
        lastLeaveTarget = null;
    }

    private void setupControls() {
        requestLeave = new GpFancyButton(FancyButton.PressType.RisingEdge, () -> gamepad1.a);
        retryLeave = new GpFancyButton(FancyButton.PressType.RisingEdge, () -> gamepad1.x);
        cancelLeave = new GpFancyButton(FancyButton.PressType.RisingEdge, () -> gamepad1.b);
    }

    private Pose resolveStartPose() {
        if (USE_OPMODE_STORAGE && OpModeStorage.pose.get() != null) {
            return OpModeStorage.pose.get();
        }

        if (USE_CUSTOM_START_POSE) {
            // The custom start pose was exactly the garden start pose
            // (9, 25, 0 deg); it now reads straight from the Constants tree.
            return org.firstinspires.ftc.teamcode.planners.Constants.StartPoses.gardenArea;
        }

        if (START_POSE_PRESET == StartPosePreset.LOADING) {
            return org.firstinspires.ftc.teamcode.planners.Constants.StartPoses.loadingArea;
        }

        return org.firstinspires.ftc.teamcode.planners.Constants.StartPoses.gardenArea;
    }

    private void requestLeaving(String source) {
        leaveAttempts++;
        Pose correctedPose = robot.getPoseCompensatedForVelocity();

        if (!leaveZone.isTouchingWall(correctedPose)) {
            leaveArrived = true;
            leaveState = LeaveState.ARRIVED;
            leaveElapsedAtArrivalSec = 0.0;
            lastLeaveStartSucceeded = true;
            lastLeaveTarget = correctedPose;
            leaveStatusReason = "Already clear of the walls; no move required.";
            return;
        }

        Pose target = leaveZone.leaveTarget(correctedPose);
        lastLeaveTarget = target;
        // A straight line out from the wall, heading held: the leave target
        // keeps the robot's heading, so linear interpolation holds it.
        Path path = Paths.line(correctedPose, target).linear(correctedPose, target);
        try {
            robot.follower.follow(path);
        } catch (RuntimeException followFailure) {
            robot.follower.stop();
            leaveState = LeaveState.FAILED;
            leavePathStarted = false;
            leaveArrived = false;
            leaveElapsedAtArrivalSec = Double.NaN;
            lastLeaveStartSucceeded = false;
            leaveStatusReason = "Leave follow failed to start: " + followFailure.getMessage()
                    + ". Press X to retry.";
            return;
        }

        lastLeaveStartSucceeded = true;
        leavePathStarted = robot.follower.following();
        if (leavePathStarted) {
            leaveTimer.reset();
            leaveElapsedAtArrivalSec = Double.NaN;
            leaveArrived = false;
            leaveState = LeaveState.FOLLOWING;
            leaveStatusReason = source + " succeeded; following path to clear the wall.";
            return;
        }

        leaveArrived = !leaveZone.isTouchingWall(robot.getPoseCompensatedForVelocity());
        if (leaveArrived) {
            robot.breakFollowing();
            leaveState = LeaveState.ARRIVED;
            leaveElapsedAtArrivalSec = 0.0;
            leaveStatusReason = "Already clear after follow request; no path required.";
        } else {
            leaveState = LeaveState.FAILED;
            leaveElapsedAtArrivalSec = Double.NaN;
            leaveStatusReason = "Leave request ended without active follower path. Press X to retry.";
        }
    }

    private void evaluateLeaveProgress() {
        if (leaveState != LeaveState.FOLLOWING || !leavePathStarted) {
            return;
        }

        Pose compensatedPose = robot.getPoseCompensatedForVelocity();
        boolean clear = !leaveZone.isTouchingWall(compensatedPose);
        boolean pathComplete = !robot.follower.following() || (robot.follower.atParametricEnd() && !robot.follower.isBusy());

        if (clear && pathComplete) {
            leaveArrived = true;
            leaveState = LeaveState.ARRIVED;
            leaveElapsedAtArrivalSec = leaveTimer.get(TimeUnit.SECONDS);
            leaveStatusReason = "Path completed and clear of the walls.";
            return;
        }

        if (pathComplete && !clear) {
            leaveState = LeaveState.FAILED;
            leavePathStarted = false;
            leaveArrived = false;
            leaveElapsedAtArrivalSec = Double.NaN;
            leaveStatusReason = "Follower settled still touching a wall. Press X to retry.";
            robot.breakFollowing();
        }
    }

    private void cancelLeaving(String reason) {
        robot.breakFollowing();
        leavePathStarted = false;
        leaveArrived = false;
        leaveElapsedAtArrivalSec = Double.NaN;
        leaveState = LeaveState.MANUAL;
        leaveStatusReason = reason;
    }

    private boolean isManualDriveEnabled() {
        return leaveState == LeaveState.MANUAL || leaveState == LeaveState.FAILED;
    }

    private void cleanupRobot() {
        if (robot == null) {
            return;
        }
        robot.stopEverything();
    }

    private void sendTelemetry() {
        Pose pose = robot.getPose();
        Pose compensatedPose = robot.getPoseCompensatedForVelocity();
        double distanceToWall = leaveZone.distanceToNearestWall(compensatedPose);
        boolean touching = leaveZone.isTouchingWall(compensatedPose);

        telemetry.addLine("=== LEAVE TEST ===");
        telemetry.addLine("Controls: LS=drive, RSX=turn, A=request leave, X=retry after failure, B=cancel to manual");
        telemetry.addData("Alliance", selectedAlliance);
        telemetry.addData("Configured start pose", selectedStartPose);
        telemetry.addData("Manual control enabled", isManualDriveEnabled());

        telemetry.addData("Pose", pose);
        telemetry.addData("Compensated pose", compensatedPose);
        telemetry.addData("Distance to nearest wall (in)", String.format(Locale.US, "%.2f", distanceToWall));
        telemetry.addData("isTouchingWall", touching);
        telemetry.addData("Leave target", lastLeaveTarget);

        telemetry.addData("Leave state", leaveState);
        telemetry.addData("Leave status", leaveStatusReason);
        telemetry.addData("Last leave start success", lastLeaveStartSucceeded);
        telemetry.addData("Leave path started", leavePathStarted);
        telemetry.addData("Leave arrived", leaveArrived);
        telemetry.addData("Leave attempts", leaveAttempts);
        telemetry.addData(
                "Leave elapsed (s)",
                leavePathStarted
                        ? String.format(Locale.US, "%.2f", Double.isNaN(leaveElapsedAtArrivalSec) ? leaveTimer.get(TimeUnit.SECONDS) : leaveElapsedAtArrivalSec)
                        : "N/A"
        );

        telemetry.addData("Follower mode", robot.follower.mode());
        telemetry.addData("Follower following", robot.follower.following());
        telemetry.addData("Follower holding", robot.follower.holding());
        telemetry.addData("Follower busy", robot.follower.isBusy());
        telemetry.addData("Follower at parametric end", robot.follower.atParametricEnd());
        telemetry.addData("Follower completion", String.format(Locale.US, "%.2f", robot.follower.completion()));
        telemetry.addData("Follower remaining distance", String.format(Locale.US, "%.2f", robot.follower.remainingDistance()));
        telemetry.addData("Follower distance to endpoint", String.format(Locale.US, "%.2f", robot.follower.distanceToEndpoint()));
        telemetry.addData("Follower path index", robot.follower.pathIndex());
        telemetry.addData("Follower holdEnd", robot.follower.holdEnd.get());
        telemetry.addData("Follower brakeAtEnd", Constants.FOLLOWER_BRAKE_AT_END.get());

        telemetry.update();
    }
}
