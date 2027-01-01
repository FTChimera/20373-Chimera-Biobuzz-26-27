package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.rmsftc.ftc.ArchitectureManager;
import com.rmsftc.ftc.ArchitecturalOpMode;
import com.rmsftc.cmd1.cmd.Command;
import com.rmsftc.utils.Clock;
import com.rmsftc.utils.ftc.telemetry.GamepadMenu;
import com.rmsftc.utils.ftc.telemetry.TelemetryLogger;
import com.rmsftc.utils.telemetry.selection.AnswerChoice;
import com.rmsftc.utils.telemetry.selection.Choices;
import com.rmsftc.utils.telemetry.selection.Prompter;
import com.rmsftc.utils.telemetry.selection.Question;
import com.rmsftc.utils.telemetry.selection.Select;

import org.firstinspires.ftc.teamcode.opmodes.MainTeleOp;
import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Follower;
import org.firstinspires.ftc.teamcode.planners.commands.DrivetrainCommands;
import org.firstinspires.ftc.teamcode.planners.commands.ParkingCommand;
import org.firstinspires.ftc.teamcode.planners.CommonKt;
import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.RobotMode;
import com.rmsftc.utils.math.Pose;
import org.firstinspires.ftc.teamcode.util.game.Field;
import org.firstinspires.ftc.teamcode.util.game.LeaveZone;
import org.firstinspires.ftc.teamcode.util.poses.PoseFactory;

@Disabled
@Deprecated
@Autonomous(name = "Park Auto", preselectTeleOp = MainTeleOp.NAME)
public class ParkAutoNum1 extends ArchitecturalOpMode {

    enum StartPose {
        RED_UNTIPPED(org.firstinspires.ftc.teamcode.planners.Constants.ParkAutoStartPoses.redUntippedStart()),
        RED_TIPPED(org.firstinspires.ftc.teamcode.planners.Constants.ParkAutoStartPoses.redTippedStart()),
        BLUE_UNTIPPED(org.firstinspires.ftc.teamcode.planners.Constants.ParkAutoStartPoses.blueUntippedStart()),
        BLUE_TIPPED(org.firstinspires.ftc.teamcode.planners.Constants.ParkAutoStartPoses.blueTippedStart());

        public final Pose pose;

        StartPose(Pose pose) {
            this.pose = pose;
        }
    }

    private StartPose selectedPose = StartPose.RED_TIPPED;
    private Follower follower;
    private Field field;
    private Pose parkPose;
    private final LeaveZone leaveZone = new LeaveZone();
    private boolean parkStarted;
    private boolean leaveStarted;
    private Command parkCommand;
    private double lastParkAttemptTime = Double.NEGATIVE_INFINITY;
    private Clock.Helper time;

    @Override
    protected void onInit() {
        // Selection happens before Robot initialization. onInit() runs
        // during the init phase, so the selection loop blocks here
        // exactly as it did in runOpMode().
        Prompter prompter = new Prompter(new TelemetryLogger(telemetry),
                new Question("Start pose", new Choices(
                        selectedPose.ordinal(),
                        Select.a(StartPose.RED_UNTIPPED.name()),
                        Select.a(StartPose.RED_TIPPED.name()),
                        Select.a(StartPose.BLUE_UNTIPPED.name()),
                        Select.a(StartPose.BLUE_TIPPED.name()))));
        GamepadMenu menu = new GamepadMenu(prompter, gamepad1);

        while (opModeInInit()) {
            menu.update();
            // PLAY confirms whatever is highlighted (or already answered).
            AnswerChoice pick = menu.isFinished()
                    ? menu.getAnswers().get(0)
                    : prompter.current().choices.getSelected();
            selectedPose = StartPose.valueOf(pick.name);

            telemetry.addLine("=== PARK AUTO CONFIGURATION ===");
            telemetry.addData("Selected Start", selectedPose);
            telemetry.addData("X", selectedPose.pose.x());
            telemetry.addData("Y", selectedPose.pose.y());
            telemetry.addLine("");
            telemetry.addLine("D-PAD UP / DOWN: Change start pose, A: Confirm");
            telemetry.addLine("Press PLAY to confirm");

            telemetry.update();
        }
    }

    @Override
    protected void build(ArchitectureManager manager) {
        AllianceColor alliance =
                selectedPose.name().startsWith("RED")
                        ? AllianceColor.RED
                        : AllianceColor.BLUE;

        OpModeStorage.allianceColor.set(alliance);
        CommonKt.init(alliance);
        OpModeStorage.beginAuto(selectedPose.pose);
        Constants.PINPOINT_CONFIG.resetMode.set(PinpointLocalizer.ResetMode.RESET_AND_RECALIBRATE_IMU);
        follower = createFollower().withLogger(followerLog -> telemetry.addLine(followerLog.toString()));
        follower.holdEnd.set(true);
        Constants.FOLLOWER_BRAKE_AT_END.set(false);
        parkPose = org.firstinspires.ftc.teamcode.planners.Constants.ParkPoses.poseFor(
                OpModeStorage.parkPosition.get(), alliance);
        follower.localizer.setPose(selectedPose.pose);
        field = new Field(alliance, 17, 17);
        time = new Clock.Helper(clock());
        if (isStopRequested()) return;
        scheduleParking();
    }

    protected Follower createFollower() {
        return Constants.createFollower(hardwareMap);
    }

    protected Clock clock() {
        return Clock.SYSTEM;
    }

    private void scheduleParking() {
        parkCommand = new ParkingCommand(follower, field, parkPose, clock(),
                reason -> telemetry.addData("Park path unavailable", reason));
        lastParkAttemptTime = getRuntime();
        manager.schedule(parkCommand);
        parkStarted = true;
    }

    private boolean atParkPose(Pose current) {
        if (parkPose == null) return false;
        double headingError = Math.atan2(
                Math.sin(parkPose.heading() - current.heading()),
                Math.cos(parkPose.heading() - current.heading()));
        return current.distance(parkPose)
                <= org.firstinspires.ftc.teamcode.planners.Constants.Robot.Park
                        .ARRIVAL_POSITION_TOLERANCE_IN
                && Math.abs(headingError) <= Math.toRadians(
                        org.firstinspires.ftc.teamcode.planners.Constants.Robot.Park
                                .ARRIVAL_HEADING_TOLERANCE_DEG);
    }

    @Override
    protected void onLoop() {
        time.update();
        follower.update(time.dtSeconds());
        Pose current = PoseFactory.of(follower.localizer.pose());
        // Same stop rule as the other autos: turn off only once the robot
        // has settled on the selected park pose (velocity under 2 in/s),
        // not merely overlapping the zone, but still stop at the
        // 30-second auto deadline even if it never settles.
        if (getRuntime() >= RobotMode.AUTONOMOUS.getTimeLimit()
                || (!follower.following() && ParkingCommand.settledAt(follower, parkPose))) {
            interrupt();
            return;
        }
        if (follower.following()) {
            parkStarted = true;
        }
        // A park follow that ended idle short of the pose (overlapping
        // the zone or not) is retried; a follower still holding the
        // endpoint is correcting toward it and is left alone.
        if (parkStarted && follower.idle() && !atParkPose(current)
                && !manager.scheduler().isScheduled(parkCommand)
                && getRuntime() - lastParkAttemptTime >= org.firstinspires.ftc.teamcode.planners.Constants.Robot.Park.RETRY_INTERVAL_SEC
                && (field.isRobotOverlappingLoadingZone(current)
                || !leaveZone.isTouchingWall(current))) {
            scheduleParking();
        }
        // Leave is the fallback when the park follow ran and ended outside
        // the zone: drive straight off the wall. It goes through the same
        // follow-command mechanism as the park, so the scheduler owns the
        // follower handoff instead of a raw follow racing the park command.
        if (!leaveStarted && parkStarted && !follower.following()
                && !manager.scheduler().isScheduled(parkCommand)
                && !field.isRobotOverlappingLoadingZone(current)
                && leaveZone.isTouchingWall(current)) {
            Pose target = leaveZone.leaveTarget(current);
            manager.schedule(DrivetrainCommands.follow(follower,
                    Paths.line(current, target).linear(current, target)));
            leaveStarted = true;
        }
        telemetry.update();
    }

    @Override
    public void onStop() {
        try {
            if (follower != null) {
                try {
                    if (parkCommand != null && manager.scheduler().isScheduled(parkCommand)) {
                        manager.cancel(parkCommand);
                    }
                    OpModeStorage.setEndVals(PoseFactory.of(follower.localizer.pose()));
                } finally {
                    try {
                        follower.stop();
                    } finally {
                        follower.drivetrain.stop();
                    }
                }
            }
        } finally {
            super.onStop();
        }
    }
}
