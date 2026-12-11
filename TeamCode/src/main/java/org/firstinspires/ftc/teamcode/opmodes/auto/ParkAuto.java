package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.api.Paths;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.rmsftc.ftc.ArchitectureManager;
import com.rmsftc.ftc.ArchitecturalOpMode;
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
import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.RobotMode;
import com.rmsftc.utils.math.Pose;
import org.firstinspires.ftc.teamcode.util.game.Field;
import org.firstinspires.ftc.teamcode.util.game.LeaveZone;
import org.firstinspires.ftc.teamcode.util.poses.PoseFactory;

@Autonomous(name = "Park Auto", preselectTeleOp = MainTeleOp.NAME)
public class ParkAuto extends ArchitecturalOpMode {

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
    private final LeaveZone leaveZone = new LeaveZone();
    private boolean parkStarted;
    private boolean leaveStarted;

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

        follower = Constants.createFollower(hardwareMap).withLogger(followerLog -> telemetry.addLine(followerLog.toString()));
        Pose parkPose = org.firstinspires.ftc.teamcode.planners.Constants.ParkPoses.poseFor(
                OpModeStorage.parkPosition.get(), alliance);
        follower.localizer.setPose(selectedPose.pose);
        field = new Field(alliance, 17, 17);
        if (isStopRequested()) return;
        manager.schedule(DrivetrainCommands.follow(follower,
                field.generateTransitPath(selectedPose.pose, parkPose)));
    }

    @Override
    protected void onLoop() {
        follower.update();
        // Same stop rule as the other autos: turn off only once the robot
        // has settled in the park zone (velocity under 2 in/s), but still
        // stop at the 30-second auto deadline even if it never settles.
        if (getRuntime() >= RobotMode.AUTONOMOUS.getTimeLimit()
                || (!follower.following()
                && field.isRobotOverlappingLoadingZone(PoseFactory.of(follower.localizer.pose()))
                && follower.localizer.velocity().toVector2D().magnitude() <= 2)) {
            interrupt();
        }
        Pose current = PoseFactory.of(follower.localizer.pose());
        if (follower.following()) {
            parkStarted = true;
        }
        // Leave is the fallback when the park follow ran and ended outside
        // the zone: drive straight off the wall. It goes through the same
        // follow-command mechanism as the park, so the scheduler owns the
        // follower handoff instead of a raw follow racing the park command.
        if (!leaveStarted && parkStarted && !follower.following()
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
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop();
        }
        super.onStop();
    }
}
