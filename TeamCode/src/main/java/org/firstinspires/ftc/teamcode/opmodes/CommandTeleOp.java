package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.rmsftc.ftc.ArchitecturalOpMode;
import com.rmsftc.utils.RobotMode;

import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.util.CompTeleNames;
import org.firstinspires.ftc.teamcode.util.dashboard.DashboardVars;

/**
 * Command-based TeleOp (BA cmd1), alongside MainTeleOp with the same
 * bindings and behavior. Gamepad presses schedule commands through
 * gamepad triggers (see {@link TeleOpCommands}); the manager ticks the
 * scheduler before onLoop, so commands execute first and onLoop only
 * reschedules drive when park releases the follower, then updates the
 * robot and telemetry.
 *
 * <p>MainTeleOp remains the competition TeleOp until this one is
 * proven on the robot; nothing here replaces it.
 */
@TeleOp(name = CompTeleNames.COMMAND_TWO_DRIVERS, group = org.firstinspires.ftc.teamcode.pedro.Constants.COMPETITION_GROUP)
public class CommandTeleOp extends ArchitecturalOpMode {

    private Robot robot;
    private TeleOpCommands commands;
    private boolean cleanedUp;

    protected boolean oneController = false;

    @Override
    protected void onInit() {
        // Stored config applies as-is, same as MainTeleOp: nothing here
        // resets it (resetToDefault persists and clobbered alliance).
        robot = createRobot();
        robot.debug = true;
        robot.setManualBrake(false);
        robot.setSmartIntakeControl(true);
        robot.setSmartShooterControl(false);
        DashboardVars.upload(MainTeleOp.AUTO_FIRE_HEADING_TOLERANCE_DEGREES);
        commands = TeleOpCommands.install(robot, gamepad1, oneController ? gamepad1 : gamepad2,
                gamepad1Triggers(), oneController ? gamepad1Triggers() : gamepad2Triggers(),
                oneController, manager.scheduler());
    }

    protected Robot createRobot() {
        return new Robot(telemetry, hardwareMap, OpModeStorage.allianceColor.get(),
                RobotMode.TELEOP, OpModeStorage.pose.get());
    }

    @Override
    protected void onStart() {
        // TeleOp starts: phase TELEOP, no pose reset (resumes the pose
        // auto left). robot.start() stamps the match timer before the
        // first scheduler tick reads elapsed/remaining time.
        OpModeStorage.beginTeleOp();
        robot.start();
        commands.scheduleDefaults();
    }

    @Override
    protected void onLoop() {
        if (cleanedUp) return;
        // Commands already executed in the manager tick. Drive is
        // rescheduled here after park releases the follower (cmd1 has
        // no default-command registry); it executes next tick.
        commands.ensureDriveScheduled();
        robot.telemetry.addData("Trim", robot.driverTrims.telemetryString());
        robot.telemetry.addData("Parking", "requested=%s started=%s auto cancelled=%s",
                commands.state.parkingRequested, commands.state.parkingInitiated,
                commands.state.automaticParkingCancelled);
        robot.telemetry.addData("Commands", "drive=%s park=%s",
                commands.driveScheduled(), commands.parkScheduled());
        robot.update();
        robot.telemetry.update();
    }

    private void cleanup() {
        if (cleanedUp) return;
        cleanedUp = true;
        try {
            if (robot != null) {
                // Cancel commands first so their end()s cannot fight
                // stopEverything.
                manager.cancelAllCommands();
                robot.setSmartIntakeControl(false);
                robot.setSmartShooterControl(false);
                robot.setTeleOpDrive = false;
                try {
                    commands.cancelParking();
                } finally {
                    robot.stopEverything();
                }
            }
        } finally {
            OpModeStorage.endMatch();
        }
    }

    @Override
    public void onStop() {
        try {
            cleanup();
        } finally {
            super.onStop();
        }
    }

    @TeleOp(name = CompTeleNames.COMMAND_ONE_DRIVER, group = org.firstinspires.ftc.teamcode.pedro.Constants.COMPETITION_GROUP)
    public static class CommandTeleOneController extends CommandTeleOp {
        public CommandTeleOneController() {
            this.oneController = true;
        }
    }
}
