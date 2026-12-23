package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.rmsftc.cmd2.scheduler.InstanceHolder;
import com.rmsftc.cmd2.scheduler.StreamScheduler;
import com.rmsftc.ftc.ArchitecturalOpMode;
import com.rmsftc.utils.RobotMode;

import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.util.CompTeleNames;
import org.firstinspires.ftc.teamcode.util.dashboard.DashboardVars;

/**
 * Cmd2 (stream/subsystem) TeleOp, alongside MainTeleOp and the cmd1
 * CommandTeleOp for comparison. Subsystems own default commands; the
 * manager tick executes the cmd2 singleton scheduler before onLoop,
 * so onLoop only updates the robot and telemetry — drive resumes
 * automatically when park ends, with no reschedule step.
 *
 * <p>A fresh StreamScheduler is installed as the cmd2 singleton in
 * onInit, before any gamepad stream trigger is created (triggers
 * auto-register with the singleton), and replaced with an empty one
 * on cleanup. The singleton's trigger/subsystem registries are never
 * cleared by reset/cancelAll in BA 1.1.0, so without this, bindings
 * from a previous OpMode would keep polling in the next one.
 */
@TeleOp(name = CompTeleNames.STREAM_TWO_DRIVERS, group = org.firstinspires.ftc.teamcode.pedro.Constants.COMPETITION_GROUP)
public class StreamTeleOp extends ArchitecturalOpMode {

    private Robot robot;
    private StreamTeleOpCommands commands;
    private StreamScheduler scheduler;
    private boolean cleanedUp;

    protected boolean oneController = false;

    @Override
    protected void onInit() {
        robot = createRobot();
        robot.debug = true;
        robot.setManualBrake(false);
        robot.setSmartIntakeControl(true);
        robot.setSmartShooterControl(false);
        DashboardVars.upload(MainTeleOp.AUTO_FIRE_HEADING_TOLERANCE_DEGREES);
        scheduler = new StreamScheduler();
        InstanceHolder.setSchedulerInstance(scheduler);
        com.rmsftc.ftc.GamepadStreamTriggers primary = gamepad1StreamTriggers();
        commands = StreamTeleOpCommands.install(robot, gamepad1,
                oneController ? gamepad1 : gamepad2,
                primary,
                oneController ? primary : gamepad2StreamTriggers(),
                oneController, scheduler);
    }

    protected Robot createRobot() {
        return new Robot(telemetry, hardwareMap, OpModeStorage.allianceColor.get(),
                RobotMode.TELEOP, OpModeStorage.pose.get());
    }

    @Override
    protected void onStart() {
        OpModeStorage.beginTeleOp();
        robot.start();
        // Defaults queue themselves on the first scheduler execute.
    }

    @Override
    protected void onLoop() {
        if (cleanedUp) return;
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
                if (scheduler != null) scheduler.cancelAll();
                InstanceHolder.setSchedulerInstance(new StreamScheduler());
                robot.setSmartIntakeControl(false);
                robot.setSmartShooterControl(false);
                robot.setTeleOpDrive = false;
                try {
                    if (commands != null) commands.cancelParking();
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

    @TeleOp(name = CompTeleNames.STREAM_ONE_DRIVER, group = org.firstinspires.ftc.teamcode.pedro.Constants.COMPETITION_GROUP)
    public static class StreamTeleOneController extends StreamTeleOp {
        public StreamTeleOneController() {
            this.oneController = true;
        }
    }
}
