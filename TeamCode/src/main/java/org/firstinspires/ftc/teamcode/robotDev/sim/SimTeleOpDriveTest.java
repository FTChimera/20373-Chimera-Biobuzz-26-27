package org.firstinspires.ftc.teamcode.robotDev.sim;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.DriveVector;
import com.rmsftc.utils.RobotMode;
import com.rmsftc.utils.math.Pose;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.planners.CommonKt;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.util.poses.PoseFactory;

/**
 * Sim #7: gamepad drive test for the ftcsim drivetrain mapping.
 *
 * <p>Sim #1 times out with the robot crawling or bolting off the field, so
 * this OpMode measures the drivetrain plant directly, with no path follower
 * in the loop. It drives the robot exactly like MainTeleOp does (same
 * Robot.setTeleOpDrive path), robot-centric, from the RED garden start
 * (9, 25, 0 deg).
 *
 * <p>Controls (gamepad1, in the sim driver station):
 * <ul>
 *   <li>Hold X: fixed forward drive, +0.5 on the DriveVector. This is the
 *       decisive test: watch the 3D view and the telemetry pose. Forward
 *       from (9, 25, 0 deg) is +x (east). If it goes straight +x, the
 *       drivetrain mapping is fine and the Sim #1 problem is the follower
 *       or the path. If it spins, strafes, or goes -x, the mapping is
 *       wrong (motor/mechanism directions in the ftcsim robot config).</li>
 *   <li>Left stick: drive forward/strafe, right stick X: turn. Same signs
 *       as MainTeleOp.</li>
 * </ul>
 *
 * <p>Note: Robot.setTeleOpDrive scales the vector by the TeleOp drive scale
 * (0.7), so a commanded 0.5 arrives at the motors as ~0.35. The telemetry
 * shows the read-back motor powers, which are the real commanded values.
 */
@TeleOp(name = "Sim #7 TeleOp Drive Test", group = "Sim diagnostics")
public class SimTeleOpDriveTest extends OpMode {
    private static final double FIXED_FORWARD = 0.5;

    private Robot robot;
    private final DcMotor[] motors = new DcMotor[4];
    private GoBildaPinpointDriver pinpoint;
    private Pose baseline;
    private final double[] baselineTicks = new double[4];
    private boolean baselineSet;

    @Override
    public void init() {
        CommonKt.init(AllianceColor.RED);
        Pose shared = Constants.StartPoses.gardenArea;
        Pose start = PoseFactory.of(shared.x(), shared.y(), shared.heading());
        robot = new Robot(telemetry, hardwareMap, AllianceColor.RED, RobotMode.TELEOP, start);
        robot.smartIntakeControl = false;
        robot.smartShooterControl = false;
        robot.debug = false;
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class,
                org.firstinspires.ftc.teamcode.pedro.Constants.PINPOINT_CONFIG.name.get());
        motors[0] = hardwareMap.get(DcMotor.class, org.firstinspires.ftc.teamcode.pedro.Constants.MECANUM_CONFIG.frontLeftName.get());
        motors[1] = hardwareMap.get(DcMotor.class, org.firstinspires.ftc.teamcode.pedro.Constants.MECANUM_CONFIG.backLeftName.get());
        motors[2] = hardwareMap.get(DcMotor.class, org.firstinspires.ftc.teamcode.pedro.Constants.MECANUM_CONFIG.frontRightName.get());
        motors[3] = hardwareMap.get(DcMotor.class, org.firstinspires.ftc.teamcode.pedro.Constants.MECANUM_CONFIG.backRightName.get());
        telemetry.addData("Sim #7", "Hold X for fixed +0.5 forward; sticks otherwise (robot-centric). Start (9, 25, 0 deg).");
        telemetry.update();
    }

    @Override
    public void start() {
        robot.start();
    }

    @Override
    public void loop() {
        boolean fixedForward = gamepad1.x;
        DriveVector drive = fixedForward
                ? new DriveVector(FIXED_FORWARD, 0, 0)
                : new DriveVector(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
        robot.setTeleOpDrive(drive, false, false);
        robot.update();

        Pose measured = robot.getPose();
        double rawX = pinpoint.getPosX(DistanceUnit.INCH);
        double rawY = pinpoint.getPosY(DistanceUnit.INCH);
        double rawHeading = pinpoint.getHeading(AngleUnit.RADIANS);
        double[] ticks = new double[4], powers = new double[4];
        for (int i = 0; i < motors.length; i++) {
            ticks[i] = motors[i].getCurrentPosition();
            powers[i] = motors[i].getPower();
        }
        if (!baselineSet) {
            baseline = measured;
            System.arraycopy(ticks, 0, baselineTicks, 0, ticks.length);
            baselineSet = true;
        }
        double moved = Math.hypot(measured.x() - baseline.x(), measured.y() - baseline.y());
        double headingChange = measured.heading() - baseline.heading();
        while (headingChange > Math.PI) headingChange -= 2 * Math.PI;
        while (headingChange < -Math.PI) headingChange += 2 * Math.PI;

        telemetry.addData("Mode", fixedForward ? "FIXED FORWARD +0.5 (hold X)" : "STICKS (robot-centric)");
        telemetry.addData("Commanded (fwd, strafe, turn)", drive.forward() + ", " + drive.strafe() + ", " + drive.turn());
        telemetry.addData("Motor powers FL, BL, FR, BR", powers[0] + ", " + powers[1] + ", " + powers[2] + ", " + powers[3]);
        telemetry.addData("Motor ticks FL, BL, FR, BR", ticks[0] + ", " + ticks[1] + ", " + ticks[2] + ", " + ticks[3]);
        telemetry.addData("Localizer pose (in, rad)", "(" + measured.x() + ", " + measured.y() + ", " + measured.heading() + ")");
        telemetry.addData("Raw Pinpoint (in, rad)", "(" + rawX + ", " + rawY + ", " + rawHeading + ")");
        telemetry.addData("Moved from start (in, deg)", moved + ", " + Math.toDegrees(headingChange));
        telemetry.update();
    }

    @Override
    public void stop() {
        try {
            if (robot != null) robot.stopEverything();
        } finally {
            for (DcMotor motor : motors) {
                if (motor != null) motor.setPower(0);
            }
        }
    }
}
