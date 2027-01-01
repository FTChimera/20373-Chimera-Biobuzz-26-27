package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.Clock;
import com.rmsftc.utils.RobotMode;
import com.rmsftc.utils.math.Pose;

import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.fakeHw.FakeDcMotorEx;
import org.firstinspires.ftc.teamcode.pedro.Follower;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.ParkPosition;
import org.firstinspires.ftc.teamcode.testing.FtcSimulationRule;
import org.firstinspires.ftc.teamcode.testing.OpModeRunner;
import org.firstinspires.ftc.teamcode.testing.RecordingTelemetry;
import org.firstinspires.ftc.teamcode.testing.RobotTestRig;
import org.junit.Rule;
import org.junit.Test;

import static org.junit.Assert.*;

public class ParkAutoSimulationTest {
    @Rule public final FtcSimulationRule simulation = new FtcSimulationRule();

    public static final class Example extends ParkAutoNum1 {
        private final RobotTestRig rig;

        Example(RobotTestRig rig) {
            this.rig = rig;
        }

        @Override protected Follower createFollower() {
            return rig.createRobot(telemetry, OpModeStorage.allianceColor.get(),
                    RobotMode.AUTONOMOUS, OpModeStorage.pose.get()).follower;
        }

        @Override protected Clock clock() {
            return rig.clock;
        }
    }

    @Test public void parkingRunsToSelectedPoseAndHandsAllianceAndMeasuredPoseToTeleOp() throws Exception {
        for (AllianceColor color : new AllianceColor[]{AllianceColor.RED, AllianceColor.BLUE}) {
            for (ParkPosition position : ParkPosition.values()) {
                OpModeStorage.allianceColor.set(color.isRed() ? AllianceColor.BLUE : AllianceColor.RED);
                OpModeStorage.parkPosition.set(position);
                OpModeStorage.initialized.set(false);
                try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
                    Example mode = new Example(rig);
                    java.lang.reflect.Field selection = ParkAutoNum1.class.getDeclaredField("selectedPose");
                    selection.setAccessible(true);
                    selection.set(mode, color.isRed() ? ParkAutoNum1.StartPose.RED_TIPPED
                            : ParkAutoNum1.StartPose.BLUE_TIPPED);
                    OpModeRunner<Example> runner = new OpModeRunner<>(mode, rig.hardwareMap,
                            new RecordingTelemetry(), simulation.clock, 20_000_000, 1800)
                            .startAfterTicks(5).beforeTick(r -> rig.advance(0.02));
                    OpModeRunner.Result result = runner.run();
                    assertEquals(OpModeRunner.Outcome.STOP_REQUESTED, result.outcome);
                    assertEquals(color, OpModeStorage.allianceColor.get());
                    assertTrue(OpModeStorage.initialized.get());
                    Pose target = Constants.ParkPoses.poseFor(position, color);
                    Pose actual = Pose.fromPedro(rig.localizer.pose());
                    assertTrue(color + " " + position + ": " + actual, actual.distance(target) <= 0.5);
                    double error = target.heading() - actual.heading();
                    assertTrue(Math.abs(Math.atan2(Math.sin(error), Math.cos(error))) <= Math.toRadians(5));
                    assertTrue("Park stop must not coast through an unfinished turn",
                            Math.abs(rig.localizer.velocity().omega) <= Math.toRadians(
                                    Constants.Robot.Park.ANGULAR_SPEED_TOLERANCE_DEG_PER_SEC));
                    assertEquals(actual.x(), OpModeStorage.pose.get().x(), 1e-9);
                    assertEquals(actual.y(), OpModeStorage.pose.get().y(), 1e-9);
                    assertTrue(runner.ticks() <= 1506);
                    for (FakeDcMotorEx motor : rig.motors) assertEquals(0, motor.getPower(), 0);
                }
            }
        }
    }
}
