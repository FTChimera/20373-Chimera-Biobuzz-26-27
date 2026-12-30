package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.config.OpModeStorageSimTest;
import org.firstinspires.ftc.teamcode.config.ConfigOpModeTest;
import org.firstinspires.ftc.teamcode.mechanisms.DriverTrimsTest;
import org.firstinspires.ftc.teamcode.mechanisms.RobotUpdateTest;
import org.firstinspires.ftc.teamcode.mechanisms.RobotDashboardSimTest;
import org.firstinspires.ftc.teamcode.mechanisms.RobotParkingTest;
import org.firstinspires.ftc.teamcode.mechanisms.SimFakesTest;
import org.firstinspires.ftc.teamcode.mechanisms.VisionArducamTest;
import org.firstinspires.ftc.teamcode.mechanisms.VisionLifecycleTest;
import org.firstinspires.ftc.teamcode.planners.DynamicCycleCommandTest;
import org.firstinspires.ftc.teamcode.planners.PartnerSpeedCutsTest;
import org.firstinspires.ftc.teamcode.planners.commands.FlowerMotionTest;
import org.firstinspires.ftc.teamcode.planners.commands.ParkingCommandTest;
import org.firstinspires.ftc.teamcode.opmodes.auto.ParkAutoSimulationTest;
import org.firstinspires.ftc.teamcode.opmodes.auto.ParkLeaveEndgameTest;
import org.firstinspires.ftc.teamcode.pedro.procedures.EKFPinpointTuningMathTest;
import org.firstinspires.ftc.teamcode.planners.UtilityPosesTest;
import org.firstinspires.ftc.teamcode.planners.modules.FromShootAnyPositionTest;
import org.firstinspires.ftc.teamcode.planners.modules.FromStartGardenPoseTest;
import org.firstinspires.ftc.teamcode.opmodes.auto.GardenTwoTipAutoTest;
import org.firstinspires.ftc.teamcode.opmodes.auto.templates.CustomPathAutoTest;
import org.firstinspires.ftc.teamcode.planners.modules.NullPlannerTest;
import org.firstinspires.ftc.teamcode.planners.modules.SideSwitchShootTest;
import org.firstinspires.ftc.teamcode.planners.modules.HiveBaseClearanceTest;
import org.firstinspires.ftc.teamcode.planners.tree.TreeStateTest;
import org.firstinspires.ftc.teamcode.robotDev.sim.DriveDiagnosticProgressTest;
import org.firstinspires.ftc.teamcode.robotDev.sim.SimHoldJitterMetricsTest;
import org.firstinspires.ftc.teamcode.robotDev.sim.SimIntakeTransferMetricsTest;
import org.firstinspires.ftc.teamcode.robotDev.sim.SimShooterStepMetricsTest;
import org.firstinspires.ftc.teamcode.robotDev.sim.SimSotmAimMetricsTest;
import org.firstinspires.ftc.teamcode.robotDev.customSW.TestRobotUtilMathGeomAndFeatureRegistrarTest;
import org.firstinspires.ftc.teamcode.opmodes.auto.GardenSoloAutoSimulationTest;
import org.firstinspires.ftc.teamcode.opmodes.auto.GardenSoloAutoPartnerSimulationTest;
import org.firstinspires.ftc.teamcode.opmodes.auto.PathPlannerTestSimSimulationTest;
import org.firstinspires.ftc.teamcode.planners.tree.GardenSoloLegSelectorTest;
import org.firstinspires.ftc.teamcode.sim.solversscope.GardenSoloSimAutoTest;
import org.firstinspires.ftc.teamcode.sim.solversscope.PedroToFtcTest;
import org.firstinspires.ftc.teamcode.sim.solversscope.RlogWriterTest;
import org.firstinspires.ftc.teamcode.util.autotune.FlywheelPidDesignTest;
import org.firstinspires.ftc.teamcode.util.autotune.NominalVoltageTrackerTest;
import org.firstinspires.ftc.teamcode.util.autotune.ShooterCharacterizationTest;
import org.firstinspires.ftc.teamcode.util.autotune.SvaFitTest;
import org.firstinspires.ftc.teamcode.util.control.DoubleFlywheelFullVelocityControllerTest;
import org.firstinspires.ftc.teamcode.util.control.filters.ExtendedKalmanFilterConvergenceTest;
import org.firstinspires.ftc.teamcode.util.control.filters.ExtendedKalmanFilterTest;
import org.firstinspires.ftc.teamcode.util.game.AStarPathfinderTest;
import org.firstinspires.ftc.teamcode.util.game.FieldTransitTest;
import org.firstinspires.ftc.teamcode.util.game.AuditCorrectionsTest;
import org.firstinspires.ftc.teamcode.util.game.BiobuzzAprilTagsTest;
import org.firstinspires.ftc.teamcode.util.game.BallFollowControllerTest;
import org.firstinspires.ftc.teamcode.util.game.IntakeBallPathTest;
import org.firstinspires.ftc.teamcode.util.game.LeaveZoneTest;
import org.firstinspires.ftc.teamcode.util.hardware.actuator.SmartFlywheelParamsTest;
import org.firstinspires.ftc.teamcode.util.hardware.gamepad.DriveVectorTest;
import org.firstinspires.ftc.teamcode.util.localization.VisionLocalizationMathTest;
import org.firstinspires.ftc.teamcode.util.shotcalc.AutoAimerCalculatorTest;
import org.firstinspires.ftc.teamcode.util.shotcalc.ShotCalculatorTest;
import org.firstinspires.ftc.teamcode.util.shotcalc.SotmSolverTest;
import org.firstinspires.ftc.teamcode.testing.AndroidLogScopeTest;
import org.firstinspires.ftc.teamcode.opmodes.behaviortele.CommandTeleOpTest;
import org.firstinspires.ftc.teamcode.opmodes.ControlsTest;
import org.firstinspires.ftc.teamcode.pedro.procedures.DeployerTuningControlsTest;
import org.firstinspires.ftc.teamcode.planners.commands.DrivetrainCommandsTest;
import org.firstinspires.ftc.teamcode.fakeHw.FakeHardwareMapTest;
import org.firstinspires.ftc.teamcode.fakeHw.FakeMotorTest;
import org.firstinspires.ftc.teamcode.fakeHw.FakeSensorsTest;
import org.firstinspires.ftc.teamcode.fakeHw.FakeServosTest;
import org.firstinspires.ftc.teamcode.mechanisms.FlywheelSimulationTest;
import org.firstinspires.ftc.teamcode.pedro.FollowerReadinessTest;
import org.firstinspires.ftc.teamcode.testing.FtcSimulationRuleTest;
import org.firstinspires.ftc.teamcode.mechanisms.IntakeDeploymentTest;
import org.firstinspires.ftc.teamcode.opmodes.MainTeleOpTest;
import org.firstinspires.ftc.teamcode.mechanisms.LightsTest;
import org.firstinspires.ftc.teamcode.opmodes.auto.MatchOpModeSimulationTest;
import org.firstinspires.ftc.teamcode.testing.OpModeRunnerTest;
import org.firstinspires.ftc.teamcode.planners.ParkPosesTest;
import org.firstinspires.ftc.teamcode.planners.PathPlannerTest;
import org.firstinspires.ftc.teamcode.testing.PedroTimerScopeTest;
import org.firstinspires.ftc.teamcode.opmodes.PreflightCheckerTest;
import org.firstinspires.ftc.teamcode.util.shotcalc.ProjectileShotCalcTest;
import org.firstinspires.ftc.teamcode.mechanisms.RobotLeaveZoneTest;
import org.firstinspires.ftc.teamcode.testing.RobotTestRigTest;
import org.firstinspires.ftc.teamcode.mechanisms.ShootOnMoveSimulationTest;
import org.firstinspires.ftc.teamcode.planners.commands.ShooterCommandsTest;
import org.firstinspires.ftc.teamcode.testing.SimulatedMecanumLocalizerTest;
import org.firstinspires.ftc.teamcode.util.shotcalc.SotmVelocityFilterTest;
import org.firstinspires.ftc.teamcode.opmodes.behaviortele.StreamTeleOpTest;
import org.firstinspires.ftc.teamcode.planners.tree.TreeShooterCommandsTest;
import org.firstinspires.ftc.teamcode.mechanisms.VisionFreshnessTest;
import org.junit.runner.RunWith;
import org.junit.runners.Suite;

/**
 * Harness entry point for the unit tests.
 *
 * <p>Gradle also discovers member classes individually, so this suite's members
 * run twice in a full test-task invocation. This is intentional and unchanged;
 * select only this suite to run its members once.
 */
@RunWith(Suite.class)
@Suite.SuiteClasses({
        OpModeStorageSimTest.class,
        ConfigOpModeTest.class,
        RobotDashboardSimTest.class,
        RobotUpdateTest.class,
        DriveDiagnosticProgressTest.class,
        SimSotmAimMetricsTest.class,
        SimShooterStepMetricsTest.class,
        SimHoldJitterMetricsTest.class,
        SimIntakeTransferMetricsTest.class,
        TestRobotUtilMathGeomAndFeatureRegistrarTest.class,
        RobotParkingTest.class,
        SimFakesTest.class,
        VisionArducamTest.class,
        VisionLifecycleTest.class,
        ParkingCommandTest.class,
        DynamicCycleCommandTest.class,
        PartnerSpeedCutsTest.class,
        FlowerMotionTest.class,
        EKFPinpointTuningMathTest.class,
        UtilityPosesTest.class,
        NullPlannerTest.class,
        FromShootAnyPositionTest.class,
        FromStartGardenPoseTest.class,
        GardenTwoTipAutoTest.class,
        CustomPathAutoTest.class,
        SideSwitchShootTest.class,
        HiveBaseClearanceTest.class,
        TreeStateTest.class,
        FlywheelPidDesignTest.class,
        NominalVoltageTrackerTest.class,
        ShooterCharacterizationTest.class,
        SvaFitTest.class,
        DoubleFlywheelFullVelocityControllerTest.class,
        ExtendedKalmanFilterConvergenceTest.class,
        ExtendedKalmanFilterTest.class,
        AuditCorrectionsTest.class,
        BiobuzzAprilTagsTest.class,
        AStarPathfinderTest.class,
        FieldTransitTest.class,
        LeaveZoneTest.class,
        BallFollowControllerTest.class,
        IntakeBallPathTest.class,
        SmartFlywheelParamsTest.class,
        DriveVectorTest.class,
        VisionLocalizationMathTest.class,
        AutoAimerCalculatorTest.class,
        ShotCalculatorTest.class,
        SotmSolverTest.class,
        DriverTrimsTest.class,
        GardenSoloAutoSimulationTest.class,
        PathPlannerTestSimSimulationTest.class,
        GardenSoloAutoPartnerSimulationTest.class,
        GardenSoloLegSelectorTest.class,
        ParkAutoSimulationTest.class,
        ParkLeaveEndgameTest.class,
        GardenSoloSimAutoTest.class,
        PedroToFtcTest.class,
        RlogWriterTest.class,
        AndroidLogScopeTest.class,
        CommandTeleOpTest.class,
        ControlsTest.class,
        DeployerTuningControlsTest.class,
        DrivetrainCommandsTest.class,
        FakeHardwareMapTest.class,
        FakeMotorTest.class,
        FakeSensorsTest.class,
        FakeServosTest.class,
        FlywheelSimulationTest.class,
        FollowerReadinessTest.class,
        FtcSimulationRuleTest.class,
        IntakeDeploymentTest.class,
        MainTeleOpTest.class,
        LightsTest.class,
        MatchOpModeSimulationTest.class,
        OpModeRunnerTest.class,
        ParkPosesTest.class,
        PathPlannerTest.class,
        PedroTimerScopeTest.class,
        PreflightCheckerTest.class,
        ProjectileShotCalcTest.class,
        RobotLeaveZoneTest.class,
        RobotTestRigTest.class,
        ShootOnMoveSimulationTest.class,
        ShooterCommandsTest.class,
        SimulatedMecanumLocalizerTest.class,
        SotmVelocityFilterTest.class,
        StreamTeleOpTest.class,
        TreeShooterCommandsTest.class,
        VisionFreshnessTest.class
})
public class UnitTestAll {
}
