package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.config.OpModeStorageSimTest;
import org.firstinspires.ftc.teamcode.mechanisms.DriverTrimsTest;
import org.firstinspires.ftc.teamcode.mechanisms.RobotUpdateTest;
import org.firstinspires.ftc.teamcode.mechanisms.RobotDashboardSimTest;
import org.firstinspires.ftc.teamcode.mechanisms.RobotParkingTest;
import org.firstinspires.ftc.teamcode.mechanisms.SimFakesTest;
import org.firstinspires.ftc.teamcode.mechanisms.VisionArducamTest;
import org.firstinspires.ftc.teamcode.pedro.procedures.EKFPinpointTuningMathTest;
import org.firstinspires.ftc.teamcode.planners.UtilityPosesTest;
import org.firstinspires.ftc.teamcode.planners.modules.FromShootAnyPositionTest;
import org.firstinspires.ftc.teamcode.planners.modules.NullPlannerTest;
import org.firstinspires.ftc.teamcode.planners.modules.SideSwitchShootTest;
import org.firstinspires.ftc.teamcode.planners.tree.TreeStateTest;
import org.firstinspires.ftc.teamcode.robotDev.sim.DriveDiagnosticProgressTest;
import org.firstinspires.ftc.teamcode.robotDev.sim.SimHoldJitterMetricsTest;
import org.firstinspires.ftc.teamcode.robotDev.sim.SimIntakeTransferMetricsTest;
import org.firstinspires.ftc.teamcode.robotDev.sim.SimShooterStepMetricsTest;
import org.firstinspires.ftc.teamcode.robotDev.sim.SimSotmAimMetricsTest;
import org.firstinspires.ftc.teamcode.opmodes.auto.GardenSoloAutoSimulationTest;
import org.firstinspires.ftc.teamcode.sim.solversscope.GardenSoloSimAutoTest;
import org.firstinspires.ftc.teamcode.sim.solversscope.PedroToFtcTest;
import org.firstinspires.ftc.teamcode.sim.solversscope.RlogWriterTest;
import org.firstinspires.ftc.teamcode.util.autotune.SvaFitTest;
import org.firstinspires.ftc.teamcode.util.control.DoubleFlywheelFullVelocityControllerTest;
import org.firstinspires.ftc.teamcode.util.control.filters.ExtendedKalmanFilterConvergenceTest;
import org.firstinspires.ftc.teamcode.util.control.filters.ExtendedKalmanFilterTest;
import org.firstinspires.ftc.teamcode.util.game.AStarPathfinderTest;
import org.firstinspires.ftc.teamcode.util.game.AuditCorrectionsTest;
import org.firstinspires.ftc.teamcode.util.game.BiobuzzAprilTagsTest;
import org.firstinspires.ftc.teamcode.util.game.LeaveZoneTest;
import org.firstinspires.ftc.teamcode.util.hardware.actuator.SmartFlywheelParamsTest;
import org.firstinspires.ftc.teamcode.util.hardware.gamepad.DriveVectorTest;
import org.firstinspires.ftc.teamcode.util.localization.VisionLocalizationMathTest;
import org.firstinspires.ftc.teamcode.util.shotcalc.AutoAimerCalculatorTest;
import org.firstinspires.ftc.teamcode.util.shotcalc.ShotCalculatorTest;
import org.junit.runner.RunWith;
import org.junit.runners.Suite;

/**
 * Harness entry point for the unit tests.
 *
 * <p>Note the double count under Gradle: Gradle also discovers every test
 * class individually, so this suite's members run twice — 624 total test
 * executions vs 400 unique tests as of 2026-12-09. Intentional, left as
 * is (Shlok's call); behavior is unchanged either way.
 */
@RunWith(Suite.class)
@Suite.SuiteClasses({
        OpModeStorageSimTest.class,
        RobotDashboardSimTest.class,
        RobotUpdateTest.class,
        DriveDiagnosticProgressTest.class,
        SimSotmAimMetricsTest.class,
        SimShooterStepMetricsTest.class,
        SimHoldJitterMetricsTest.class,
        SimIntakeTransferMetricsTest.class,
        RobotParkingTest.class,
        SimFakesTest.class,
        VisionArducamTest.class,
        EKFPinpointTuningMathTest.class,
        UtilityPosesTest.class,
        NullPlannerTest.class,
        FromShootAnyPositionTest.class,
        SideSwitchShootTest.class,
        TreeStateTest.class,
        SvaFitTest.class,
        DoubleFlywheelFullVelocityControllerTest.class,
        ExtendedKalmanFilterConvergenceTest.class,
        ExtendedKalmanFilterTest.class,
        AuditCorrectionsTest.class,
        BiobuzzAprilTagsTest.class,
        AStarPathfinderTest.class,
        LeaveZoneTest.class,
        SmartFlywheelParamsTest.class,
        DriveVectorTest.class,
        VisionLocalizationMathTest.class,
        AutoAimerCalculatorTest.class,
        ShotCalculatorTest.class,
        DriverTrimsTest.class,
        GardenSoloAutoSimulationTest.class,
        GardenSoloSimAutoTest.class,
        PedroToFtcTest.class,
        RlogWriterTest.class
})
public class UnitTestAll {
}
