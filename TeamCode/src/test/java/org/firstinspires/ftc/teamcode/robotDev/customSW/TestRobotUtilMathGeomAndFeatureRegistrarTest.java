package org.firstinspires.ftc.teamcode.robotDev.customSW;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.fakeHw.FakeHardwareMap;
import org.firstinspires.ftc.teamcode.fakeHw.FakeVoltageSensor;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.junit.Test;

public class TestRobotUtilMathGeomAndFeatureRegistrarTest {
    @Test public void batteryReadingRefreshesAfterTheCacheWindow() {
        FakeHardwareMap hardware = new FakeHardwareMap();
        FakeVoltageSensor battery = hardware.register("battery", new FakeVoltageSensor(12.0));
        TestRobotUtilMathGeomAndFeatureRegistrar opMode = new TestRobotUtilMathGeomAndFeatureRegistrar();
        opMode.voltageSensors = hardware.voltageSensor;
        opMode.lastBatteryTime = System.currentTimeMillis() - 10L * Constants.Robot.Battery.CACHE_MS;
        assertEquals(12.0, opMode.getBatteryVoltage(), 0.0);

        battery.setVoltage(10.0);
        opMode.lastBatteryTime -= 10L * Constants.Robot.Battery.CACHE_MS;

        // The cache age was computed as lastBatteryTime - now (always <= 0),
        // so after the first read the telemetry froze at 12 V forever.
        assertEquals(10.0, opMode.getBatteryVoltage(), 0.0);
    }
}
