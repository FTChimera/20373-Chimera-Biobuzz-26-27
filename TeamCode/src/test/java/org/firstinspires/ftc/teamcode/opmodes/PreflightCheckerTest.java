package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.fakeHw.FakeDcMotorEx;
import org.firstinspires.ftc.teamcode.fakeHw.FakeHardwareMap;
import org.junit.Test;

import java.util.HashSet;
import java.util.List;
import java.util.Set;

/** Preflight Checker: low-battery threshold and the tryGet device sweep. */
public class PreflightCheckerTest {

    @Test
    public void lowBatteryIsBelowThirteenPointEight() {
        assertTrue(PreflightChecker.isLowBattery(13.79));
        assertFalse(PreflightChecker.isLowBattery(13.8));
        assertFalse(PreflightChecker.isLowBattery(14.2));
        assertTrue(PreflightChecker.isLowBattery(Double.NaN));
    }

    @Test
    public void requiredDevicesCoverWebcamsAndHaveUniqueNames() {
        List<PreflightChecker.Requirement> required = PreflightChecker.requiredDevices();
        Set<String> names = new HashSet<>();
        for (PreflightChecker.Requirement requirement : required) {
            assertTrue("duplicate device name: " + requirement.name,
                    names.add(requirement.name));
        }
        assertTrue(names.contains("Arducam"));
        assertTrue(names.contains("limelight"));
        assertTrue(names.contains("pinpoint"));
        assertEquals(14, required.size());
    }

    @Test
    public void missingDevicesListsOnlyWhatTryGetCannotFind() {
        FakeHardwareMap hardwareMap = new FakeHardwareMap();
        List<PreflightChecker.Requirement> required = PreflightChecker.requiredDevices();
        assertEquals(required.size(),
                PreflightChecker.missingDevices(hardwareMap, required).size());

        hardwareMap.register("intake", new FakeDcMotorEx());
        List<PreflightChecker.Requirement> missing =
                PreflightChecker.missingDevices(hardwareMap, required);
        assertEquals(required.size() - 1, missing.size());
        for (PreflightChecker.Requirement requirement : missing) {
            assertFalse(requirement.name.equals("intake"));
        }
    }
}
