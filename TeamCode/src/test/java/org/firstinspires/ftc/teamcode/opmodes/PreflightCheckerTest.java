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

/** Preflight Checker: low-battery threshold, the tryGet device sweep, and
 * the build-time line. */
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

    @Test
    public void pipelineTagDeployerLines() {
        assertTrue(PreflightChecker.pipelineLine(0, 0, 1, "ok").endsWith("OK"));
        assertTrue(PreflightChecker.pipelineLine(-1, 0, 3, "stuck").contains("CHECK"));
        assertTrue(PreflightChecker.tagLine("streaming", 2, "[30, 31]", true)
                .contains("tags=2"));
        assertTrue(PreflightChecker.tagLine("warming", 0, "[]", false)
                .contains("point at hive"));
        assertEquals(0.0616, PreflightChecker.deployerServoPosition(true), 0.001);
        assertEquals(0.5082, PreflightChecker.deployerServoPosition(false), 0.001);
        assertTrue(PreflightChecker.deployerLine(null, 0.5).contains("not tested"));
        assertTrue(PreflightChecker.deployerLine(true, 0.0616).contains("DEPLOYED"));
    }

    @Test
    public void formatAgeScalesMinutesHoursDays() {
        long minute = 60_000L;
        long hour = 60 * minute;
        assertEquals("0m", PreflightChecker.formatAge(0));
        assertEquals("0m", PreflightChecker.formatAge(-5 * minute));
        assertEquals("12m", PreflightChecker.formatAge(12 * minute));
        assertEquals("59m", PreflightChecker.formatAge(59 * minute));
        assertEquals("1h 0m", PreflightChecker.formatAge(hour));
        assertEquals("2h 14m", PreflightChecker.formatAge(2 * hour + 14 * minute));
        assertEquals("47h 59m", PreflightChecker.formatAge(47 * hour + 59 * minute));
        assertEquals("2d", PreflightChecker.formatAge(48 * hour));
        assertEquals("9d", PreflightChecker.formatAge(9 * 24 * hour + 3 * hour));
    }

    @Test
    public void buildLineShowsTimeAndAgeOrPlaceholder() {
        long built = 1_700_000_000_000L;
        assertEquals("Built: Dec 9, 5:31 PM PST (2h 14m ago)",
                PreflightChecker.buildLine("Dec 9, 5:31 PM PST", built,
                        built + (2 * 60 + 14) * 60_000L));
        assertEquals("Built: unknown (placeholder, not a Gradle build)",
                PreflightChecker.buildLine("unknown", 0L, built));
    }
}
