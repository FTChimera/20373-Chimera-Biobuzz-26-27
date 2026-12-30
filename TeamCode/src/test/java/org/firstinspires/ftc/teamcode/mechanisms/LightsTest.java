package org.firstinspires.ftc.teamcode.mechanisms;

import static org.mockito.ArgumentMatchers.any;
import static org.mockito.Mockito.clearInvocations;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.verifyNoInteractions;

import com.rmsftc.utils.AllianceColor;

import org.firstinspires.ftc.teamcode.fakeHw.FakeHardwareMap;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.util.hardware.lights.gobilda.GoBildaPrismDriver;
import org.junit.Test;

/** Real Lights against a mock Prism: per-loop update must not put I2C traffic on the loop. */
public class LightsTest {

    @Test
    public void steadyStateUpdatesSendNothingToThePrism() {
        GoBildaPrismDriver prism = mock(GoBildaPrismDriver.class);
        FakeHardwareMap hardware = new FakeHardwareMap();
        hardware.register(Constants.Hardware.PRISM_NAME, prism);
        Lights lights = new Lights(hardware, AllianceColor.BLUE);

        // Status change, then a driver event: each sends its animation once.
        lights.displayGreen();
        lights.onIntakeOn();
        verify(prism).insertAndUpdateAnimation(any(), any());
        clearInvocations(prism);

        // Event still running (600 ms); loops in between are Prism-silent.
        for (int i = 0; i < 50; i++) lights.update();
        verifyNoInteractions(prism);
    }
}
