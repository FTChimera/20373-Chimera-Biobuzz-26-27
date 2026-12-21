package org.firstinspires.ftc.teamcode.util.autotune;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class FlywheelPidDesignTest {
    @Test
    public void polePlacementMatchesCharacteristicPolynomial() {
        double kV = 0.005, kA = 0.0015, nominal = 12.0, wn = 12.0, zeta = 1.0;
        FlywheelPidDesign.Design d = FlywheelPidDesign.design(kV, kA, nominal, wn, zeta, 0.25, 0.0);
        assertTrue(d.reason, d.valid);
        // kA s^2 + (kV + kP*nominal) s + kI*nominal == kA (s^2 + 2 zeta wn s + wn^2)
        assertEquals(2 * zeta * wn, (kV + d.kP * nominal) / kA, 1e-9);
        assertEquals(wn * wn, d.kI * nominal / kA, 1e-9);
        assertEquals(kA / kV, d.plantTauSeconds, 1e-12);
        assertEquals(0.0, d.kD, 0.0);
        assertEquals(0.25, d.kI * d.integralLimitTicks, 1e-9);
    }

    @Test
    public void simulatedClosedLoopSettlesWithoutOvershoot() {
        double kS = 0.3, kV = 0.005, kA = 0.0015, nominal = 12.0;
        FlywheelPidDesign.Design d = FlywheelPidDesign.designDefault(kV, kA, nominal);
        double target = 850, v = 0, integral = 0, dt = 0.001, peak = 0;
        for (int i = 0; i < 3000; i++) {
            double e = target - v;
            double integralBefore = integral;
            integral += e * dt;
            integral = Math.max(-d.integralLimitTicks, Math.min(d.integralLimitTicks, integral));
            double volts = kS + kV * target + nominal * (d.kP * e + d.kI * integral);
            if (volts > nominal || volts < -nominal) {
                // Match production anti-windup: integral frozen on saturation
                // (DoubleFlywheelFullVelocityController discards the cycle's
                // accumulation). Without this the sim winds up during the
                // saturated spin-up and overshoots ~7%, which the real
                // controller does not do.
                integral = integralBefore;
                volts = kS + kV * target + nominal * (d.kP * e + d.kI * integral);
            }
            volts = Math.max(-nominal, Math.min(nominal, volts));
            v += dt * (volts - kS - kV * v) / kA;
            peak = Math.max(peak, v);
        }
        assertEquals(target, v, 2.0);
        assertTrue("peak " + peak, peak < target * 1.05);
    }

    @Test
    public void invalidInputsRejected() {
        assertFalse(FlywheelPidDesign.design(0, 0.001, 12, 12, 1, 0.25, 0).valid);
        assertFalse(FlywheelPidDesign.design(0.005, Double.NaN, 12, 12, 1, 0.25, 0).valid);
        assertFalse(FlywheelPidDesign.design(0.005, 0.001, 12, -1, 1, 0.25, 0).valid);
    }

    @Test
    public void slowDesignWarnsAndClampsKp() {
        // tau = 0.3 s, open-loop pole 3.3 rad/s; wn=1 asks slower than plant
        FlywheelPidDesign.Design d = FlywheelPidDesign.design(0.005, 0.0015, 12, 1.0, 1.0, 0.25, 0);
        assertTrue(d.valid);
        assertEquals(0.0, d.kP, 0.0);
        assertFalse(d.warnings.isEmpty());
    }
}
