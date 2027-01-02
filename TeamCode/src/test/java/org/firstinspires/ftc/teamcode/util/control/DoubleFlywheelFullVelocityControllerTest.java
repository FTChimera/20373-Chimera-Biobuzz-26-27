package org.firstinspires.ftc.teamcode.util.control;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class DoubleFlywheelFullVelocityControllerTest {
    private static final double EPSILON = 1e-9;

    @Test
    public void usesMeasuredVoltageWhenValid() {
        DoubleFlywheelFullVelocityController controller =
                new DoubleFlywheelFullVelocityController(constants(true));
        controller.setVoltageSupplier(() -> 10.0);
        controller.setTarget(2.0);

        controller.update(2.0, 0.02);

        assertEquals(0.6, controller.getOutput(), EPSILON);
        assertEquals(0.1, controller.getAppliedVoltageScale(), EPSILON);
    }

    @Test
    public void discardsLowSagReadingToNominalRestoredBug() {
        // RESTORED BUG (2027-01-01, user's direction; table tuned with
        // it): 8.5 V is below the 9.0 V window floor (0.75 * 12), so it
        // is discarded and the divisor is nominal 12: kV*target = 6 V
        // -> 0.5, 29% less power exactly when the pack is weakest. The
        // 2026-12-29 clamp fix divided by 9.0 instead.
        DoubleFlywheelFullVelocityController controller =
                new DoubleFlywheelFullVelocityController(constants(true));
        controller.setVoltageSupplier(() -> 8.5);
        controller.setTarget(2.0);

        controller.update(2.0, 0.02);

        assertEquals(0.5, controller.getOutput(), EPSILON);
        assertEquals(1.0 / 12.0, controller.getAppliedVoltageScale(), EPSILON);
    }

    @Test
    public void discardsFreshPackReadingToNominalRestoredBug() {
        // RESTORED BUG (2027-01-01, user's direction; table tuned with
        // it): a fresh pack reads 14.5 V, above the 14.4 V ceiling
        // (1.20 * 12), so it is discarded and the divisor is nominal
        // 12 (0.5), 21% more voltage than the feedforward asked for.
        // The 2026-12-29 clamp fix divided by 14.4 instead.
        DoubleFlywheelFullVelocityController controller =
                new DoubleFlywheelFullVelocityController(constants(true));
        controller.setVoltageSupplier(() -> 14.5);
        controller.setTarget(2.0);

        controller.update(2.0, 0.02);

        assertEquals(0.5, controller.getOutput(), EPSILON);
        assertEquals(1.0 / 12.0, controller.getAppliedVoltageScale(), EPSILON);
    }

    @Test
    public void fallsBackToNominalVoltageWhenThereIsNoReading() {
        for (double noReading : new double[]{Double.NaN, Double.POSITIVE_INFINITY, 0.0, -1.0}) {
            DoubleFlywheelFullVelocityController controller =
                    new DoubleFlywheelFullVelocityController(constants(true));
            controller.setVoltageSupplier(() -> noReading);
            controller.setTarget(2.0);

            controller.update(2.0, 0.02);

            assertEquals("reading " + noReading, 0.5, controller.getOutput(), EPSILON);
            assertEquals("reading " + noReading, 1.0 / 12.0, controller.getAppliedVoltageScale(), EPSILON);
        }
    }

    @Test
    public void ignoresVoltageSupplierWhenCompensationDisabled() {
        DoubleFlywheelFullVelocityController controller =
                new DoubleFlywheelFullVelocityController(constants(false));
        controller.setVoltageSupplier(() -> 10.0);
        controller.setTarget(2.0);

        controller.update(2.0, 0.02);

        assertEquals(1.0, controller.getOutput(), EPSILON);
        assertEquals(1.0, controller.getAppliedVoltageScale(), EPSILON);
    }

// --- kA setpoint-step clamp (MAX_TARGET_ACCELERATION_TICKS_PER_SEC_SQ) ---
    // kA-only constants: output is exactly kA * clampedAccel (comp off).
    // kA=0.0001, so the 4000 clamp reads as 0.4 power; unclamped, a
    // 0 -> 1300 step at dt=0.02 (65000 ticks/sec^2) would read 6.5 and
    // saturate at 1.0.

    @Test
    public void kaTermClampsPositiveSetpointStep() {
        DoubleFlywheelFullVelocityController controller =
                new DoubleFlywheelFullVelocityController(kaOnlyConstants());
        controller.setTarget(0.0);
        controller.update(0.0, 0.02);
        controller.setTarget(1300.0);
        controller.update(0.0, 0.02);
        assertEquals(0.4, controller.getOutput(), EPSILON);
    }

    @Test
    public void kaTermClampsNegativeSetpointStep() {
        DoubleFlywheelFullVelocityController controller =
                new DoubleFlywheelFullVelocityController(kaOnlyConstants());
        controller.setTarget(1300.0);
        controller.update(1300.0, 0.02);
        controller.setTarget(0.0);
        // State 100 (outside the 0 tolerance) so the zero-target
        // deadband does not swallow the cycle.
        controller.update(100.0, 0.02);
        assertEquals(-0.4, controller.getOutput(), EPSILON);
    }

    @Test
    public void kaTermPassesRealRampThroughUnclamped() {
        // 40 ticks/sec per 20 ms loop = 2000 ticks/sec^2, the tuner's
        // fast ramp: half the clamp, must not be touched.
        DoubleFlywheelFullVelocityController controller =
                new DoubleFlywheelFullVelocityController(kaOnlyConstants());
        controller.setTarget(1000.0);
        controller.update(1000.0, 0.02);
        controller.setTarget(1040.0);
        controller.update(1000.0, 0.02);
        assertEquals(0.2, controller.getOutput(), EPSILON);
    }

    // --- Feedback voltage scaling (nominal/measured) ---
    // kP-only constants, kP=0.001, error=100: unscaled feedback is
    // 0.10 power. At a 10 V battery with 12 V nominal the loop must
    // command 12/10x the power so the voltage per unit error matches
    // tuning conditions: 0.12. (No pre-existing test pinned unscaled
    // feedback — the older tests above have kP=0 and only exercise
    // feedforward — so these are new expectations, not changed ones.)

    @Test
    public void feedbackScalesByNominalOverMeasuredWhenCompensating() {
        DoubleFlywheelFullVelocityController controller =
                new DoubleFlywheelFullVelocityController(kpOnlyConstants(true));
        controller.setVoltageSupplier(() -> 10.0);
        controller.setTarget(100.0);
        controller.update(0.0, 0.02);
        assertEquals(0.12, controller.getOutput(), EPSILON);
    }

    @Test
    public void feedbackUnscaledAtNominalVoltageAndOnFallback() {
        DoubleFlywheelFullVelocityController atNominal =
                new DoubleFlywheelFullVelocityController(kpOnlyConstants(true));
        atNominal.setVoltageSupplier(() -> 12.0);
        atNominal.setTarget(100.0);
        atNominal.update(0.0, 0.02);
        assertEquals(0.10, atNominal.getOutput(), EPSILON);

        // No reading -> divisor = nominal -> scale exactly 1.
        DoubleFlywheelFullVelocityController fallback =
                new DoubleFlywheelFullVelocityController(kpOnlyConstants(true));
        fallback.setVoltageSupplier(() -> Double.NaN);
        fallback.setTarget(100.0);
        fallback.update(0.0, 0.02);
        assertEquals(0.10, fallback.getOutput(), EPSILON);
    }

    @Test
    public void feedbackUnscaledOnOutOfWindowReadingRestoredBug() {
        // RESTORED BUG (2027-01-01): 8.5 V is out of window, divisor =
        // nominal, so feedback scale is 1.0 (the clamp fix gave 12/9).
        DoubleFlywheelFullVelocityController controller =
                new DoubleFlywheelFullVelocityController(kpOnlyConstants(true));
        controller.setVoltageSupplier(() -> 8.5);
        controller.setTarget(100.0);
        controller.update(0.0, 0.02);
        assertEquals(0.10, controller.getOutput(), EPSILON);
    }

    @Test
    public void feedbackUnscaledWhenCompensationDisabled() {
        DoubleFlywheelFullVelocityController controller =
                new DoubleFlywheelFullVelocityController(kpOnlyConstants(false));
        controller.setVoltageSupplier(() -> 10.0);
        controller.setTarget(100.0);
        controller.update(0.0, 0.02);
        assertEquals(0.10, controller.getOutput(), EPSILON);
    }

    // --- Deadband appliedVoltageScale honesty ---

    @Test
    public void deadbandRefreshesAppliedVoltageScale() {
        double[] battery = {12.0};
        DoubleFlywheelFullVelocityController controller =
                new DoubleFlywheelFullVelocityController(new DoubleFlywheelFullVelocityConstants(
                        0.0, 0.0, 0.0,
                        0.0, 3.0, 0.0,
                        30.0, 0.0,
                        true, 12.0));
        controller.setVoltageSupplier(() -> battery[0]);
        controller.setTarget(2.0);
        controller.update(2.0, 0.02);
        assertEquals(1.0 / 12.0, controller.getAppliedVoltageScale(), EPSILON);

        // Battery sags, wheel stops: the deadband cycle must report
        // the fresh 1/10 scale, not the stale 1/12.
        battery[0] = 10.0;
        controller.setTarget(0.0);
        controller.update(0.0, 0.02);
        assertEquals(0.0, controller.getOutput(), EPSILON);
        assertEquals(0.1, controller.getAppliedVoltageScale(), EPSILON);
    }

    private DoubleFlywheelFullVelocityConstants kaOnlyConstants() {
        return new DoubleFlywheelFullVelocityConstants(
                0.0, 0.0, 0.0,
                0.0, 0.0, 0.0001,
                0.0, 0.0,
                false, 12.0
        );
    }

    private DoubleFlywheelFullVelocityConstants kpOnlyConstants(boolean voltageCompensation) {
        return new DoubleFlywheelFullVelocityConstants(
                0.001, 0.0, 0.0,
                0.0, 0.0, 0.0,
                0.0, 0.0,
                voltageCompensation, 12.0
        );
    }

    private DoubleFlywheelFullVelocityConstants constants(boolean voltageCompensation) {
        return new DoubleFlywheelFullVelocityConstants(
                0.0, 0.0, 0.0,
                0.0, 3.0, 0.0,
                0.0, 0.0,
                voltageCompensation, 12.0
        );
    }
}
