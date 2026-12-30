package org.firstinspires.ftc.teamcode.util.hardware.actuator;

import androidx.annotation.NonNull;

import com.pedropathing.revhub.drivetrains.CachedMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.util.Direction;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.util.control.Controller;
import org.firstinspires.ftc.teamcode.util.control.DoubleCompositeController;
import org.firstinspires.ftc.teamcode.util.control.DoubleFlywheelFullVelocityController;

import java.util.function.DoubleSupplier;
import java.util.function.DoubleUnaryOperator;

public class SmartFlywheel {
    public CachedMotor motor;
    public double targetTicksPerSecond, targetPower;
    public boolean runningToVelocity;
    public Controller<Double, Double, Double> velocityController;
    public Params params;

    public SmartFlywheel(@NonNull DcMotorEx dcMotorEx, @NonNull Controller<Double, Double, Double> velocityController, @NonNull Params params) {
        this(dcMotorEx, velocityController, params, (Iterable<VoltageSensor>) null);
    }

    public SmartFlywheel(@NonNull DcMotorEx dcMotorEx,
                         @NonNull Controller<Double, Double, Double> velocityController,
                         @NonNull Params params,
                         Iterable<VoltageSensor> voltageSensors) {
        this(dcMotorEx, velocityController, params,
                (DoubleSupplier) () -> selectCompensationVoltage(voltageSensors));
    }

    /**
     * As above, with the battery voltage source given directly (NaN when
     * there is no reading). Shooter uses this to share one hub voltage
     * sweep per loop between both flywheels instead of each wheel reading
     * every hub sensor itself.
     */
    public SmartFlywheel(@NonNull DcMotorEx dcMotorEx,
                         @NonNull Controller<Double, Double, Double> velocityController,
                         @NonNull Params params,
                         @NonNull DoubleSupplier batteryVoltage) {
        motor = new CachedMotor(dcMotorEx, Constants.Shooter.SmartFlywheel.MOTOR_CACHE_INTERVAL_S);
        this.velocityController = velocityController;
        this.params = params;
        setUpMotor();
        attachVoltageCompensationIfSupported(batteryVoltage);
    }

    private void setUpMotor() {
        motor.raw().setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
    }

    public void setPower(double power) {
        if (!Double.isFinite(power) || Math.abs(power) > 1.0) {
            throw new IllegalArgumentException("Flywheel power must be finite and in [-1, 1].");
        }
        targetPower = power;
        runningToVelocity = false;
    }

    public void setVelocity(double velocity) {
        if (!Double.isFinite(velocity) || velocity < 0.0) {
            throw new IllegalArgumentException("Flywheel velocity must be finite and nonnegative ticks per second.");
        }
        targetTicksPerSecond = velocity;
        runningToVelocity = true;
        velocityController.setTarget(targetTicksPerSecond);
    }

    public void setRPM(double rpm) {
        if (!Double.isFinite(rpm) || rpm < 0.0) {
            throw new IllegalArgumentException("Flywheel RPM must be finite and nonnegative.");
        }
        targetTicksPerSecond = params.convertToTPS(rpm);
        runningToVelocity = true;
        velocityController.setTarget(targetTicksPerSecond);
    }

    public void stopImmediately() {
        targetPower = 0.0;
        targetTicksPerSecond = 0.0;
        runningToVelocity = false;
        try {
            velocityController.reset();
        } finally {
            motor.setPower(0);
        }
    }

    /** Power most recently commanded to the motor, after the
     * breakaway floor. Telemetry: distinguishes "controller asked
     * small" from "floor applied full and the wheel still stalled". */
    public double lastAppliedPower = 0.0;

    public void update() {
        if (runningToVelocity) {
            double velocity = motor.raw().getVelocity();
            velocityController.update(velocity);
            lastAppliedPower = breakawayFlooredPower(
                    velocityController.getOutput(), velocity, targetTicksPerSecond);
            motor.setPower(lastAppliedPower);
        } else {
            lastAppliedPower = targetPower;
            motor.setPower(targetPower);
        }
    }

    /**
     * Breakaway floor (2026-12-28, shooter powered but not spinning
     * up in auto, under static friction): while the wheel is below
     * BREAKAWAY_UNTIL_FRACTION of a nonzero target, power is at
     * least BREAKAWAY_MIN_POWER, so a small controller output
     * (near-controller feedforward at a small target, implausibly
     * low main kS fit) cannot stall the wheel at rest. The
     * bang-bang far controller already commands full power at
     * normal shot targets, so this only bites when the composite
     * selected the near controller or the target is small. Above
     * the fraction, and at target 0, output passes through
     * unchanged. Pure.
     */
    static double breakawayFlooredPower(double output, double velocity,
                                        double targetTicksPerSecond) {
        // NaN output must not reach CachedMotor: it silently ignores
        // NaN/Infinity power, leaving whatever small power was last
        // written applied forever. A NaN velocity reading likewise
        // cannot prove the wheel is spinning, so it floors too.
        boolean belowSpinUp = !Double.isFinite(velocity)
                || velocity < Constants.Shooter.SmartFlywheel.BREAKAWAY_UNTIL_FRACTION
                        * targetTicksPerSecond;
        if (targetTicksPerSecond > 0.0 && belowSpinUp
                && !(output >= Constants.Shooter.SmartFlywheel.BREAKAWAY_MIN_POWER)) {
            return Constants.Shooter.SmartFlywheel.BREAKAWAY_MIN_POWER;
        }
        return Double.isFinite(output) ? output : 0.0;
    }

    public Direction getDirection() {
        return motor.raw().getDirection() == com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.FORWARD
                ? Direction.FORWARD : Direction.REVERSE;
    }

    public double getTicksPerSecond() {return motor.raw().getVelocity();}
    public double getRPM() {return params.convertToRPM(getTicksPerSecond());}

    private void attachVoltageCompensationIfSupported(DoubleSupplier batteryVoltage) {
        DoubleFlywheelFullVelocityController flywheelController = flywheelVelocityController();
        if (flywheelController == null) {
            return;
        }
        flywheelController.setVoltageSupplier(batteryVoltage);
    }

    /**
     * The flywheel velocity controller, unwrapping a composite: Shooter wraps
     * it in a DoubleCompositeController (near = flywheel controller, far =
     * bang-bang), and without the unwrap the voltage supplier is never
     * attached and sag compensation silently stays inert at scale 1.0.
     */
    private DoubleFlywheelFullVelocityController flywheelVelocityController() {
        if (velocityController instanceof DoubleFlywheelFullVelocityController) {
            return (DoubleFlywheelFullVelocityController) velocityController;
        }
        if (velocityController instanceof DoubleCompositeController) {
            Controller<Double, Double, Double> near =
                    ((DoubleCompositeController) velocityController).getConstants().getNearController();
            if (near instanceof DoubleFlywheelFullVelocityController) {
                return (DoubleFlywheelFullVelocityController) near;
            }
        }
        return null;
    }

    /**
     * Lowest finite, positive reading across the hub voltage sensors
     * (same pack, so the lowest is the most conservative), or NaN when
     * there is none. Not filtered by the compensation window: the
     * controller clamps the reading into its window, so a real 14.5 V
     * fresh-pack or 8.5 V sag reading still compensates (as 14.4 V /
     * 9.0 V at 12 V nominal) instead of being discarded. Non-finite
     * (ftcsim reports Infinity) and zero/negative readings mean "no
     * data" and are skipped.
     */
    public static double selectCompensationVoltage(Iterable<VoltageSensor> voltageSensors) {
        if (voltageSensors == null) {
            return Double.NaN;
        }
        double minVoltage = Double.NaN;
        for (VoltageSensor sensor : voltageSensors) {
            if (sensor == null) {
                continue;
            }
            double voltage = sensor.getVoltage();
            if (!Double.isFinite(voltage) || voltage <= 0.0) {
                continue;
            }
            if (Double.isNaN(minVoltage) || voltage < minVoltage) {
                minVoltage = voltage;
            }
        }
        return minVoltage;
    }

    public static class Params {
        public double encoderCpm, gearRatio;
        public Params(double encoderCpm, double gearRatio) {
            if (!Double.isFinite(encoderCpm) || encoderCpm <= 0.0
                    || !Double.isFinite(gearRatio) || gearRatio <= 0.0) {
                throw new IllegalArgumentException("Encoder counts-per-motor-rotation and gear ratio must be finite and > 0.");
            }
            this.encoderCpm = encoderCpm;
            this.gearRatio = gearRatio;
        }
        public double convertToRPM(double ticksPerSec) {return convertTPStoRPM().applyAsDouble(ticksPerSec);}
        public double convertToTPS(double rotationsPerMinute) {return convertRPMtoTPS().applyAsDouble(rotationsPerMinute);}
        public DoubleUnaryOperator convertTPStoRPM() {return tps -> tps * 60/ (encoderCpm*gearRatio);}
        public DoubleUnaryOperator convertRPMtoTPS() {return rpm -> rpm*encoderCpm*gearRatio/60;}
    }
}
