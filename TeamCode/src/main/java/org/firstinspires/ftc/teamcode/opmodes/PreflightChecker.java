package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.mechanisms.Vision;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.BuildInfo;
import org.firstinspires.ftc.teamcode.util.hardware.lights.gobilda.GoBildaPrismDriver;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.Supplier;

/**
 * Pre-match checklist OpMode: everything software-checkable in one screen,
 * without constructing the Robot (which would crash on the very missing
 * hardware this is meant to diagnose).
 *
 * <p>Shows, live from init (no need to press start):
 * <ul>
 *   <li><b>4 PRELOADS</b> reminder at the top;</li>
 *   <li>battery voltage and whether it is low (below {@link #LOW_BATTERY_VOLTS});</li>
 *   <li>a {@code hardwareMap.tryGet} check of every device the competition
 *       code resolves, webcams included — either all found, or the missing
 *       ones listed by type and config name;</li>
 *   <li>the stored alliance color, USE SOTM flag, match mode, and robot
 *       state (match phase + whether an auto has initialized);</li>
 *   <li>when this build was compiled and how long ago that was, so a stale
 *       deploy is obvious (stamped by the generateBuildInfo Gradle task).</li>
 * </ul>
 *
 * <p>Device names mirror where the competition code resolves them; if a name
 * changes there, change it here too (the source of each name is noted in
 * {@link #requiredDevices()}).
 */
@TeleOp(name = "Preflight Checker", group = Constants.COMPETITION_GROUP)
public class PreflightChecker extends LinearOpMode {

    /** Resting voltage below which the battery counts as low: swap it. */
    static final double LOW_BATTERY_VOLTS = 13.8;

    /** One device the competition code expects in the active configuration. */
    static final class Requirement {
        final String name;
        final Class<? extends HardwareDevice> type;

        Requirement(String name, Class<? extends HardwareDevice> type) {
            this.name = name;
            this.type = type;
        }

        String describe() {
            return type.getSimpleName() + " \"" + name + "\"";
        }
    }

    /**
     * Every device resolved by the competition code paths (Robot and the
     * mechanisms it builds, plus the Pedro follower/localizer). robotDev-only
     * names (ledStrip, servoLeft/servoRight, mainMotor) are deliberately not
     * here: nothing in a match needs them.
     */
    static List<Requirement> requiredDevices() {
        List<Requirement> devices = new ArrayList<>();
        // Drive motors (pedro/Constants.java FRONT_LEFT_MOTOR etc.).
        devices.add(new Requirement(Constants.FRONT_LEFT_MOTOR.getA(), DcMotorEx.class));
        devices.add(new Requirement(Constants.BACK_LEFT_MOTOR.getA(), DcMotorEx.class));
        devices.add(new Requirement(Constants.FRONT_RIGHT_MOTOR.getA(), DcMotorEx.class));
        devices.add(new Requirement(Constants.BACK_RIGHT_MOTOR.getA(), DcMotorEx.class));
        // Pinpoint localizer (name set in pedro/Constants.java PINPOINT_CONFIG).
        devices.add(new Requirement("pinpoint", GoBildaPinpointDriver.class));
        // Hub IMU (pedro/Constants.java createIMU; currently no production
        // caller, but it is part of the expected configuration).
        devices.add(new Requirement("imu", IMU.class));
        // Intake + deployer (mechanisms/Intake.java).
        devices.add(new Requirement("intake", DcMotorEx.class));
        devices.add(new Requirement("deployer", Servo.class));
        // Transfer (mechanisms/Transfer.java).
        devices.add(new Requirement("transfer", DcMotorEx.class));
        // Shooter (mechanisms/Shooter.java).
        devices.add(new Requirement("mainShooter", DcMotorEx.class));
        devices.add(new Requirement("counterShooter", DcMotorEx.class));
        // Vision (mechanisms/Vision.java): Limelight detector + ArduCam webcam.
        devices.add(new Requirement(Vision.LIMELIGHT_NAME, Limelight3A.class));
        devices.add(new Requirement(Vision.ARDUCAM_NAME, WebcamName.class));
        // Lights (mechanisms/Lights.java).
        devices.add(new Requirement("prism", GoBildaPrismDriver.class));
        return devices;
    }

    /** The requirements {@code tryGet} cannot find, in list order. */
    static List<Requirement> missingDevices(HardwareMap hardwareMap,
                                            List<Requirement> required) {
        List<Requirement> missing = new ArrayList<>();
        for (Requirement requirement : required) {
            if (hardwareMap.tryGet(requirement.type, requirement.name) == null) {
                missing.add(requirement);
            }
        }
        return missing;
    }

    static boolean isLowBattery(double volts) {
        return !(volts >= LOW_BATTERY_VOLTS);
    }

    /** Age of the build: minutes under an hour, hours+minutes under two
     * days, whole days beyond that. Negative (clock skew) reads as 0m. */
    static String formatAge(long ageMillis) {
        long minutes = Math.max(0L, ageMillis) / 60_000L;
        if (minutes < 60) {
            return minutes + "m";
        }
        long hours = minutes / 60;
        if (hours < 48) {
            return hours + "h " + (minutes % 60) + "m";
        }
        return (hours / 24) + "d";
    }

    /** The "Built:" telemetry line; epoch 0 is the checked-in placeholder,
     * meaning this code was not compiled by a Gradle build. */
    static String buildLine(String buildTime, long buildEpochMillis, long nowMillis) {
        if (buildEpochMillis <= 0) {
            return "Built: unknown (placeholder, not a Gradle build)";
        }
        return "Built: " + buildTime + " ("
                + formatAge(nowMillis - buildEpochMillis) + " ago)";
    }

    /** Lowest positive voltage-sensor reading, or NaN if there is none. */
    private double batteryVolts() {
        double result = Double.NaN;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double voltage = sensor.getVoltage();
            if (voltage > 0 && (Double.isNaN(result) || voltage < result)) {
                result = voltage;
            }
        }
        return result;
    }

    /** Stored-state read that reports instead of crashing the checklist. */
    private static String safeRead(Supplier<Object> read) {
        try {
            Object value = read.get();
            return value == null ? "null" : value.toString();
        } catch (RuntimeException e) {
            return "ERROR (" + e.getClass().getSimpleName() + ": " + e.getMessage() + ")";
        }
    }

    @Override
    public void runOpMode() {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);

        // tryGet once: the active configuration cannot change while this
        // OpMode is selected, so re-checking every loop would say the same.
        List<Requirement> required = requiredDevices();
        List<Requirement> missing = missingDevices(hardwareMap, required);

        // Display from init onwards; start is not required. Voltage and
        // stored state refresh live so a battery swap shows immediately.
        while (!isStopRequested()) {
            telemetry.addLine("<b>4 PRELOADS</b>");
            telemetry.addLine("");

            double volts = batteryVolts();
            if (Double.isNaN(volts)) {
                telemetry.addLine("Battery: NO VOLTAGE SENSOR READING");
            } else if (isLowBattery(volts)) {
                telemetry.addLine(String.format(Locale.US,
                        "Battery: %.2f V -- LOW (below %.1f V), swap it",
                        volts, LOW_BATTERY_VOLTS));
            } else {
                telemetry.addLine(String.format(Locale.US,
                        "Battery: %.2f V (OK)", volts));
            }
            telemetry.addLine("");

            if (missing.isEmpty()) {
                telemetry.addLine("Hardware: all " + required.size()
                        + " devices found in config");
            } else {
                telemetry.addLine("Hardware: MISSING " + missing.size()
                        + " of " + required.size() + " devices:");
                for (Requirement requirement : missing) {
                    telemetry.addLine("  - " + requirement.describe());
                }
            }
            telemetry.addLine("");

            telemetry.addLine("Alliance: " + safeRead(() -> OpModeStorage.allianceColor.get()));
            telemetry.addLine("USE SOTM: " + safeRead(() -> OpModeStorage.useSotm.get()));
            telemetry.addLine("Match mode: " + safeRead(() -> OpModeStorage.matchMode.get()));
            telemetry.addLine("Robot state: " + safeRead(() -> OpModeStorage.matchState.get())
                    + " (auto initialized: "
                    + safeRead(() -> OpModeStorage.initialized.get()) + ")");
            telemetry.addLine(buildLine(BuildInfo.BUILD_TIME,
                    BuildInfo.BUILD_EPOCH_MILLIS, System.currentTimeMillis()));

            telemetry.update();
            sleep(100);
        }
    }
}
