package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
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
import com.rmsftc.utils.AllianceColor;
import org.firstinspires.ftc.teamcode.mechanisms.Lights;
import org.firstinspires.ftc.teamcode.mechanisms.Vision;
import static org.firstinspires.ftc.teamcode.planners.Constants.Intake.Deployer.DEPLOYED_POSITION;
import static org.firstinspires.ftc.teamcode.planners.Constants.Intake.Deployer.STOWED_POSITION;
import static org.firstinspires.ftc.teamcode.planners.Constants.Intake.Deployer.TRANSLATION_FACTOR;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.planners.Constants.Hardware;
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
 *   <li>the stored alliance color, USE SOTM flag, match mode, park
 *       position, and robot state (match phase + whether an auto has
 *       initialized);</li>
 *   <li>live vision: ArduCam AprilTag count/ids (streaming demanded here,
 *       unlike teleop) and Limelight pipeline active/desired/attempts;</li>
 *   <li>operator-triggered, no drivetrain motion: gamepad1 A/B deploy/stow
 *       the ramp, X Prism rainbow, Y team color;</li>
 *   <li>when this build was compiled and how long ago that was, so a stale
 *       deploy is obvious (stamped by the generateBuildInfo Gradle task).</li>
 * </ul>
 *
 * <p>Device names come from {@code Constants.Hardware} in Common.kt, the
 * single source of truth the competition code also resolves them through.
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
        // Drive motors.
        devices.add(new Requirement(Hardware.FRONT_LEFT_NAME, DcMotorEx.class));
        devices.add(new Requirement(Hardware.BACK_LEFT_NAME, DcMotorEx.class));
        devices.add(new Requirement(Hardware.FRONT_RIGHT_NAME, DcMotorEx.class));
        devices.add(new Requirement(Hardware.BACK_RIGHT_NAME, DcMotorEx.class));
        // Pinpoint localizer.
        devices.add(new Requirement(Hardware.PINPOINT_NAME, GoBildaPinpointDriver.class));
        // Hub IMU (pedro/Constants.java createIMU; currently no production
        // caller, but it is part of the expected configuration).
        devices.add(new Requirement(Hardware.IMU_NAME, IMU.class));
        // Intake + deployer.
        devices.add(new Requirement(Hardware.INTAKE_NAME, DcMotorEx.class));
        devices.add(new Requirement(Hardware.DEPLOYER_NAME, Servo.class));
        // Transfer.
        devices.add(new Requirement(Hardware.TRANSFER_NAME, DcMotorEx.class));
        // Shooter.
        devices.add(new Requirement(Hardware.MAIN_SHOOTER_NAME, DcMotorEx.class));
        devices.add(new Requirement(Hardware.COUNTER_SHOOTER_NAME, DcMotorEx.class));
        // Vision: Limelight detector + ArduCam webcam.
        devices.add(new Requirement(Hardware.LIMELIGHT_NAME, Limelight3A.class));
        devices.add(new Requirement(Hardware.ARDUCAM_NAME, WebcamName.class));
        // Lights.
        devices.add(new Requirement(Hardware.PRISM_NAME, GoBildaPrismDriver.class));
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

    static String pipelineLine(int active, int desired, int attempts, String state) {
        return "Limelight pipeline: active=" + active + " desired=" + desired
                + " attempts=" + attempts + " " + state
                + (active == desired ? " OK" : " -- CHECK");
    }

    static String tagLine(String arducamState, int tagCount, Object visibleIds,
                          boolean anyAllianceTag) {
        return "ArduCam: " + arducamState + " tags=" + tagCount
                + " ids=" + visibleIds + " allianceTag=" + anyAllianceTag
                + (tagCount > 0 ? " OK" : " (point at hive tags)");
    }

    static double deployerServoPosition(boolean deployed) {
        return (deployed ? DEPLOYED_POSITION
                : STOWED_POSITION)
                + TRANSLATION_FACTOR;
    }

    static String deployerLine(Boolean deployed, double reported) {
        return "Deployer: " + (deployed == null ? "not tested (A deploy / B stow)"
                : deployed ? "DEPLOYED" : "STOWED")
                + String.format(Locale.US, " servo=%.4f", reported);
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
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);

        // tryGet once: the active configuration cannot change while this
        // OpMode is selected, so re-checking every loop would say the same.
        List<Requirement> required = requiredDevices();
        List<Requirement> missing = missingDevices(hardwareMap, required);

        // Live subsystem checks, each guarded: missing/broken hardware is
        // reported, never crashes the checklist. No Robot, no drivetrain.
        Vision vision = null;
        String visionError = null;
        try {
            AllianceColor alliance = OpModeStorage.allianceColor.get();
            if (alliance == null || alliance.isUnknown()) alliance = AllianceColor.BLUE;
            vision = new Vision(hardwareMap, alliance);
            vision.setArducamStreamingNeeded(true);
            vision.start();
        } catch (RuntimeException e) {
            visionError = e.getClass().getSimpleName() + ": " + e.getMessage();
            vision = null;
        }
        Lights lights = null;
        String lightsError = null;
        try {
            lights = new Lights(hardwareMap, OpModeStorage.allianceColor.get());
        } catch (RuntimeException e) {
            lightsError = e.getClass().getSimpleName() + ": " + e.getMessage();
        }
        Servo deployer = hardwareMap.tryGet(Servo.class, Hardware.DEPLOYER_NAME);
        Boolean deployerDeployed = null;
        boolean prevA = false, prevB = false, prevX = false, prevY = false;
        String prismState = lights == null ? "unavailable" : "team color (X rainbow)";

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

            telemetry.addLine("Alliance: " + safeRead(OpModeStorage.allianceColor::get));
            telemetry.addLine("USE SOTM: " + safeRead(OpModeStorage.useSotm::get));
            telemetry.addLine("Match mode: " + safeRead(OpModeStorage.matchMode::get));
            telemetry.addLine("Park position: " + safeRead(OpModeStorage.parkPosition::get));
            telemetry.addLine("Robot state: " + safeRead(OpModeStorage.matchState::get)
                    + " (auto initialized: "
                    + safeRead(OpModeStorage.initialized::get) + ")");
            // Read-only static check: an OPEN portal here leaked from a
            // previous OpMode and would hang the next auto/teleop start.
            telemetry.addLine(Vision.portalGuardStatus());
            telemetry.addLine("");
            if (vision == null) {
                telemetry.addLine("Vision: UNAVAILABLE " + visionError);
            } else {
                try {
                    vision.update();
                    telemetry.addLine(tagLine(vision.getArducamStreamingState(),
                            vision.detections().size(), vision.visibleTagIds(),
                            vision.anyAllianceFiducial()));
                    telemetry.addLine(pipelineLine(vision.getActivePipelineIndex(),
                            vision.getDesiredPipelineIndex(),
                            vision.getPipelineSwitchAttempts(),
                            vision.getPipelineSwitchState()));
                } catch (RuntimeException e) {
                    telemetry.addLine("Vision: ERROR " + e.getClass().getSimpleName()
                            + ": " + e.getMessage());
                }
            }
            // Operator-triggered only: servo / lights, robot never moves.
            if (gamepad1.a && !prevA && deployer != null) {
                deployerDeployed = true;
                deployer.setPosition(deployerServoPosition(true));
            }
            if (gamepad1.b && !prevB && deployer != null) {
                deployerDeployed = false;
                deployer.setPosition(deployerServoPosition(false));
            }
            if (gamepad1.x && !prevX && lights != null) {
                lights.rainbowParty();
                prismState = "RAINBOW";
            }
            if (gamepad1.y && !prevY && lights != null) {
                lights.displayTeamColor();
                prismState = "team color";
            }
            prevA = gamepad1.a; prevB = gamepad1.b;
            prevX = gamepad1.x; prevY = gamepad1.y;
            telemetry.addLine(deployer == null ? "Deployer: MISSING servo"
                    : deployerLine(deployerDeployed, deployer.getPosition()));
            telemetry.addLine("Prism: " + (lights == null
                    ? "UNAVAILABLE " + lightsError : prismState));
            telemetry.addLine("Controls: A deploy  B stow  X rainbow  Y team color");
            telemetry.addLine(buildLine(BuildInfo.BUILD_TIME,
                    BuildInfo.BUILD_EPOCH_MILLIS, System.currentTimeMillis()));

            telemetry.update();
            sleep(20);
        }
        if (vision != null) {
            try { vision.stop(); } catch (RuntimeException ignored) { }
        }
        if (deployer != null && Boolean.TRUE.equals(deployerDeployed)) {
            deployer.setPosition(deployerServoPosition(false));
        }
    }
}
