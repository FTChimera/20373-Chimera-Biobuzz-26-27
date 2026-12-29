package org.firstinspires.ftc.teamcode.mechanisms;

import android.util.Size;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import android.app.Activity;

import com.rmsftc.utils.Clock;
import com.rmsftc.utils.AllianceColor;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraIntrinsics;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.util.game.BallDetection;
import org.firstinspires.ftc.teamcode.util.game.BiobuzzAprilTags;
import org.firstinspires.ftc.teamcode.util.game.Field;
import org.firstinspires.ftc.teamcode.util.hardware.sensors.Arducam;
import org.firstinspires.ftc.teamcode.util.localization.VisionLocalizationMath;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.opencv.core.Point;

import org.firstinspires.ftc.teamcode.planners.Constants;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Objects;

import kotlin.Unit;

/**
 * Two-camera vision.
 *
 * <p>AprilTags come from the ArduCam (VisionPortal + AprilTagProcessor): the inferred hive
 * state, whether any alliance tag is seen, and the tx (bearing) lineup estimates. The
 * Limelight runs the neural-detector pipeline (pipeline 0) and reports ball/pollen
 * detections only.
 *
 * <p>There is deliberately no localization here: no relocalization, no field-pose estimate,
 * no reliability/ambiguity. The robot's pose comes only from the Pinpoint localizer
 * (see Robot), and the hive state the shooter aims at comes from the robot's pose
 * (updateHiveStateFromClosestHivePose) unless applyInferredHiveState() overwrites it
 * from the ArduCam's tag clusters.
 */
@Config
public class Vision {
    /**
     * Limelight neural-detector pipeline. The detector model is uploaded
     * to pipeline 0 (2026-12-28), the Limelight's boot-default slot, so
     * active should already read 0 before any switch POST lands. The
     * switch is still issued (and retried, capped) in case something
     * moved the active pipeline.
     */
    public static int DETECTOR_PIPELINE_INDEX = 0;

    /**
     * Minimum spacing between Limelight pipeline-switch retries while the
     * active pipeline is not the detector pipeline. pipelineSwitch() is a
     * blocking HTTP POST, so it must never run every loop; 750 ms is fast
     * enough to recover from a Limelight that was still booting at start()
     * and slow enough to stay off the loop's critical path.
     */
    public static double PIPELINE_SWITCH_RETRY_MS = 750;

    /**
     * Cap on pipeline-switch POSTs per mismatch episode (start attempt
     * included). The POST is blocking and runs on the loop thread before
     * the follower writes drive powers, so a Limelight stuck on the wrong
     * pipeline (observed 2026-12-23, when the detector was pipeline 1:
     * active stuck at 0, manual web switch needed)
     * otherwise stalls TeleOp every {@link #PIPELINE_SWITCH_RETRY_MS} for
     * the whole match — the robot keeps driving the previous stick vector
     * through each stall. After the cap, no more POSTs this episode:
     * telemetry shows "stuck ... capped", and a manual web-UI switch
     * still works (and the user-switch toggle stops re-enabling itself,
     * since nothing is POSTing). The counter resets when the active
     * pipeline matches, so a later drop gets a fresh budget. 10 attempts
     * at 750 ms covers ~7.5 s of Limelight boot. &lt;= 0 means unlimited
     * (old behavior; dashboard escape hatch for vision test OpModes).
     */
    public static int PIPELINE_SWITCH_MAX_ATTEMPTS = 10;

    public static double MAX_RESULT_STALENESS_MS = 300;

    /**
     * How long before hive lineup the ArduCam should be resumed, seconds.
     * The portal only streams on demand (see
     * {@link #setArducamStreamingNeeded(boolean)}): lineup legs request it
     * on their final approach leg so the camera is already producing fresh
     * frames when the lineup wait starts, instead of the wait absorbing
     * the resume latency. The debug string reports "warming" until the
     * first post-resume frame lands, so the real latency is visible live.
     */
    public static double ARDUCAM_WARMUP_SEC = 1.0;

    public static boolean AUTO_UPDATE_FIELD_HIVE_STATE = true;
    public static double MIN_HIVE_TAG_AREA = 0.0;
    public static double HIVE_CLUSTER_AREA_MARGIN = 0.05;

    // ArduCam lens intrinsics. Calibrated with 3DF Zephyr at 2362x1574
    // (fx 6483.28, fy 6473.28, cx 723.549, cy 822.405) and scaled linearly
    // to the running 640x480 mode:
    //   fx = 6483.28 * 640/2362 = 1756.69, fy = 6473.28 * 480/1574 = 1974.06
    //   cx = 723.549 * 640/2362 = 196.05,  cy = 822.405 * 480/1574 = 250.80
    // WARNING: this assumes the 640x480 mode is a full-frame scale of the
    // calibrated readout. 2362x1574 (aspect 1.50) and 640x480 (aspect 1.33)
    // differ, so if 640x480 is a CROP rather than a scale, the scaled cx/cy
    // are wrong and every tx will be biased. Recalibrate at 640x480 to
    // settle it; these scaled values are the interim. These are read at
    // construction (ArduCam build) and at every tx call, so a Dashboard
    // tweak to cx moves the reported bearing live.
    public static double ARDUCAM_FX = 1756.69;
    public static double ARDUCAM_FY = 1974.06;
    public static double ARDUCAM_CX = 196.05;
    public static double ARDUCAM_CY = 250.80;
    public static int ARDUCAM_IMAGE_WIDTH = 640;
    public static int ARDUCAM_IMAGE_HEIGHT = 480;

    /** BIOBUZZ hive tag size, inches (matches the SDK game library). */
    public static double ARDUCAM_TAG_SIZE_IN = 3.25;
    /**
     * AprilTag decimation. The SDK default is 3.0, which at 640x480 only
     * finds a 3.25 in tag from roughly 6-7 ft; 2 trades frame rate for
     * detection range during lineup/approach.
     */
    public static float ARDUCAM_DECIMATION = 2.0f;

    /** Limelight neural-detector class names (pipeline 0). */
    public static String POLLEN_CLASS = "yellow_pollen";
    public static String RED_NECTAR_CLASS = "red_nectar";
    public static String BLUE_NECTAR_CLASS = "blue_nectar";

    public Limelight3A limelight3A;
    public Arducam arducam;
    public final BiobuzzAprilTags tags;
    public final AllianceColor allianceColor;

    // ---- Portal guard -------------------------------------------------
    // One VisionPortal per process, and it must be closed before the next
    // OpMode builds its own: an open portal holds the camera, and the next
    // portal hangs on start ("Robot stuck in stop()"). stop() closes it on
    // the normal path, but ArchitecturalOpMode has no try/finally, so any
    // exception in onInit/build/onLoop skips stop() entirely. The guard
    // covers that path two ways: the SDK's OpModeManagerNotifier calls
    // onOpModePostStop itself even when the OpMode threw, and a new Vision
    // closes a still-open predecessor before building its own portal.
    // The static reference is what gives both paths a portal to close.
    private static Arducam openArducam;
    private static Vision openArducamOwner;
    /** Leaked portals recovered this app session, for Preflight. */
    private static int recoveredLeaks;
    private static boolean guardRegistered;

    // Held in a static final field on purpose: the SDK keeps listeners in
    // a WeakReferenceSet, so an unreferenced listener would be GC'd and
    // the guard would silently stop firing.
    private static final OpModeManagerNotifier.Notifications PORTAL_GUARD =
            new OpModeManagerNotifier.Notifications() {
                @Override
                public void onOpModePreInit(OpMode opMode) {}

                @Override
                public void onOpModePreStart(OpMode opMode) {}

                @Override
                public void onOpModePostStop(OpMode opMode) {
                    closeOpenArducam();
                }
            };

    /** Closes the statically tracked portal, if any. The reference is
     * nulled before close() so a throw cannot leave it open-but-retryable
     * or double-closed. Safe to call when nothing is open. */
    private static synchronized void closeOpenArducam() {
        Arducam toClose = openArducam;
        openArducam = null;
        Vision owner = openArducamOwner;
        openArducamOwner = null;
        if (owner != null) {
            owner.frameFreshness.invalidate();
            owner.latestDetections = Collections.emptyList();
            owner.inferredHiveState = null;
            owner.arducamStreamingNeeded = false;
            owner.arducamStreaming = false;
            owner.arducamFrameSinceResume = false;
            owner.arducamPreResumeFrameSacrificed = false;
            owner.arducamClosed = true;
        }
        if (toClose != null) {
            toClose.close();
        }
    }

    /** Registers the post-stop guard once on the robot. Registration failures
     * are logged; constructor recovery still covers a missed post-stop callback. */
    private static synchronized void registerPortalGuard() {
        if (org.firstinspires.ftc.teamcode.util.SimEnvironment.isSimulation()) return;
        if (guardRegistered) {
            return;
        }
        try {
            Activity activity = AppUtil.getInstance().getActivity();
            if (activity == null) {
                return;
            }
            OpModeManagerImpl.getOpModeManagerOfActivity(activity)
                    .registerListener(PORTAL_GUARD);
            guardRegistered = true;
        } catch (RuntimeException failure) {
            RobotLog.ee("ArduCam", failure,
                    "Unable to register post-stop portal guard; constructor recovery remains active");
        }
    }

    /** Portal state for PreflightChecker, which must not construct Vision
     * (or a portal) to ask. Read-only. */
    public static synchronized String portalGuardStatus() {
        if (openArducam != null) {
            return "ArduCam portal: OPEN from a previous OpMode (leaked)"
                    + leakSuffix();
        }
        return "ArduCam portal: closed" + leakSuffix();
    }

    private static String leakSuffix() {
        return recoveredLeaks == 0
                ? ""
                : " (" + recoveredLeaks + " leaked portal"
                        + (recoveredLeaks == 1 ? "" : "s")
                        + " recovered this session)";
    }

    private double lastTxAvgIndicator;
    /** True once stop() has closed the ArduCam portal. A closed portal
     * cannot be reopened; the next OpMode builds a fresh Vision. */
    private volatile boolean arducamClosed;
    private LLResult latestResult;
    // Limelight pipeline-switch bookkeeping. The switch is recoverable
    // state, not a startup gate: a failed POST (Limelight still booting,
    // not yet connected) is retried from update() until the reported
    // active pipeline matches the desired one.
    private int pipelineSwitchAttempts;
    /** POSTs since the active pipeline last matched; the cap counts these. */
    private int pipelineSwitchAttemptsSinceMatch;
    private Boolean lastPipelineSwitchPostOk;
    private long lastPipelineSwitchAttemptNanos = Long.MIN_VALUE;
    private List<AprilTagDetection> latestDetections = Collections.emptyList();
    private final FrameFreshness frameFreshness = new FrameFreshness();
    private Field.HiveState inferredHiveState;
    // ArduCam demand gating: AprilTag processing is the expensive part of
    // vision and tags are only read during hive lineup, so the portal
    // streams only while a consumer demands it. Default off (including
    // init and all of teleop); lineup legs demand it on their final
    // approach (warm-up) and release it when lineup ends.
    private boolean visionStarted;
    private boolean arducamStreamingNeeded;
    private boolean arducamStreaming;
    private long arducamResumeNanos;
    private boolean arducamFrameSinceResume;
    // The one implausible-stamp tag frame sacrificed after each resume
    // (see isPreResumeFrame). Recorded so the NEXT tag frame counts;
    // without this, every tag frame is "the first" and tag-seen never
    // fires while tags stay in view.
    private boolean arducamPreResumeFrameSacrificed;

    public Vision(HardwareMap hardwareMap, AllianceColor allianceColor) {
        this(allianceColor, hardwareMap);
    }

    /**
     * No-hardware path, for {@link StubVision} in the simulator: ftcsim has no
     * Limelight3A device and no ArduCam webcam, so there is nothing to look
     * up. Leaves {@code limelight3A} and {@code arducam} null; StubVision
     * overrides every method that would touch them.
     */
    protected Vision(AllianceColor allianceColor) {
        this(allianceColor, null);
    }

    private Vision(AllianceColor allianceColor, HardwareMap hardwareMap) {
        if (allianceColor == null || allianceColor.isUnknown()) {
            throw new IllegalArgumentException("Vision requires alliance color RED or BLUE.");
        }
        this.allianceColor = allianceColor;
        tags = new BiobuzzAprilTags(allianceColor);
        if (hardwareMap == null) {
            limelight3A = null;
            arducam = null;
            return;
        }
        try {
            limelight3A = hardwareMap.get(Limelight3A.class, Constants.Hardware.LIMELIGHT_NAME);
        } catch (RuntimeException runtimeException) {
            throw new IllegalStateException(
                    "Vision requires Limelight3A named '" + Constants.Hardware.LIMELIGHT_NAME + "' in Robot Configuration.",
                    runtimeException
            );
        }
        // Self-recovery: a predecessor portal still open here means the
        // previous OpMode never reached stop() (exception leak). Close it
        // before building ours, or our portal hangs on the held camera.
        synchronized (Vision.class) {
            if (openArducam != null) {
                recoveredLeaks++;
                closeOpenArducam();
            }
            arducam = buildArducam(hardwareMap);
            openArducam = arducam;
            openArducamOwner = this;
            // Demand gating: the portal streams from build, but tags are
            // only read during hive lineup, so stop it immediately. No
            // AprilTag processing during init; lineup demand resumes it
            // (setArducamStreamingNeeded). Build-then-stop is the safe
            // order: the portal has opened the camera before we pause it.
            arducam.stopStreaming();
        }
        registerPortalGuard();
    }

    /**
     * Tag library registering the 16 hive tags (IDs 30-45) as individual
     * tags. This MUST override the SDK default: AprilTagProcessor.Builder
     * defaults to the BIOBUZZ game library, which registers the hive tags
     * as four clusters, and the processor emits cluster members ONLY as
     * AprilTagClusterDetection — never as AprilTagSingleDetection. Vision
     * reads singles (center pixel, corners, per-tag id), so with the
     * default library every hive tag was silently discarded: TagCount 0
     * facing the hive, tag-seen never true, auto lineup always timing
     * out. Registered as singles with their real size, the tags come back
     * with center/corners and, given the lens intrinsics, ftcPose.
     */
    public static AprilTagLibrary hiveTagLibrary() {
        AprilTagLibrary.Builder builder = new AprilTagLibrary.Builder();
        addClusterAsSingles(builder, "RED_OPPOSITE", Constants.Field.AprilTags.RED_OPPOSITE);
        addClusterAsSingles(builder, "RED_AUDIENCE", Constants.Field.AprilTags.RED_AUDIENCE);
        addClusterAsSingles(builder, "BLUE_AUDIENCE", Constants.Field.AprilTags.BLUE_AUDIENCE);
        addClusterAsSingles(builder, "BLUE_OPPOSITE", Constants.Field.AprilTags.BLUE_OPPOSITE);
        return builder.build();
    }

    private static void addClusterAsSingles(AprilTagLibrary.Builder builder, String name, int[] ids) {
        for (int id : ids) {
            builder.addTag(id, name + "_" + id, ARDUCAM_TAG_SIZE_IN, DistanceUnit.INCH);
        }
    }

    /**
     * Shared AprilTagProcessor configuration for production Vision and
     * ArducamTest — one place, so the test OpMode can never drift from
     * what the robot actually runs (that drift is how the cluster-library
     * bug stayed invisible).
     */
    public static void configureArducamProcessor(AprilTagProcessor.Builder builder) {
        builder.setOutputUnits(DistanceUnit.INCH, AngleUnit.RADIANS);
        builder.setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11);
        builder.setTagLibrary(hiveTagLibrary());
    }

    /** Post-construction processor setup shared by Vision and ArducamTest. */
    public static Arducam finishArducamSetup(Arducam arducam) {
        // Decimation lives on the processor instance, not the Builder.
        boolean configured = false;
        try {
            arducam.getAprilTagProcessor().setDecimation(ARDUCAM_DECIMATION);
            configured = true;
            return arducam;
        } finally {
            if (!configured) arducam.close();
        }
    }

    /** Builds the ArduCam exactly as ArducamTest does (same intrinsics, processor config, camera, resolution). */
    private static Arducam buildArducam(HardwareMap hardwareMap) {
        CameraIntrinsics intrinsics = new CameraIntrinsics(
                (float) ARDUCAM_FX, (float) ARDUCAM_FY,
                (float) ARDUCAM_CX, (float) ARDUCAM_CY, new float[8]);
        try {
            return finishArducamSetup(new Arducam(intrinsics,
                    c -> {
                        configureArducamProcessor(c);
                        return Unit.INSTANCE;
                    },
                    c -> {
                        c.setCamera(hardwareMap.get(WebcamName.class, Constants.Hardware.ARDUCAM_NAME));
                        c.setStreamFormat(VisionPortal.StreamFormat.MJPEG);
                        c.setCameraResolution(new Size(ARDUCAM_IMAGE_WIDTH, ARDUCAM_IMAGE_HEIGHT));
                        return Unit.INSTANCE;
                    }));
        } catch (RuntimeException runtimeException) {
            throw new IllegalStateException(
                    "Vision requires Arducam webcam named '" + Constants.Hardware.ARDUCAM_NAME + "' in Robot Configuration.",
                    runtimeException
            );
        }
    }

    // USUAL

    public void start() {
        if (arducamClosed) {
            throw new IllegalStateException("A closed Vision instance cannot restart its ArduCam portal");
        }
        // Order per Limelight's FTC docs: setPollRateHz before start()
        // (FTC programming guide init example; the SDK also ignores
        // setPollRateHz once running), and pipelineSwitch before start()
        // (3A quick-start example). 100 Hz is both the docs example and
        // the SDK default poll interval, so this changes no rate.
        // A failed switch POST must not take the ArduCam (tags, lineup)
        // down with it: the old code threw here, caught it, and stop()ed
        // everything, so one POST during Limelight boot left the robot
        // with no vision at all and no retry. Record the attempt and let
        // update() retry until the active pipeline matches.
        limelight3A.setPollRateHz(100);
        attemptPipelineSwitch(Clock.SYSTEM.nowNanos());
        limelight3A.start();
        visionStarted = true;
        // Demand gating: start() alone does not stream the ArduCam. Only
        // resume if a consumer already demanded it (e.g. VisionTest);
        // lineup legs demand it later, on their final approach.
        if (arducamStreamingNeeded && !arducamStreaming) {
            resumeArducam();
        }
    }

    /**
     * ArduCam streaming demand. AprilTag processing runs only while this
     * is true: hive lineup (and the vision test OpModes) demand it, init
     * and teleop never do, so the CPU cost is paid only for the seconds
     * lineup actually reads tags. Lineup legs set it on their final
     * approach leg, {@link #ARDUCAM_WARMUP_SEC} or more before the lineup
     * wait, and clear it when lineup ends — every exit path, so demand
     * never leaks across shot cycles.
     *
     * <p>Idempotent and safe in any state: before start() it only records
     * demand (start() resumes), after stop()/close it is a no-op. On
     * resume, detections/freshness/inferred state from before the stop
     * are invalidated, and update() discards any buffered pre-resume
     * frame, so tag-seen can never fire on a stale frame. On release the
     * same invalidation runs, so anyAllianceFiducial* read false while
     * stopped.
     */
    public void setArducamStreamingNeeded(boolean needed) {
        if (arducamClosed || arducam == null) {
            arducamStreamingNeeded = false;
            return;
        }
        arducamStreamingNeeded = needed;
        if (needed && visionStarted && !arducamStreaming) {
            resumeArducam();
        } else if (!needed && arducamStreaming) {
            arducamStreaming = false;
            arducamFrameSinceResume = false;
            arducamPreResumeFrameSacrificed = false;
            invalidateArducamFrames();
            arducam.stopStreaming();
        }
    }

    private void resumeArducam() {
        invalidateArducamFrames();
        arducamFrameSinceResume = false;
        arducamPreResumeFrameSacrificed = false;
        arducamResumeNanos = Clock.SYSTEM.nowNanos();
        arducamStreaming = true;
        arducam.resumeStreaming();
    }

    private void invalidateArducamFrames() {
        latestDetections = Collections.emptyList();
        frameFreshness.invalidate();
        inferredHiveState = null;
    }

    /** True while the ArduCam portal is resumed (demand on, post-start). */
    public boolean isArducamStreaming() {
        return arducamStreaming && !arducamClosed;
    }

    /**
     * Streaming state for telemetry: "closed", "stopped" (no demand),
     * "warming" (resumed, no post-resume frame yet), or "streaming"
     * (frames landing). Warming duration is the real resume latency.
     */
    public String getArducamStreamingState() {
        if (arducamClosed || arducam == null) return "closed";
        if (!arducamStreaming) return "stopped";
        return arducamFrameSinceResume ? "streaming" : "warming";
    }

    /** One pipeline-switch POST, recorded for telemetry. Never throws. */
    private void attemptPipelineSwitch(long nowNanos) {
        pipelineSwitchAttempts++;
        pipelineSwitchAttemptsSinceMatch++;
        lastPipelineSwitchAttemptNanos = nowNanos;
        try {
            lastPipelineSwitchPostOk =
                    limelight3A.pipelineSwitch(getDesiredPipelineIndex());
        } catch (RuntimeException failure) {
            lastPipelineSwitchPostOk = false;
        }
    }

    /**
     * Retries the detector-pipeline switch at most every
     * {@link #PIPELINE_SWITCH_RETRY_MS} while the Limelight's reported
     * active pipeline is not the desired one (including no result yet).
     * Stops as soon as active matches desired. Package-private with an
     * explicit clock for tests.
     */
    void ensureDetectorPipeline(long nowNanos) {
        if (limelight3A == null) {
            return;
        }
        if (getActivePipelineIndex() == getDesiredPipelineIndex()) {
            pipelineSwitchAttemptsSinceMatch = 0;
            return;
        }
        if (PIPELINE_SWITCH_MAX_ATTEMPTS > 0
                && pipelineSwitchAttemptsSinceMatch >= PIPELINE_SWITCH_MAX_ATTEMPTS) {
            // Capped: a blocking POST every retry interval for the whole
            // match is loop lag (see PIPELINE_SWITCH_MAX_ATTEMPTS).
            return;
        }
        long retryNanos = (long) (PIPELINE_SWITCH_RETRY_MS * 1_000_000);
        if (lastPipelineSwitchAttemptNanos != Long.MIN_VALUE
                && nowNanos - lastPipelineSwitchAttemptNanos < retryNanos) {
            return;
        }
        attemptPipelineSwitch(nowNanos);
    }

    /**
     * End-of-OpMode teardown. Closes the ArduCam portal so the next
     * OpMode's portal gets the camera cleanly — leaving it open (the old
     * stopStreaming-only stop) made the next OpMode hang on start.
     * Idempotent: a double stopEverything must not double-close.
     */
    public void stop() {
        arducamStreamingNeeded = false;
        arducamStreaming = false;
        arducamFrameSinceResume = false;
        arducamPreResumeFrameSacrificed = false;
        try {
            limelight3A.stop();
        } finally {
            // Portal close runs even if the Limelight stop throws, and
            // goes through the static reference so the guard and this
            // stop() can never double-close the same portal.
            synchronized (Vision.class) {
                if (!arducamClosed) {
                    arducamClosed = true;
                    if (openArducam == arducam) {
                        closeOpenArducam();
                    } else {
                        arducam.close();
                    }
                }
            }
        }
    }

    /** Latest Limelight result (detector pipeline). Null until the first poll. */
    public LLResult getLatestResult() {
        return latestResult;
    }

    public void update() {
        if (arducamClosed) {
            return;
        }
        latestResult = limelight3A.getLatestResult();
        ensureDetectorPipeline(Clock.SYSTEM.nowNanos());
        if (!arducamStreaming) {
            // Demand gating: no AprilTag polling at all while stopped
            // (init, teleop, auto outside lineup). Detections were
            // invalidated on release, so tag-seen reads false here.
            return;
        }
        // Fresh means a frame was actually processed, not that update()
        // ran: getFreshDetections() returns the new list once per
        // processed frame and null otherwise. The old poll-time stamp
        // reported Fresh=true forever even with a dead portal (the
        // processor's detections list is never null). Between frames the
        // latest list stands, so detections()/anyAllianceFiducialLatest
        // keep reading the most recent processed frame.
        ArrayList<AprilTagDetection> fresh = arducam.getFreshDetections();
        if (fresh != null && isPreResumeFrame(fresh)) {
            // Buffered frame from before the resume (captured while the
            // portal was stopped or in a previous lineup): discarding it
            // is what keeps the plain latest-result tag rule honest
            // under demand gating. The next processed frame replaces it.
            // An implausible-stamp discard is the one sacrificed frame:
            // record it, or every later tag frame is discarded as
            // another "first" frame and tag-seen never fires.
            if (hasImplausibleCaptureStamp(fresh)) {
                arducamPreResumeFrameSacrificed = true;
            }
            fresh = null;
        }
        if (fresh != null) {
            arducamFrameSinceResume = true;
            latestDetections = Collections.unmodifiableList(new ArrayList<>(fresh));
            // Fresh delivery is not fresh capture: a queued frame may predate
            // arrival, so a plausible capture stamp wins. An implausible one
            // (wrong clock domain) and an empty frame (no detection carries a
            // capture stamp) both fall back to this delivery stamp — see
            // FrameFreshness for the bounds and the debug fields that show
            // which stamp was used.
            long deliveryNanos = Clock.SYSTEM.nowNanos();
            if (fresh.isEmpty()) {
                frameFreshness.observeDeliveredFrame(deliveryNanos);
            } else {
                frameFreshness.observeFrame(
                        fresh.get(0).frameAcquisitionNanoTime, deliveryNanos);
            }
        }
        inferredHiveState = inferFieldHiveStateFromTags(inferredHiveState);
    }

    /**
     * True for a tag-bearing frame that cannot be proven post-resume:
     * captured at/before the resume (plausible stamp), or carrying an
     * implausible stamp while no post-resume frame has landed yet (a
     * buffered frame in a wrong clock domain is indistinguishable from a
     * genuine first frame, so the first one is sacrificed; the next
     * processed frame, one frame period later, counts). Empty frames
     * carry no tag risk and are never pre-resume.
     */
    private boolean isPreResumeFrame(ArrayList<AprilTagDetection> fresh) {
        if (fresh.isEmpty()) return false;
        if (!hasImplausibleCaptureStamp(fresh)) {
            return fresh.get(0).frameAcquisitionNanoTime - arducamResumeNanos <= 0;
        }
        return !arducamFrameSinceResume && !arducamPreResumeFrameSacrificed;
    }

    /** True when the frame's capture stamp cannot be in the nanoTime domain. */
    private boolean hasImplausibleCaptureStamp(ArrayList<AprilTagDetection> fresh) {
        long captureAgeNanos = Clock.SYSTEM.nowNanos()
                - fresh.get(0).frameAcquisitionNanoTime;
        return captureAgeNanos < -FrameFreshness.MAX_PLAUSIBLE_CAPTURE_FUTURE_NANOS
                || captureAgeNanos > FrameFreshness.MAX_PLAUSIBLE_CAPTURE_AGE_NANOS;
    }

    /** Test seam: pretend streaming resumed at {@code resumeNanos}, so a
     * frame captured after that instant counts as post-resume. */
    void setArducamResumeNanosForTest(long resumeNanos) {
        arducamResumeNanos = resumeNanos;
        // Backdating the resume simulates continuous streaming since then,
        // which includes post-resume frames having already landed.
        arducamFrameSinceResume = true;
        arducamPreResumeFrameSacrificed = true;
    }

    /** Test seam: pretend the ArduCam just observed these detections at {@code observedNanos}. */
    void injectDetections(List<AprilTagDetection> detections, long observedNanos) {
        // The seam asserts a frame was observed, which on the robot only
        // happens while streaming on demand.
        arducamStreaming = true;
        arducamFrameSinceResume = true;
        arducamPreResumeFrameSacrificed = true;
        latestDetections = detections == null
                ? Collections.emptyList()
                : Collections.unmodifiableList(new ArrayList<>(detections));
        frameFreshness.observe(observedNanos);
        inferredHiveState = inferFieldHiveStateFromTags(inferredHiveState);
    }

    public Field.HiveState getInferredHiveState() {
        return inferredHiveState;
    }

    /** Single-tag detections from the latest ArduCam poll (cluster detections carry no tag id and are skipped). */
    public List<AprilTagSingleDetection> detections() {
        if (arducamClosed || !arducamStreaming) return Collections.emptyList();
        List<AprilTagSingleDetection> singles = new ArrayList<>();
        for (AprilTagDetection detection : latestDetections) {
            if (detection instanceof AprilTagSingleDetection) {
                singles.add((AprilTagSingleDetection) detection);
            }
        }
        return Collections.unmodifiableList(singles);
    }

    public boolean anyFiducial() {
        return !detections().isEmpty();
    }

    /**
     * True when a frame observed within {@link #MAX_RESULT_STALENESS_MS}
     * contains any AprilTag from OUR alliance's hive. The hive carries two
     * tag clusters (one per face), and which face the camera sees depends on
     * whether the hive is tipped, so both clusters count. Tags from the
     * other alliance's hive do not count: the far hive is visible from some
     * shoot poses and must not end the lineup wait.
     */
    public boolean anyAllianceFiducial() {
        if (!frameFreshness.isFresh(Clock.SYSTEM.nowNanos(), MAX_RESULT_STALENESS_MS)) {
            return false;
        }
        return containsAllianceFiducial();
    }

    /**
     * As {@link #anyAllianceFiducial()}, additionally requiring the latest
     * observation strictly after {@code notBeforeNanos}, sampled with
     * {@link System#nanoTime()} at settle end. Call {@link #update()} as
     * usual before querying; this method does not poll the camera.
     *
     * AprilTagDetection.frameAcquisitionNanoTime is treated as the SDK's
     * monotonic capture time only when it is plausible against the delivery
     * time (see FrameFreshness): a buffered frame captured before the
     * boundary then does not count merely because update() received it
     * afterward. When the capture stamp is implausible — or the frame is
     * empty and carries none — the stamp falls back to delivery time, and
     * this gate is only as strict as delivery: a frame delivered after the
     * boundary counts even if it was captured before it. The debug string's
     * StampSource field shows which stamp is in force, so that weaker mode
     * is visible on the robot instead of silent.
     */
    public boolean anyAllianceFiducialAfter(long notBeforeNanos) {
        if (!frameFreshness.isFreshAfter(
                Clock.SYSTEM.nowNanos(), MAX_RESULT_STALENESS_MS, notBeforeNanos)) {
            return false;
        }
        return containsAllianceFiducial();
    }

    /**
     * True when the latest ArduCam poll contains any AprilTag from OUR
     * alliance's hive, with no freshness or capture-time requirement. Both
     * hive clusters count, as in {@link #anyAllianceFiducial()}; tags from
     * the other alliance's hive do not count.
     *
     * <p>This is the tree auto's plain rule: tag seen means shoot from this
     * side, no tag means switch. It deliberately accepts a stale
     * pre-arrival frame (the result may predate the robot's arrival at the
     * shoot pose) instead of the freshness/boundary gate, which was
     * rejecting frames the camera had actually seen.
     */
    public boolean anyAllianceFiducialLatest() {
        return containsAllianceFiducial();
    }

    private boolean containsAllianceFiducial() {
        for (AprilTagSingleDetection detection : detections()) {
            int id = detection.id;
            if (contains(tags.alliance, id) || contains(tags.opposite, id)) {
                return true;
            }
        }
        return false;
    }

    /**
     * Monotonic freshness bookkeeping for the ArduCam tag stream, kept
     * independent of SDK hardware for unit tests. Stamped only when a
     * frame arrives (freshDetections non-null in update()), never on a bare
     * poll.
     *
     * <p>Tag-bearing frames prefer the SDK capture stamp
     * (frameAcquisitionNanoTime) over delivery time, so a queued frame
     * cannot look fresh merely because update() received it late. But that
     * stamp is only trusted when it is plausible in the System.nanoTime
     * domain update() compares it against. If the SDK stamp actually lives
     * on a camera clock or an epoch clock, trusting it blindly makes
     * tag-seen silently always-false (or always-stale) on the robot, with
     * nothing on telemetry to say why. So the capture age at delivery
     * (delivery - capture) must lie in [-0.5 s, 2 s]:
     *
     * <ul>
     *   <li>Old end: a 640x480 AprilTag frame (decimation 2) normally
     *   reaches update() well inside the 300 ms staleness gate. 2 s is
     *   more than 6x that gate — generous room for a pipeline stall or a
     *   queued frame, which then correctly reads as stale — while a
     *   wrong-domain stamp (tiny camera-clock value, epoch nanos) is off
     *   by far more than 2 s and is caught.</li>
     *   <li>Future end: in the same clock domain a capture cannot postdate
     *   its delivery, so any future stamp is already suspect; 0.5 s of
     *   allowance covers a small conversion offset in the SDK stamp. A
     *   plausible-but-future stamp is clamped to delivery time rather
     *   than used as-is: used as-is, every new frame would stamp ahead of
     *   now and freshness would never read true while streaming.</li>
     * </ul>
     *
     * <p>An implausible capture stamp falls back to the delivery stamp.
     * Empty frames take the same fallback: no detection means no capture
     * stamp exists to validate, so delivery is the only stamp available —
     * the same rule, not a special case. Either way the stamp source and
     * the raw capture age at delivery are kept for the debug string, so
     * the domain question can be settled live on the robot: StampSource
     * stuck on delivery-fallback with a huge CaptureAgeAtDelivery means
     * the SDK stamp is not in the nanoTime domain.
     */
    static final class FrameFreshness {
        static final long MAX_PLAUSIBLE_CAPTURE_AGE_NANOS = 2_000_000_000L;
        static final long MAX_PLAUSIBLE_CAPTURE_FUTURE_NANOS = 500_000_000L;

        /** Which stamp the freshness checks are currently using. */
        enum StampSource {
            NONE("none"),
            CAPTURE("capture"),
            DELIVERY_FALLBACK("delivery-fallback");

            private final String label;

            StampSource(String label) {
                this.label = label;
            }

            @Override
            public String toString() {
                return label;
            }
        }

        private boolean observed;
        private long observedNanos;
        private StampSource stampSource = StampSource.NONE;
        /** Raw (delivery - capture) of the last tag-bearing frame, ms;
         * NaN when the last frame carried no capture stamp. */
        private double captureAgeMsAtDelivery = Double.NaN;

        void invalidate() {
            observed = false;
            stampSource = StampSource.NONE;
            captureAgeMsAtDelivery = Double.NaN;
        }

        /** Direct stamp, for the injectDetections test seam: the caller
         * asserts this is the frame's observation time. */
        void observe(long nowNanos) {
            stamp(nowNanos, StampSource.CAPTURE, Double.NaN);
        }

        /** A tag-bearing frame: trust the capture stamp when plausible
         * against delivery, otherwise fall back to delivery. */
        void observeFrame(long captureNanos, long deliveryNanos) {
            // Subtraction, so the age stays correct across the nanoTime
            // wraparound for any stamp genuinely in this domain.
            long captureAgeNanos = deliveryNanos - captureNanos;
            double captureAgeMs = captureAgeNanos / 1e6;
            if (captureAgeNanos >= -MAX_PLAUSIBLE_CAPTURE_FUTURE_NANOS
                    && captureAgeNanos <= MAX_PLAUSIBLE_CAPTURE_AGE_NANOS) {
                // Clamp a plausible-but-future capture to delivery (see
                // class comment); a past capture keeps its real age.
                // delivery - max(age, 0) is the capture stamp itself when
                // age >= 0, and stays wraparound-safe where Math.min
                // on the raw stamps would not.
                stamp(deliveryNanos - Math.max(captureAgeNanos, 0L),
                        StampSource.CAPTURE, captureAgeMs);
            } else {
                stamp(deliveryNanos, StampSource.DELIVERY_FALLBACK, captureAgeMs);
            }
        }

        /** An empty frame: no capture stamp exists, so the same delivery
         * fallback an implausible capture stamp takes. */
        void observeDeliveredFrame(long deliveryNanos) {
            stamp(deliveryNanos, StampSource.DELIVERY_FALLBACK, Double.NaN);
        }

        private void stamp(long stampNanos, StampSource source, double captureAgeMs) {
            observed = true;
            observedNanos = stampNanos;
            stampSource = source;
            captureAgeMsAtDelivery = captureAgeMs;
        }

        StampSource stampSource() {
            return stampSource;
        }

        double captureAgeMsAtDelivery() {
            return captureAgeMsAtDelivery;
        }

        boolean isFresh(long nowNanos, double maxAgeMs) {
            long elapsedNanos = nowNanos - observedNanos;
            // Elapsed is computed by subtraction, so it stays correct across
            // the nanoTime wraparound (about 292 years); a negative elapsed
            // means the clock went backwards, which never counts as fresh.
            return observed && elapsedNanos >= 0 && nonnegativeFinite(maxAgeMs)
                    && elapsedNanos / 1e6 <= maxAgeMs;
        }

        /** Estimated age (ms) of the newest observed frame, or -1 when none is valid. */
        double estimatedAgeMs(long nowNanos) {
            if (!observed) return -1;
            return (nowNanos - observedNanos) / 1e6;
        }

        boolean isFreshAfter(long nowNanos, double maxAgeMs, long notBeforeNanos) {
            // Strictly after, in nanoTime arithmetic (wraparound-safe).
            return isFresh(nowNanos, maxAgeMs) && observedNanos - notBeforeNanos > 0;
        }

        private static boolean nonnegativeFinite(double value) {
            return Double.isFinite(value) && value >= 0;
        }
    }

    public void applyInferredHiveState(Field field) {
        if (field == null) {
            throw new IllegalArgumentException("Field is required to apply inferred hive state.");
        }
        if (AUTO_UPDATE_FIELD_HIVE_STATE && inferredHiveState != null) {
            field.setHiveState(inferredHiveState);
        }
    }

    public int getDesiredPipelineIndex() {
        return DETECTOR_PIPELINE_INDEX;
    }

    public int getActivePipelineIndex() {
        return latestResult == null ? -1 : latestResult.getPipelineIndex();
    }

    /** Pipeline-switch POSTs issued this OpMode (start + retries). */
    public int getPipelineSwitchAttempts() {
        return pipelineSwitchAttempts;
    }

    /**
     * Human-readable switch state for telemetry. "stuck" with the last POST
     * ok means the Limelight accepted the switch but never reports the
     * detector pipeline active — pipeline 0 is missing or not a detector
     * pipeline in the Limelight's own config. "stuck" with the last POST
     * failed means the POST itself is not getting through (booting,
     * disconnected).
     */
    public String getPipelineSwitchState() {
        if (getActivePipelineIndex() == getDesiredPipelineIndex()) {
            return "ok";
        }
        boolean capped = PIPELINE_SWITCH_MAX_ATTEMPTS > 0
                && pipelineSwitchAttemptsSinceMatch >= PIPELINE_SWITCH_MAX_ATTEMPTS;
        return "stuck attempts=" + pipelineSwitchAttempts
                + (capped ? " capped (no more POSTs; switch manually in web UI)" : "")
                + " lastPost=" + (lastPipelineSwitchPostOk == null
                        ? "none" : lastPipelineSwitchPostOk ? "ok" : "failed")
                + " connected=" + (limelight3A != null && limelight3A.isConnected());
    }

    public String getDebugString() {
        return "Alliance=" + allianceColor
                + " Pipeline=" + getActivePipelineIndex()
                + " DesiredPipeline=" + getDesiredPipelineIndex()
                + " PipelineSwitch=" + getPipelineSwitchState()
                + " ArduCam=" + getArducamStreamingState()
                + " TagCount=" + detections().size()
                + " VisibleTagIds=" + visibleTagIds()
                + " AnyAllianceTag=" + anyAllianceFiducial()
                + " Fresh=" + frameFreshness.isFresh(Clock.SYSTEM.nowNanos(), MAX_RESULT_STALENESS_MS)
                + " FrameAge(ms)=" + String.format("%.0f", frameFreshness.estimatedAgeMs(Clock.SYSTEM.nowNanos()))
                // StampSource + raw capture age settle the timestamp-domain
                // question live: capture with a small CaptureAgeAtDelivery
                // means the SDK stamp is in the nanoTime domain;
                // delivery-fallback with a huge one means it is not, and
                // freshness is running on delivery time. n/a = last frame
                // was empty (or none yet), so it carried no capture stamp.
                + " StampSource=" + frameFreshness.stampSource()
                + " CaptureAgeAtDelivery(ms)=" + (Double.isNaN(frameFreshness.captureAgeMsAtDelivery())
                        ? "n/a"
                        : String.format("%.0f", frameFreshness.captureAgeMsAtDelivery()))
                // Dead portal vs live portal seeing no tags must be
                // distinguishable on the DS: STREAMING + fps > 0 with
                // TagCount 0 means the camera works and sees no tags.
                + " CamState=" + (arducam == null || arducamClosed ? "closed" : arducam.getCameraState())
                + " Fps=" + (arducam == null || arducamClosed ? "0" : String.format("%.0f", arducam.getFps()))
                + " Hive=" + inferredHiveState
                + " Balls=" + getBallDetections().size();
    }

    // BALL DETECTION (Limelight detector pipeline)

    /**
     * Ball/pollen detections from the Limelight neural detector (pipeline 0),
     * if it is reporting any. Each detection carries the detector's class name
     * as its label ({@link #POLLEN_CLASS}, {@link #RED_NECTAR_CLASS},
     * {@link #BLUE_NECTAR_CLASS}). Callers must treat an empty list as
     * "no balls seen", never as an error.
     */
    public List<BallDetection> getBallDetections() {
        if (latestResult == null || latestResult.getDetectorResults() == null) {
            return Collections.emptyList();
        }
        List<BallDetection> out = new ArrayList<>();
        for (LLResultTypes.DetectorResult result : latestResult.getDetectorResults()) {
            out.add(fromDetectorResult(result));
        }
        return out;
    }

    /**
     * Maps fractional Limelight confidence (0–1) to BallDetection's percent
     * contract (0–100). Target area is already a percentage and is unchanged.
     * Package-private for tests.
     */
    static BallDetection fromDetectorResult(LLResultTypes.DetectorResult result) {
        Objects.requireNonNull(result, "result");
        return new BallDetection(
                result.getConfidence() * 100.0,
                result.getTargetArea(),
                result.getTargetXDegrees(),
                result.getTargetYDegrees(),
                result.getClassName()
        );
    }

    // SHOOTER (ArduCam tags)

    /**
     * Bearing (degrees, + = to the camera's right) of a tag from its center
     * pixel and the ArduCam intrinsics. Computed from the pixel alone — never
     * from ftcPose, which is null when the tag has no library metadata.
     * Package-private for tests.
     */
    static double bearingDegFromCenter(double centerXPixel, double fx, double cx) {
        return Math.toDegrees(Math.atan2(centerXPixel - cx, fx));
    }

    /**
     * Pixel area of a tag quad via the shoelace formula; corners must be in
     * boundary order (the AprilTag detector returns them that way). Returns 0
     * when the corners are unusable. Package-private for tests.
     */
    static double quadAreaPixels(Point[] corners) {
        if (corners == null || corners.length != 4) {
            return 0.0;
        }
        for (Point p : corners) {
            if (p == null || !Double.isFinite(p.x) || !Double.isFinite(p.y)) {
                return 0.0;
            }
        }
        double sum = 0.0;
        for (int i = 0; i < 4; i++) {
            Point a = corners[i];
            Point b = corners[(i + 1) % 4];
            sum += a.x * b.y - b.x * a.y;
        }
        return Math.abs(sum) / 2.0;
    }

    /**
     * Tag area as percent of the ArduCam frame (0–100), the same units as the
     * Limelight's ta, so MIN_HIVE_TAG_AREA and HIVE_CLUSTER_AREA_MARGIN keep
     * their meaning. Package-private for tests.
     */
    static double normalizedTagAreaPercent(AprilTagSingleDetection detection) {
        if (detection == null) {
            return 0.0;
        }
        return quadAreaPixels(detection.corners)
                / (ARDUCAM_IMAGE_WIDTH * ARDUCAM_IMAGE_HEIGHT) * 100.0;
    }

    public double getDistance() {
        Field.HiveState hiveState = inferredHiveState == null ? Field.HiveState.UNTIPPED : inferredHiveState;
        AprilTagDetection bestTag = getBestCenterTag(hiveState);
        if (bestTag == null || bestTag.ftcPose == null || !Double.isFinite(bestTag.ftcPose.range)) {
            return -1;
        }
        return bestTag.ftcPose.range;
    }

    private int[] getCenterTagIds(Field.HiveState hiveState) {
        return getCluster(hiveState).getMidTwoTags();
    }

    private BiobuzzAprilTags.Cluster getCluster(Field.HiveState hiveState) {
        return hiveState.ordinal() + allianceColor.ordinal() == 1
                ? tags.alliance
                : tags.opposite;
    }

    /**
     * Nearest of the cluster's mid-two tag ids, or null when neither is
     * visible. Ranks by ftcPose.range when any candidate has one (nearest
     * wins); without ftcPose, the biggest tag (largest quad area) is nearest.
     */
    public AprilTagDetection getBestCenterTag(Field.HiveState hiveState) {
        int[] centerTagIds = getCenterTagIds(hiveState);
        AprilTagSingleDetection bestRanged = null;
        double bestRange = Double.POSITIVE_INFINITY;
        AprilTagSingleDetection bestArea = null;
        double bestAreaValue = -1.0;
        for (AprilTagSingleDetection detection : detections()) {
            if (detection.id != centerTagIds[0] && detection.id != centerTagIds[1]) {
                continue;
            }
            if (detection.ftcPose != null && Double.isFinite(detection.ftcPose.range)) {
                if (detection.ftcPose.range < bestRange) {
                    bestRange = detection.ftcPose.range;
                    bestRanged = detection;
                }
            }
            double area = normalizedTagAreaPercent(detection);
            if (area > bestAreaValue) {
                bestAreaValue = area;
                bestArea = detection;
            }
        }
        return bestRanged != null ? bestRanged : bestArea;
    }

    public double getBestTx(Field.HiveState hiveState) {
        AprilTagDetection best = getBestCenterTag(hiveState);
        if (!(best instanceof AprilTagSingleDetection)
                || ((AprilTagSingleDetection) best).center == null) {
            return Double.NaN;
        }
        return bearingDegFromCenter(
                ((AprilTagSingleDetection) best).center.x, ARDUCAM_FX, ARDUCAM_CX);
    }

    public boolean isLineupWithinTolerance(Field.HiveState hiveState, double txToleranceDeg) {
        double tx = getBestTx(hiveState);
        return Double.isFinite(tx) && Math.abs(tx) <= txToleranceDeg;
    }

    public double getAveragedTx(Field.HiveState hiveState) {
        int[] tids = getCluster(hiveState).getTags();
        double sum = 0.0;
        int count = 0;
        for (AprilTagSingleDetection detection : detections()) {
            if (detection.center == null) {
                continue;
            }
            if (detection.id == tids[0] || detection.id == tids[1]
                    || detection.id == tids[2] || detection.id == tids[3]) {
                sum += bearingDegFromCenter(detection.center.x, ARDUCAM_FX, ARDUCAM_CX);
                count++;
            }
        }
        if (count > 0) {
            lastTxAvgIndicator = sum / count;
        }
        return lastTxAvgIndicator;
    }

    /** Comma-separated IDs of every tag in the latest ArduCam poll, for pit debugging. */
    public String visibleTagIds() {
        StringBuilder ids = new StringBuilder();
        for (AprilTagSingleDetection detection : detections()) {
            if (ids.length() > 0) ids.append(",");
            ids.append(detection.id);
        }
        return ids.length() == 0 ? "none" : ids.toString();
    }

    private Field.HiveState inferFieldHiveStateFromTags(Field.HiveState previousState) {
        double allianceArea = 0.0;
        double oppositeArea = 0.0;
        for (AprilTagSingleDetection detection : detections()) {
            double area = normalizedTagAreaPercent(detection);
            if (!Double.isFinite(area) || area < MIN_HIVE_TAG_AREA) {
                continue;
            }
            if (contains(tags.alliance, detection.id)) {
                allianceArea += area;
            }
            if (contains(tags.opposite, detection.id)) {
                oppositeArea += area;
            }
        }
        if (allianceArea <= 0 && oppositeArea <= 0) {
            return null;
        }
        double diff = Math.abs(allianceArea - oppositeArea);
        if (diff < HIVE_CLUSTER_AREA_MARGIN && previousState != null) {
            return previousState;
        }
        boolean allianceClusterDetected = allianceArea >= oppositeArea;
        return VisionLocalizationMath.clusterToFieldHiveState(allianceClusterDetected, allianceColor);
    }

    private boolean contains(BiobuzzAprilTags.Cluster cluster, int fiducialId) {
        int[] tags = cluster.getTags();
        for (int tag : tags) {
            if (tag == fiducialId) {
                return true;
            }
        }
        return false;
    }

    public static StubVision stub(HardwareMap hardwareMap, AllianceColor allianceColor) {
        return new StubVision(hardwareMap, allianceColor);
    }

    /**
     * Sim-only Vision: no ArduCam and no Limelight hardware, so no tags are
     * ever visible and no balls are ever detected. Hive lineup therefore
     * always runs to its timeout (as on the robot when the camera sees
     * nothing) and the auto sequence continues; the pose stays on the
     * Pinpoint localizer. The {@code hardwareMap} argument is accepted for
     * call-site compatibility and ignored. Tests can inject ball detections
     * with {@link StubVision#setBallDetections(List)}.
     */
    public static class StubVision extends Vision {
        private List<BallDetection> injectedDetections = Collections.emptyList();

        public StubVision(HardwareMap hardwareMap, AllianceColor allianceColor) {
            super(allianceColor);
        }

        /** Test/fake seam: the ball detections {@link #getBallDetections()} returns. */
        public void setBallDetections(List<BallDetection> detections) {
            injectedDetections = detections == null
                    ? Collections.emptyList()
                    : new ArrayList<>(detections);
        }

        @Override
        public List<BallDetection> getBallDetections() {
            return Collections.unmodifiableList(injectedDetections);
        }

        @Override
        public void start() {}

        @Override
        public void stop() {}

        @Override
        public LLResult getLatestResult() { return null; }

        @Override
        public void update() {}

        @Override
        public List<AprilTagSingleDetection> detections() { return Collections.emptyList(); }

        @Override
        public boolean anyFiducial() { return false; }

        @Override
        public boolean anyAllianceFiducial() { return false; }

        @Override
        public boolean anyAllianceFiducialAfter(long notBeforeNanos) { return false; }

        @Override
        public boolean anyAllianceFiducialLatest() { return false; }

        @Override
        public String visibleTagIds() { return "none"; }

        @Override
        public String getDebugString() {
            return "SIM stub vision: no ArduCam, no Limelight, no tags."
                    + " Alliance=" + allianceColor
                    + " DesiredPipeline=" + getDesiredPipelineIndex()
                    + " BallDetections=" + injectedDetections.size();
        }
    }
}
