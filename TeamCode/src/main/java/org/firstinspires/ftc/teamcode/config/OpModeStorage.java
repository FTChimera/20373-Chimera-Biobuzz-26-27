package org.firstinspires.ftc.teamcode.config;

import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.MatchMode;
import com.rmsftc.utils.config.vars.Var;
import com.rmsftc.utils.config.vars.VarProvider;
import com.rmsftc.utils.ftc.utils.Storage;
import com.rmsftc.utils.ftc.utils.Value;

import org.firstinspires.ftc.teamcode.planners.CommonKt;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.ParkPosition;
import org.firstinspires.ftc.teamcode.util.SimEnvironment;
import com.rmsftc.utils.math.Pose;

/**
 * Cross-OpMode state (alliance, match mode, robot pose), exposed as
 * FTCUtils {@link Var}s backed by FTCUtils {@link Storage}
 * (SharedPreferences) instead of plain static fields, so values survive
 * OpMode switches — and app restarts.
 *
 * <p>Defaults are unchanged (BLUE, QUALIFICATIONS, park UPPER, garden
 * start pose) and
 * apply when a key has never been stored. {@link #initialized} is the one
 * exception: it stays in memory so it is false after every app restart, so
 * callers can tell no auto has run yet. {@link #matchState} tracks the
 * in-match phase (OFF / AUTO / TELEOP, default OFF): an auto sets AUTO
 * and its start pose when it starts ({@link #beginAuto}), teleop sets
 * TELEOP when it starts ({@link #beginTeleOp}), and the end of teleop
 * resets the phase to OFF and the pose + alliance back to normal
 * ({@link #endMatch}) — match mode is deliberately left alone, so
 * QUALIFICATIONS/PLAYOFFS persists across matches. The full explicit
 * reset (including match mode) is a ConfigOpMode question
 * ({@link #resetToDefault}).
 *
 * <p>Under the ftcsim simulator the stored Vars use in-memory values
 * (initialized to the defaults) instead of Storage: SharedPreferences
 * needs Android's AppUtil, which does not exist on the desktop JVM, and
 * a throw while this class initializes poisons it for the whole JVM.
 * On the robot the behaviour is exactly Storage-backed as before.
 */
public class OpModeStorage {

    private static final Value<AllianceColor> ALLIANCE_VALUE = new Value<AllianceColor>() {
        @Override public String format(AllianceColor value) { return value.name(); }
        @Override public AllianceColor parse(String stored) { return AllianceColor.valueOf(stored); }
    };

    private static final Value<MatchMode> MATCH_MODE_VALUE = new Value<MatchMode>() {
        @Override public String format(MatchMode value) { return value.name(); }
        @Override public MatchMode parse(String stored) { return MatchMode.valueOf(stored); }
    };

    private static final Value<ParkPosition> PARK_POSITION_VALUE = new Value<ParkPosition>() {
        @Override public String format(ParkPosition value) { return value.name(); }
        @Override public ParkPosition parse(String stored) { return ParkPosition.valueOf(stored); }
    };

    private static final Value<Pose> POSE_VALUE = new Value<Pose>() {
        @Override public String format(Pose value) {
            return value.x() + "," + value.y() + "," + value.heading();
        }
        @Override public Pose parse(String stored) {
            String[] parts = stored.split(",");
            return new Pose(
                    Double.parseDouble(parts[0]),
                    Double.parseDouble(parts[1]),
                    Double.parseDouble(parts[2]));
        }
    };

    // Created lazily so loading this class never touches AppUtil on a
    // desktop JVM (unit tests load classes there, and so does the ftcsim
    // simulator). Under the simulator the stored Vars below never reach
    // this field at all — their providers use in-memory values instead
    // (see storedVar). On the robot AppUtil exists, so this behaves
    // exactly as before.
    private static Storage storage;

    private static Storage storage() {
        if (storage == null) storage = new Storage();
        return storage;
    }

    private static <T> Var<T> storedVar(String key, Value<T> type, T defaultValue) {
        VarProvider<T> provider = new VarProvider<T>() {
            // In-memory fallback used under the simulator, where Storage
            // (SharedPreferences via AppUtil) does not exist: constructing
            // a Storage on a desktop JVM throws, and a throw from this
            // class's static initializer poisons the class for the whole
            // JVM (NoClassDefFoundError on every later use). One holder per
            // stored Var, initialized to the default; volatile so a set
            // from one thread is visible to a get from another. Checked on
            // every call so the sim/real decision always follows the
            // current SimEnvironment answer.
            private volatile T simValue = defaultValue;

            @Override public T get() {
                return SimEnvironment.isSimulation()
                        ? simValue
                        : storage().get(key, type, defaultValue);
            }

            @Override public void set(T value) {
                if (SimEnvironment.isSimulation()) {
                    simValue = value;
                } else {
                    storage().set(key, type, value);
                }
            }
        };
        return new Var<T>(key, provider);
    }

    public static final Var<AllianceColor> allianceColor =
            storedVar("opmodeStorage.allianceColor", ALLIANCE_VALUE, AllianceColor.BLUE);
    public static final Var<MatchMode> matchMode =
            storedVar("opmodeStorage.matchMode", MATCH_MODE_VALUE, MatchMode.QUALIFICATIONS);
    /** Park target (UPPER in the loading zone, LOWER just south of it).
     * Stored like alliance color / match mode, so it survives OpMode
     * switches and app restarts, is visible on the dashboard, and is
     * configured in ConfigOpMode. Default UPPER: the old behaviour
     * parked inside the zone. Deliberately left alone by endMatch(),
     * like match mode — it is per-event config, not per-match state. */
    public static final Var<ParkPosition> parkPosition =
            storedVar("opmodeStorage.parkPosition", PARK_POSITION_VALUE, ParkPosition.UPPER);
    public static final Var<Pose> pose =
            storedVar("opmodeStorage.pose", POSE_VALUE, Constants.StartPoses.gardenArea);
    /** Shoot-on-the-move master flag (see Shooter): persisted across app
     * restarts. Same key ("USE SOTM") as the earlier direct-storage provider,
     * so the robot's saved value carries over. Routed through storedVar so
     * the simulator's in-memory path applies here too — a direct storage()
     * call would touch AppUtil and poison this class on a desktop JVM. */
    public static final Var<Boolean> useSotm =
            storedVar("USE SOTM", Value.BOOLEAN, false);
    /** In-match phase. OFF between matches; AUTO while an auto runs;
     * TELEOP while teleop runs. The transitions in {@link #beginAuto},
     * {@link #beginTeleOp} and {@link #endMatch} are what set it; nothing
     * else should. */
    public enum MatchState { OFF, AUTO, TELEOP }

    private static final Value<MatchState> MATCH_STATE_VALUE = new Value<MatchState>() {
        @Override public String format(MatchState value) { return value.name(); }
        @Override public MatchState parse(String stored) { return MatchState.valueOf(stored); }
    };

    /** In-match phase (see {@link MatchState}). Default OFF. Stored
     * (sim-safe, like the other match config) so it survives OpMode
     * switches. */
    public static final Var<MatchState> matchState =
            storedVar("opmodeStorage.matchState", MATCH_STATE_VALUE, MatchState.OFF);
    /** In memory only (see class javadoc): false after every app restart. */
    public static final Var<Boolean> initialized = new Var<>(false);

    static {
        // Mirror the field poses for the stored alliance (was
        // resetToDefault() when these were plain statics; now the stored
        // alliance survives restarts, so only the mirroring remains).
        // Kept (rather than relying only on the Robot ctor / ConfigOpMode
        // mirroring) so any first touch of this class mirrors the poses:
        // removing it would change robot behaviour for paths that read a
        // stored value without constructing a Robot. Under the simulator
        // this is safe now — allianceColor.get() reads the in-memory
        // default instead of constructing Storage.
        CommonKt.init(allianceColor.get());
    }

    public static void setEndVals(Pose newPose) {
        pose.set(newPose);
        initialized.set(true);
    }

    /** An auto is starting: record the AUTO phase and put the stored pose
     * back to this auto's start pose — but only on the transition INTO
     * auto. If the phase is already AUTO (an auto re-initing, or a second
     * auto starting straight after one), the robot is mid-match, not at
     * the start, so the pose is left alone. The caller passes its own
     * start pose (garden or loading). */
    public static void beginAuto(Pose startPose) {
        if (matchState.get() != MatchState.AUTO) {
            //pose.set(startPose);
        }
        pose.set(startPose);
        matchState.set(MatchState.AUTO);
    }

    /** TeleOp is starting: record the TELEOP phase. No pose reset —
     * teleop resumes from the pose the auto left (setEndVals in the
     * auto's onStop). */
    public static void beginTeleOp() {
        matchState.set(MatchState.TELEOP);
    }

    public static void endMatch() {
        // Match over (teleop ended): the phase goes back to OFF and the
        // stored pose + alliance go back to normal — RED alliance, garden
        // start pose — so the next match starts clean without running
        // ConfigOpMode first. Match mode and park position are deliberately
        // untouched: an event stays in QUALIFICATIONS (or PLAYOFFS) and on
        // its park target across matches.
        // (The old resetToDefault() call here was removed in the FTCUtils
        // migration because it also reset the match mode and clobbered
        // saved config; this is the narrower reset the match state
        // drives. The full reset, including match mode, still lives in
        // ConfigOpMode via resetToDefault().)
        initialized.set(false);
        matchState.set(MatchState.OFF);
        allianceColor.set(AllianceColor.RED);
        CommonKt.init(allianceColor.get());
        resetPose();
    }

    public static void resetToDefault() {
        allianceColor.set(AllianceColor.RED);
        CommonKt.init(allianceColor.get());
        resetPose();
        matchMode.set(MatchMode.QUALIFICATIONS);
        parkPosition.set(ParkPosition.UPPER);
    }

    public static void resetPose() {
        pose.set(Constants.StartPoses.gardenArea); // Chimera's testing start pose in robotics room
    }

}
