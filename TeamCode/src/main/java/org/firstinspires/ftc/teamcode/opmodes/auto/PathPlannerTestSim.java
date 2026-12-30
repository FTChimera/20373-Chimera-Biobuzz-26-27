package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.rmsftc.cmd1.cmd.Command;
import com.rmsftc.utils.RobotMode;

import org.firstinspires.ftc.teamcode.planners.PathPlanner;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.modules.SideSwitchShoot;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;

/**
 * Sim/dev harness for the side-switch legs. {@link #SEQUENCE} picks
 * the plan: {@link Sequence#ALL_INTAKE_SHOOT_PLANNERS} (default) runs
 * all 16 intake-and-shoot planners in one pass, and
 * {@link Sequence#SINGLE_LEG} runs preloads plus one leg to observe it
 * alone. Telemetry shows which planners have run and which are still
 * missing. Both plans shoot preloads from the garden start first. The
 * preload leg is not
 * optional filler: a SideSwitchShoot intake leg reads its current
 * side from the tree state at leg start and only supports shoot-side
 * pairs, so starting the garden leg directly from GARDEN_START throws
 * unsupported-pair in buildPaths, degrades to a no-op leg, and the
 * auto parks immediately (2026-12-20, "side switch shoot doesnt do
 * anything in test switch"). Shooting preloads first records
 * GARDEN_SHOOT in the state, exactly as GardenSolo's first two legs
 * chain. Registered in TeamCodeSim's mode list so ftcsim discovers
 * it; the public no-arg constructor and named {@code @TeleOp} are
 * what OpMode discovery instantiates.
 *
 * <p>Runs RobotMode.TEST (no match clock), like ParkingTest and
 * LeaveTest. This harness exists to observe the side switch; under
 * the 30 s autonomous clock the switch time-budget gate refuses the
 * switch whenever the ftcsim plant reaches the VISION decision late
 * and the leg blind-feeds from the loading side instead
 * (2026-12-20, "even though side switch is allowed it feeds like no
 * side switch happened"). The budget gate itself is match
 * protection and stays; only the harness clock changes. TEST never
 * time-parks and never hits the deadline (Robot.shouldPark and
 * PathPlannerOpMode.deadlineExceeded guard TEST explicitly,
 * 2026-12-29): park runs only after the plan finishes, however
 * long the ftcsim plant takes, and the latched "Park trigger"
 * telemetry line says which trigger fired. TEST also recovers
 * instead of aborting (2026-12-29, "still parking after doing a
 * loading shoot"): the slow ftcsim plant expires match-tuned
 * follow/switch timeouts short of the shoot pose, so tree shots
 * drive bounded recovery transits until arrival verifies, switch
 * stage caps scale up, and a leg start clears any control-path
 * abort against the measured pose -- one short leg must not
 * no-op the remaining variants into an early park. Match autos
 * keep the abort-and-park protection unchanged.
 */
@TeleOp(name = "PathPlannerTestSim")
public class PathPlannerTestSim extends PathPlannerOpMode {
    /** Plans this harness can run; choose with {@link #SEQUENCE}. */
    public enum Sequence {
        /** Preloads, then the one leg in {@link #singleLegSequence()}. */
        SINGLE_LEG,
        /**
         * Preloads, then every intake-and-shoot planner: all 16
         * {@link SideSwitchShoot#allPlanners()} delegates. See
         * {@link #allIntakeShootPlannersSequence()}.
         */
        ALL_INTAKE_SHOOT_PLANNERS
    }

    /**
     * Which plan {@link #buildPlan()} runs. ftcsim instantiates the
     * no-arg OpMode, so choose here.
     */
    public static Sequence SEQUENCE = Sequence.ALL_INTAKE_SHOOT_PLANNERS;

    private static final List<String> ALL_PLANNERS = SideSwitchShoot.allPlanners();

    private List<PathPlanner> legs = Collections.emptyList();

    public PathPlannerTestSim() {
        super("PathPlannerTestSim", Position.GARDEN_START);
    }

    @Override
    protected RobotMode robotMode() {
        return RobotMode.TEST;
    }

    /** The plan to build; tests override instead of editing {@link #SEQUENCE}. */
    protected Sequence sequence() {
        return SEQUENCE;
    }

    @Override
    protected void addTelemetry() {
        super.addTelemetry();
        // Tree state every loop: without it a stranded position
        // (still GARDEN_START after the preload feed) is invisible and
        // the garden leg's no-op degrade reads as "shoots, then parks"
        // (2026-12-27). GardenSoloAuto shows the same lines.
        robot.telemetry.addData("PathPlannerTestSim state position", state.position());
        robot.telemetry.addData("PathPlannerTestSim intakes done", state.intakesDone());
        robot.telemetry.addData("PathPlannerTestSim attempted batches", state.attemptedBatches());
        robot.telemetry.addData("PathPlannerTestSim control-path failure", state.controlPathFailure());
        Set<String> covered = coveredPlanners();
        robot.telemetry.addData("PathPlannerTestSim sequence", sequence());
        robot.telemetry.addData("PathPlannerTestSim planners covered", "%d/%d",
                covered.size(), ALL_PLANNERS.size());
        if (sequence() == Sequence.ALL_INTAKE_SHOOT_PLANNERS) {
            List<String> missing = new ArrayList<>(ALL_PLANNERS);
            missing.removeAll(covered);
            robot.telemetry.addData("PathPlannerTestSim planners missing", missing);
        }
    }

    /**
     * Distinct planners the started legs delegated to so far, in run
     * order. A leg's delegate depends on the side the previous leg
     * actually ended on, so this, not the plan, is what ran.
     */
    Set<String> coveredPlanners() {
        Set<String> covered = new LinkedHashSet<>();
        for (PathPlanner leg : legs) {
            String planner = SideSwitchShoot.selectedPlanner(leg);
            if (planner != null) covered.add(planner);
        }
        return covered;
    }

    @Override
    protected Command buildPlan() {
        PathPlanner[] planned = sequence() == Sequence.SINGLE_LEG
                ? singleLegSequence()
                : allIntakeShootPlannersSequence();
        legs = Arrays.asList(planned);
        return sequence(planned);
    }

    /** Preloads, then one side-switch leg; edit the second leg to observe it alone. */
    private PathPlanner[] singleLegSequence() {
        return new PathPlanner[]{
                new SideSwitchShoot.ShootPreloads(robot, state),
                new SideSwitchShoot.PartnerPreloads(robot, state, Position.LOADING_SHOOT)};
    }

    /**
     * Preloads, then 17 side-switch legs that run all 16
     * intake-and-shoot planners (4 intakes x 4 current/intended
     * shoot-side pairs).
     *
     * <p>Each leg picks its planner from the side the previous leg
     * actually shot from. A leg that sees a tag shoots from its
     * intended side; one that sees none switches once and shoots
     * from the other side (ftcsim and the unit sim have no tags).
     * After a loading-intended leg, intended sides L, G, G, L give
     * the current/intended pairs LL, LG, GG, GL with tags and GL,
     * GG, LG, LL without, so each intake group below covers its four
     * planners either way and ends ready for the next group. The
     * first leg (Partner's opening garden leg) is the one repeat:
     * it starts at garden after the preloads in both cases. Mixed
     * outcomes (tags on some legs only) or a blind feed can repeat
     * some pairs and miss others; the "planners missing" telemetry
     * line shows which.
     */
    private PathPlanner[] allIntakeShootPlannersSequence() {
        return new PathPlanner[]{
                new SideSwitchShoot.ShootPreloads(robot, state),
                new SideSwitchShoot.Garden(robot, state, Position.LOADING_SHOOT),

                new SideSwitchShoot.Garden(robot, state, Position.LOADING_SHOOT),
                new SideSwitchShoot.Garden(robot, state, Position.GARDEN_SHOOT),
                new SideSwitchShoot.Garden(robot, state, Position.GARDEN_SHOOT),
                new SideSwitchShoot.Garden(robot, state, Position.LOADING_SHOOT),

                new SideSwitchShoot.NorthFlower(robot, state, Position.LOADING_SHOOT),
                new SideSwitchShoot.NorthFlower(robot, state, Position.GARDEN_SHOOT),
                new SideSwitchShoot.NorthFlower(robot, state, Position.GARDEN_SHOOT),
                new SideSwitchShoot.NorthFlower(robot, state, Position.LOADING_SHOOT),

                new SideSwitchShoot.PartnerPreloads(robot, state, Position.LOADING_SHOOT),
                new SideSwitchShoot.PartnerPreloads(robot, state, Position.GARDEN_SHOOT),
                new SideSwitchShoot.PartnerPreloads(robot, state, Position.GARDEN_SHOOT),
                new SideSwitchShoot.PartnerPreloads(robot, state, Position.LOADING_SHOOT),

                new SideSwitchShoot.WestFlower(robot, state, Position.LOADING_SHOOT),
                new SideSwitchShoot.WestFlower(robot, state, Position.GARDEN_SHOOT),
                new SideSwitchShoot.WestFlower(robot, state, Position.GARDEN_SHOOT),
                new SideSwitchShoot.WestFlower(robot, state, Position.LOADING_SHOOT)};
    }
}
