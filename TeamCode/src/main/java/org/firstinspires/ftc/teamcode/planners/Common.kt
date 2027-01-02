package org.firstinspires.ftc.teamcode.planners

import com.pedropathing.paths.interpolator.Interpolator
import com.pedropathing.paths.curves.Curve
import org.firstinspires.ftc.teamcode.util.poses.PoseFactory
import com.rmsftc.utils.AllianceColor
import org.firstinspires.ftc.teamcode.util.math.MathUtils
import org.firstinspires.ftc.teamcode.util.poses.AlliancePose
import com.rmsftc.utils.math.Pose
import org.firstinspires.ftc.teamcode.util.shotcalc.TableShotCalc
import org.locationtech.jts.geom.Coordinate
import kotlin.math.*

fun init(color:AllianceColor) {
    Constants.StartPoses.init(color)
    Constants.IntakePoses.init(color)
    Constants.ShootPoses.init(color)
    Constants.PathPoses.init(color)
    Constants.UtilityPoses.init(color)
    Constants.ParkPoses.init(color)
}
fun fastInterpolationDegraded(endHeading: Double, change: Double, reverse: Boolean): Interpolator {
    var tangent = Interpolator.tangent
    if (reverse) tangent = tangent.reverse()
    return Interpolator.piecewise()
        .until(change, tangent)
        .until(1.0, Interpolator.constant(endHeading))
}

/** Shortest-arc heading blend: [startHeading] at fraction 0,
 * [endHeading] at fraction 1, clamped outside. Pure; tested. */
fun blendedHeadingAt(startHeading: Double, endHeading: Double, fraction: Double): Double {
    val f = fraction.coerceIn(0.0, 1.0)
    val delta = atan2(sin(endHeading - startHeading), cos(endHeading - startHeading))
    return startHeading + delta * f
}

/**
 * Heading after turning in place for "most" of the way from
 * [startHeading] to [flowerHeading] (2026-12-28, Shlok): the
 * intermediate heading that leaves exactly
 * Constants.Values.flowerTurnMostRemainingRad of the turn to finish
 * while driving into the flower. If the whole turn is already
 * within that remainder, returns [startHeading] (no in-place turn
 * needed; the drive blend finishes it). Pure; tested.
 */
fun flowerTurnMostHeading(startHeading: Double, flowerHeading: Double): Double {
    val delta = atan2(sin(flowerHeading - startHeading), cos(flowerHeading - startHeading))
    val remaining = Constants.Values.flowerTurnMostRemainingRad
    if (abs(delta) <= remaining) return startHeading
    return flowerHeading - sign(delta) * remaining
}

/**
 * Tangent heading until [blendStart] (path completion), then a smooth
 * shortest-arc blend to [endHeading] by [blendEnd], constant after.
 * Replaces the tangent-then-snap of fastInterpolationDegraded on the
 * Partner return legs (2026-12-28 speed cuts): the snap at t=0.8 left
 * the robot facing the corner if the follow timed out or heading
 * lagged, and the settle/turn after arrival paid for the swing.
 * Blending from t=0.5 arrives facing the shoot heading.
 */
@JvmOverloads
fun blendedTangentHeading(
    endHeading: Double,
    reverse: Boolean,
    blendStart: Double = Constants.Values.headingBlendStartTValue,
    blendEnd: Double = Constants.Values.headingBlendEndTValue
): Interpolator {
    return object : Interpolator {
        override fun isGeometric(): Boolean = true
        override fun interpolate(curve: Curve, t: Double): Double {
            val completion = curve.pathCompletion(t)
            fun tangentAt(tt: Double): Double {
                val d = curve.derivative(tt)
                val heading = if (d.magnitude() < 1e-9) endHeading else d.theta()
                return if (reverse) heading + Math.PI else heading
            }
            if (completion <= blendStart) return tangentAt(t)
            if (completion >= blendEnd) return endHeading
            val boundary = tangentAt(curve.parameter(blendStart))
            val local = (completion - blendStart) / (blendEnd - blendStart)
            return blendedHeadingAt(boundary, endHeading, local)
        }
    }
}

/**
 * Linear heading blend from [startHeading] to [endHeading], complete
 * by [blendEnd] path completion and constant after. Flower legs use
 * it to turn while driving instead of turn-in-place steps
 * (2026-12-28): outbound blends shoot heading -> flower heading
 * (arrives facing the flower for collection), short returns blend
 * flower heading -> shoot heading (arrives facing the hive).
 */
@JvmOverloads
fun linearHeadingBlend(
    startHeading: Double,
    endHeading: Double,
    blendEnd: Double = Constants.Values.flowerHeadingBlendEndTValue
): Interpolator {
    return object : Interpolator {
        override fun isGeometric(): Boolean = true
        override fun interpolate(curve: Curve, t: Double): Double {
            val completion = curve.pathCompletion(t)
            return blendedHeadingAt(startHeading, endHeading, completion / blendEnd)
        }
    }
}

fun fastInterpolation(pos1: Pose, pos2: Pose): Interpolator {
    return fastInterpolation(pos1, pos2, Constants.Values.fastInterpolationStartTValue, Constants.Values.fastInterpolationEndTValue)
}
fun fastInterpolation(pos1: Pose, pos2: Pose, startTValue: Double, endTValue: Double): Interpolator {
    var tangentHeading = atan2(pos2.y() - pos1.y(), pos2.x() - pos1.x())
    val startHeading = pos1.heading()
    val endHeading = pos2.heading()
    val headingError = atan2(
        sin(tangentHeading - startHeading),
        cos(tangentHeading - startHeading)
    )

    val reversed = abs(headingError) > Math.PI / 2
    var tangentInterpolator = Interpolator.tangent
    if (reversed) {
        tangentHeading -= Math.PI
        tangentInterpolator = tangentInterpolator.reverse()
    }
    return Interpolator.piecewise()
        .until(startTValue, tangentInterpolator)
        .until(endTValue, Interpolator.linear(tangentHeading, endHeading))
        .until(1.0, Interpolator.constant(endHeading))
}

// FLAGGED CHANGE: heading interpolator that follows the curve tangent,
// compared against the robot's heading at the start of the path: if the
// curve's initial tangent points more than 90 degrees away from
// [startHeading], the tangent segment is reversed so the robot drives
// backward instead of spinning 180 degrees. Completion fractions follow
// the existing Values (tangent until [startTValue], blended to the end
// heading by [endTValue], then constant), measured by arc length via
// Curve.pathCompletion, as in fastInterpolation.
//
// [forwardEndHeading] is the heading to end at when driving forward (the
// cardinal heading set in Field.transitPath from the final approach
// direction). When
// the path is reversed, it is ignored: the robot stays reversed and ends
// facing the reversed final tangent, so there is no spin at the end
// either. Set [keepReversedEndHeading] false when an exact destination
// heading is required, such as a park pose next to a wall.
//
// The reversal decision is made from the curve's INITIAL tangent
// (t = 0), not from whichever t the interpolator is first evaluated
// at — PathTracker evaluates it at t = 1.0 during construction, which
// used to latch the decision onto the final tangent. It must not be
// shared across paths: construct one interpolator per path.
@JvmOverloads
fun reversingTangent(
    startHeading: Double,
    forwardEndHeading: Double,
    startTValue: Double = Constants.Values.fastInterpolationStartTValue,
    endTValue: Double = Constants.Values.fastInterpolationEndTValue,
    keepReversedEndHeading: Boolean = true
): Interpolator {
    var reversed: Boolean? = null
    return object : Interpolator {
        override fun isGeometric(): Boolean = true

        override fun interpolate(curve: Curve, t: Double): Double {
            fun tangentAt(tt: Double): Double {
                val d = curve.derivative(tt)
                return if (d.magnitude() < 1e-9) startHeading else d.theta()
            }
            if (reversed == null) {
                // Decide from the INITIAL tangent (t = 0) explicitly. The
                // interpolator is evaluated at t = 1.0 during PathTracker
                // construction, so latching on tangentAt(t) would lock the
                // decision onto the FINAL tangent and flip the reversal
                // from central poses, where the initial and final tangents
                // disagree.
                reversed = abs(MathUtils.units.headingError(startHeading, tangentAt(0.0), MathUtils.AngleUnit.RADIANS, MathUtils.HeadingNormSettings.CENTERED_AT_ZERO)) > Math.PI / 2
            }
            fun facing(heading: Double): Double =
                if (reversed == true) MathUtils.units.normalizeHeading(heading + Math.PI, MathUtils.AngleUnit.RADIANS, MathUtils.HeadingNormSettings.POSITIVE) else MathUtils.units.normalizeHeading(heading, MathUtils.AngleUnit.RADIANS, MathUtils.HeadingNormSettings.POSITIVE)

            val completion = curve.pathCompletion(t)
            if (completion <= startTValue) return facing(tangentAt(t))
            val endTarget = if (reversed == true && keepReversedEndHeading) facing(tangentAt(1.0))
                else MathUtils.units.normalizeHeading(forwardEndHeading, MathUtils.AngleUnit.RADIANS, MathUtils.HeadingNormSettings.POSITIVE)
            if (completion >= endTValue) return endTarget
            val boundaryFacing = facing(tangentAt(curve.parameter(startTValue)))
            val local = (completion - startTValue) / (endTValue - startTValue)
            return MathUtils.units.normalizeHeading(boundaryFacing + MathUtils.units.headingError(endTarget, boundaryFacing, MathUtils.AngleUnit.RADIANS, MathUtils.HeadingNormSettings.CENTERED_AT_ZERO) * local, MathUtils.AngleUnit.RADIANS, MathUtils.HeadingNormSettings.POSITIVE)
        }
    }
}

/**
 * Which park target the autos drive to. Both sit in the loading zone,
 * UPPER clearly on its upper side and LOWER clearly on its lower side,
 * so the partner can take the other side. Selected in ConfigOpMode,
 * stored in OpModeStorage.parkPosition
 * (same responsibilities as alliance color / match mode).
 */
enum class ParkPosition { UPPER, LOWER }

/**
 * Single home for TeamCode's numeric constants and hardware device names
 * (draft, Phase 1: definitions
 * only). Every leaf is a `const val` unless flagged: poses stay `@JvmField
 * val`, computed values are plain `val`, shot tables are `val` lists, and
 * AprilTag clusters are `val intArrayOf`. Same numeric value with a different
 * meaning gets a separate leaf — never share one constant across meanings.
 *
 * Java access: `Constants.Intake.Deployer.DEPLOYED_POSITION`.
 *
 * References elsewhere still point at the old names — Phase 2 rewires them.
 * Nothing outside this file was touched by the move.
 */
object Constants {

    object Timings {
        const val gardenIntakeTimeMs = 700
        // No static flower collection dwell: the jiggle
        // (Values.flowerJiggle*) replaced it (2026-12-28).
        // Flower legs get timeouts so a robot wedged at the flower (deployer
        // disabled) cannot hang the whole auto on one follow/turn.
        const val flowerFollowTimeoutMs = 3500
        // Crossed west-flower segments (98.6-100.8 in curves: west
        // return to loading, loading-to-west outbound) need
        // 28.2-28.8 in/s average under flowerFollowTimeoutMs -- no
        // margin once accel/decel and the heading swing are counted,
        // so a timeout shoots from wherever the robot stopped. 5 s
        // drops that to 19.7-20.2 in/s. Short flower segments
        // (26.6-41.2 in, 7.6-11.8 in/s) stay at
        // flowerFollowTimeoutMs so a wedged robot still gives up fast.
        // Separate leaf from gardenIntakeTimeoutMs (same value,
        // different meaning).
        const val crossedFollowTimeoutMs = 5000
        // The longest crossed segments get 6 s: north-flower crossed
        // out/back (125.7/118.2 in, 33.8-35.9 in/s at 3.5 s, still
        // 23.6-25.1 in/s at crossedFollowTimeoutMs) and garden crossed
        // segments (loading-to-garden outbound 138.3 in,
        // garden-to-loading return 138.3 in, 27.7 in/s at
        // gardenIntakeTimeoutMs). 6 s drops those to 19.7-21.0 in/s
        // (north) and 23.1 in/s (garden). Plain garden segments
        // (60.1 in, 12.0 in/s) stay at gardenIntakeTimeoutMs.
        const val longCrossedFollowTimeoutMs = 6000
        const val flowerTurnTimeoutMs = 2500
        const val shootingTimeMs = 900
        const val upToSpeedShooterTimeoutTimeMs = 1500
        const val hiveLineupTimeoutTime = 10
        // Cut 10 -> 3 (2026-11-21): if no alliance tag is ever seen (wrong
        // alliance saved, camera pipeline, tag IDs), a 10 s wait burns a third
        // of auto before shooting blind anyway. Tags normally appear in <1 s.
        const val autoAlignTimeoutTime = 2
        const val gardenIntakeTimeoutMs = 5000
        const val hiveLineupExtraTimeSec = 2
        // Extra settle after lineup when the hive is already lined up
        // (fresh alliance tag seen before the lineup timeout, so the
        // scoring face is toward the robot): the full 2 s above is only
        // the blind/timeout path's position-settle guarantee. ShotCommand
        // still gates heading (3 deg / 150 ms dwell) after this.
        const val hiveLineupExtraTimeLinedUpSec = 0.25
    }

    object Values {
        // tvalues
        const val fastInterpolationStartTValue = 0.7
        const val fastInterpolationEndTValue = 0.9

        const val gardenIntakeConstantTValue = 0.8
        // Heading blend window on Partner return legs: tangent until
        // 0.5 completion, blended to the shoot heading by 0.95
        // (2026-12-28; was a snap at gardenIntakeConstantTValue 0.8).
        const val headingBlendStartTValue = 0.5
        const val headingBlendEndTValue = 0.95
        // Flower heading blend completes by this completion, so the
        // robot faces the flower before collection / the hive before
        // the shoot ending, with the last stretch constant-heading.
        // Cut 0.7 -> 0.5 (2026-12-28): north flower from loading is a
        // 180-degree blend over a short leg and the heading lagged the
        // target, arriving still turning. Completing the target at
        // halfway leaves the second half constant-heading for the
        // follower to catch up before contact; the dwell heading
        // gate (flowerHeadingGateToleranceRad) is the backstop.
        const val flowerHeadingBlendEndTValue = 0.5
        // Collection dwell does not start until the heading error to
        // the flower heading is within this band (radians, ~10 deg),
        // bounded by the follow timeout: a lagging 180 finishes
        // turning first instead of collecting sideways. No cost when
        // the blend already arrived.
        const val flowerHeadingGateToleranceRad = 0.1746
        // Completion-threshold follow end (garden return): stop the
        // follow at this completion IF also within
        // followEarlyEndDistanceIn of the end pose; settle absorbs
        // the tail crawl. Both gates, never completion alone.
        const val followEarlyEndCompletion = 0.95
        const val followEarlyEndDistanceIn = 6.0
        const val gardenIntakeMaxPowerSetChangeTValue = 0.7
        // drive powers
        const val gardenIntakeMaxPowerSetChangeNewPower = 0.5
        // Flower contact zone, in path completion: outbound at/after
        // flowerContactStartTValue and the dwell are "next to the
        // flower"; on the return the robot is clear of it after
        // flowerContactEndReturnTValue. The deployer is never
        // commanded to move inside the zone (2026-12-28, Shlok): it
        // is lowered before the outbound turn even starts and
        // lifted only after the return follow completes, so at the
        // flower it is fully lowered and stationary.
        const val flowerContactStartTValue = 0.85
        const val flowerContactEndReturnTValue = 0.15
        // Deployer servo travel allowance. Flower motion redesign
        // (2026-12-28, Shlok): no stationary servo wait -- the
        // deployer is commanded down as the in-place turn starts
        // (lowering during the turn / preceding motion, smooth, no
        // pause), so travel overlaps the turn-most + drive-in and
        // it is fully down long before flower contact; raised only
        // after the return drive + heading finish, back at the
        // shoot pose. This leaf remains the travel-time budget the
        // overlap must cover, and the contact-zone leaves above
        // still bound where it may move: never next to the flower.
        const val flowerDeployerServoTravelMs = 500
        // Turn in place for most of the heading change, leaving
        // this remainder (radians, 30 deg) to finish while driving
        // into the flower (2026-12-28, Shlok: face the heading,
        // then move while turning, smooth, no pause).
        const val flowerTurnMostRemainingRad = 0.5236
        // Turn-most EXIT gate (radians, 38 deg): wider than the
        // 30 deg remainder above by an 8 deg margin, so the turn
        // ends as soon as the heading is clearly inside the
        // remainder instead of only on overshoot past the exact
        // intermediate heading or on the 2.5 s timeout (review
        // finding 5, 2026-12-28). The intermediate hold heading
        // still leaves flowerTurnMostRemainingRad; only the exit
        // check uses this leaf.
        const val flowerTurnMostExitGateRad = 0.6632
        // Jiggle at the flower, starting right after driving in
        // finishes (2026-12-28, Shlok): heading oscillates
        // +/- this amplitude (radians, 30 deg), this many full
        // cycles (+, -, +, -, +, -), then back to the flower
        // heading, intake on and deployer down throughout. Each
        // swing advances when within flowerJiggleAdvanceToleranceRad
        // of its target or after its (distance-scaled) swing
        // timeout, so a wedged robot cannot hang the auto jiggling.
        const val flowerJiggleAmplitudeRad = 0.5236
        const val flowerJiggleCount = 3
        const val flowerJiggleSwingTimeoutMs = 700
        // Swing advance gate (radians, 15 deg; review finding 9,
        // 2026-12-28): a swing reverses once the heading is within
        // this of the +/-30 deg target (i.e. at least 15 deg from
        // center, half the intended amplitude) instead of waiting
        // for the 10 deg flower heading gate, which the 1.2 s bound
        // rarely let it reach -- most swings timed out mid-turn and
        // the achieved amplitude collapsed. Reversing at half
        // amplitude with turn momentum carries the heading further
        // toward the extreme, and the per-swing timeout is scaled
        // by swing distance (30 deg first/last/center swings get
        // half the time of the 60 deg extreme-to-extreme swings)
        // so the long swings get the time they need inside the
        // same flowerJiggleMaxMs bound.
        const val flowerJiggleAdvanceToleranceRad = 0.2618
        // Whole-jiggle bound (2026-12-28, Shlok): total jiggle time
        // never exceeds this, however slow the swings are. The
        // per-swing timeout scales down to fit the swing targets
        // inside it, and a hard deadline ends the jiggle at this
        // bound even mid-swing.
        const val flowerJiggleMaxMs = 1200
        // No partner-preload deployer timing: the deployer stays
        // stowed for the partner sweep (2026-12-29, Shlok); only
        // flower legs deploy the ramp.
    }

    object Hardware {
        // HardwareMap / robot-configuration device names: the single source
        // of truth for every production device. These strings must match the
        // names in the active robot configuration exactly (including the
        // capital A in ARDUCAM_NAME); production code, tuners, and the
        // Preflight Checker all read them from here. Names only -- motor
        // directions, servo positions, ticks, and pod offsets stay with
        // their subsystems. robotDev-only names (ledStrip, servoLeft,
        // servoRight, mainMotor) deliberately stay local to those OpModes.
        const val FRONT_LEFT_NAME = "frontLeft"
        const val BACK_LEFT_NAME = "backLeft"
        const val FRONT_RIGHT_NAME = "frontRight"
        const val BACK_RIGHT_NAME = "backRight"
        const val PINPOINT_NAME = "pinpoint"
        const val IMU_NAME = "imu"
        const val INTAKE_NAME = "intake"
        const val DEPLOYER_NAME = "deployer"
        const val TRANSFER_NAME = "transfer"
        const val MAIN_SHOOTER_NAME = "mainShooter"
        const val COUNTER_SHOOTER_NAME = "counterShooter"
        const val LIMELIGHT_NAME = "limelight"
        const val ARDUCAM_NAME = "Arducam"
        const val PRISM_NAME = "prism"
    }

    object StartPoses {
        @JvmField val gardenArea = red(pose(9.0, 25.0, 0.0))
        @JvmField val loadingArea = red(pose(9.0, 130.0, 0.0))
        @JvmField val visionAnchorGarden = red(pose(66.0, 27.0, 190.0))
        // Vision anchor on the loading shoot pose's x-line (58.75, the
        // hive-goal x): the drive from the loading shoot pose to here runs
        // straight south. y stays: the loading zone's y-range is unchanged.
        @JvmField val visionAnchorLoading = red(pose(58.75, 105.0, 142.0))

        fun init(color: AllianceColor) {
            gardenArea.setAllianceColor(color)
            loadingArea.setAllianceColor(color)
            visionAnchorLoading.setAllianceColor(color)
            visionAnchorGarden.setAllianceColor(color)
        }

    }

    object IntakePoses {
        @JvmField val gardenEnd = red(pose(6.0, 1.0, -90.0))
        @JvmField val gardenControl1 = red(pose(40.0, 50.0))
        // Flower intake poses: the robot center sits 1 in + half the robot
        // length (17.008 / 2 = 8.504, so 9.504 in) from the flower ring center,
        // facing the flower head-on - the ramp ends up under the pollen. West
        // ring center (2.54, 48), north ring center (48, 138.96) -- 2.54 in
        // from the north wall on the 141.5 field. Blue sides are auto-mirrored
        // (east / south flowers).
        // NOTE (141.5 migration): the 9.504 in derivation above does NOT
        // reproduce these two poses (north (44, 121) is 20.46 in south of
        // the ring center, not 9.504 in), so the poses' anchoring could not
        // be determined from the code and they are left unchanged -- open
        // question for Shlok whether the north pose should track the north
        // flower -2.5 in in y.
        @JvmField val westFlower = red(pose(16.044, 40.0, 180.0))
        @JvmField val northFlower = red(pose(44.0, 121.0, 90.0))

        fun init(color: AllianceColor) {
            gardenEnd.setAllianceColor(color)
            gardenControl1.setAllianceColor(color)
            westFlower.setAllianceColor(color)
            northFlower.setAllianceColor(color)
        }
    }

    object ShootPoses {
        // Garden heading = aim bearing to the untipped hive goal
        // (58.75, 60) from (40, 10): atan2(50, 18.75) = 69.4 deg
        // (was 65, review finding 4, 2026-12-28), so the approach
        // arrives already facing the aim instead of paying a
        // 4.4 deg align turn at every garden shot. Blue mirrors
        // point-wise (+180), which is also the blue aim bearing.
        @JvmField val garden = red(pose(40.0, 10.0, 69.4))
        // Loading shoot pose sits on the hive-goal x-line (58.75, the goals
        // share that x) so the shot is due south (heading -90); y = 120 is
        // the red loading zone's north edge (zone unchanged). -90 IS
        // the aim bearing from this pose (goal directly south), so
        // it stays: the review's 275.6 deg aim was measured at a
        // displaced early-stop pose, not at this pose.
        @JvmField val loading = red(pose(58.75, 115.0, -90.0))

        fun init(color: AllianceColor) {
            garden.setAllianceColor(color)
            loading.setAllianceColor(color)
        }
    }

    object PathPoses {
        // Path control points and intermediate poses for the planners, all in
        // red coordinates; blue sides are auto-mirrored, like the other pose
        // tables. Control points carry no heading (only x/y steer the curve).
        // Headings here go through pose() (degrees), never raw radians.
        // Flower approach / return controls:
        @JvmField val westFlowerFromGarden = red(pose(36.0, 36.0))
        @JvmField val westFlowerFromLoading = red(pose(50.0, 118.0))
        @JvmField val westFlowerReturn = red(pose(36.0, 30.0))
        // Well east of the corridor centre (70.75), so the curve
        // bows east and the 17x17 body clears the west hive base's
        // north-east corner on the red exit (and the east base's
        // north-west corner on the blue entry): body clearance
        // ~1.3 in red / ~2.7 in blue, sampled in
        // HiveBaseClearanceTest. The old centre control (76.75,
        // 70.75) overlapped the base by 3.4 in red / 2.9 in blue --
        // its centre line cleared, the body did not; TwoTip hit
        // the base on this leg (2026-12-29, x raised only).
        @JvmField val northFlowerFromGarden = red(pose(98.0, 70.75))
        // Loading-start preload approach: bows the curve south so
        // the rotating 17x17 body clears the north flower
        // (x 45..51, y 136.6..141.5) on the drive from the corner
        // start (9, 130, 0) to the loading shoot pose; the old
        // straight line clipped it. Body-to-flower clearance
        // ~5.9 in red / ~5.6 in blue (HiveBaseClearanceTest).
        @JvmField val loadingStartToShoot = red(pose(35.0, 115.0))
        // Short hop north from the loading shoot pose: 1 in west of the
        // west hive base's east edge (49.75), 6 in north of its north edge
        // (94) -- tracks the hive in x, y unchanged with the hive's y.
        @JvmField val northFlowerFromLoading = red(pose(48.75, 100.0))
        // Cross-field return controls (to the shoot poses):
        // West enough that the curve rounds the west hive base's
        // north-west corner with the whole body clear
        // (HiveBaseClearanceTest). The old control
        // (35, 125) overlapped the base by 2.5 in red / 1.5 in blue
        // even though its centre line stayed west of the base until
        // above it (2026-12-28).
        @JvmField val gardenToLoading = red(pose(35.0, 125.0))
        @JvmField val loadingToGarden = red(pose(50.0, 30.0))
        // Crossed flower returns: west flower up the west side then across
        // the top to the loading shoot pose (control x tracks the west
        // flower intake x, so the drive starts due north); north flower
        // down the west side to the garden shoot pose (control well west
        // of the hive so the curve rounds its north-west corner clear).
        @JvmField val westFlowerToLoading = red(pose(16.0, 118.0))
        @JvmField val northFlowerToGarden = red(pose(8.0, 84.0))
        // Garden intake outbound from the loading shoot pose: west across
        // the top, then down the west side to the garden intake end. The
        // control x tracks the west flower intake x; y keeps the curve
        // north of the hive base until it is west of it.
        @JvmField val gardenFromLoading = red(pose(25.0, 114.0))
        // Under-hive corridor waypoints for the tree auto's side switch: a
        // straight line between them passes under the west hive base
        // (x 43.75..49.75, y 50..94) with ~2 in of body clearance and stays west
        // of the x=70.75 midpoint. x tracks the hive base's east edge (10 in
        // east of it); y stays, 18 in clear of the base's south/north edges.
        // Used by SideSwitchCommand as a polyline (shoot pose -> these
        // two waypoints -> other shoot pose). The robot first turns in
        // place to the destination shoot heading, then follows a
        // reversing-tangent heading: the corridor tangent (driven
        // backward when it faces away from that heading), blended to
        // the end heading near the destination.
        @JvmField val underHiveSouth = red(pose(59.75, 32.0))
        @JvmField val underHiveNorth = red(pose(59.75, 112.0))
        // Partner-preload sweep: the alliance partner lays his 4 POLLEN in
        // one row at y = 70.75 and parks under the loading zone (no
        // parking spot assumed; our paths simply never touch the red
        // loading zone, x 0..12, y 96..120). Row: 2.8 in balls touching,
        // centres x = 1.4, 4.2, 7.0, 9.8 (west edge at the wall, east
        // edge x = 11.2) -- the same edge/centre convention as the old
        // north-tape row. Sweep starts at x = 20 (8.8 in east of the
        // row) and drives west to x = 0, intake leading; the robot
        // centre stops at x = 8.5 (half the 17.008 in length) so the
        // intake front edge reaches the wall, 1.4 in past the last
        // ball centre. The loading return starts due east from the
        // sweep end, then rises to the loading shoot pose.
        @JvmField val partnerApproach = red(pose(24.0, 104.0))
        @JvmField val partnerApproachFromGarden = red(pose(16.0, 56.0))
        @JvmField val partnerSweepStart = red(pose(20.0, 70.75, 180.0))
        @JvmField val partnerSweepMid = red(pose(14.25, 70.75))
        @JvmField val partnerSweepEnd = red(pose(9.2, 70.75, 180.0))
        @JvmField val partnerToLoading = red(pose(35.0, 112.0))

        fun init(color: AllianceColor) {
            westFlowerFromGarden.setAllianceColor(color)
            westFlowerFromLoading.setAllianceColor(color)
            westFlowerReturn.setAllianceColor(color)
            northFlowerFromGarden.setAllianceColor(color)
            loadingStartToShoot.setAllianceColor(color)
            northFlowerFromLoading.setAllianceColor(color)
            gardenToLoading.setAllianceColor(color)
            loadingToGarden.setAllianceColor(color)
            westFlowerToLoading.setAllianceColor(color)
            northFlowerToGarden.setAllianceColor(color)
            gardenFromLoading.setAllianceColor(color)
            underHiveSouth.setAllianceColor(color)
            underHiveNorth.setAllianceColor(color)
            partnerApproach.setAllianceColor(color)
            partnerApproachFromGarden.setAllianceColor(color)
            partnerSweepStart.setAllianceColor(color)
            partnerSweepMid.setAllianceColor(color)
            partnerSweepEnd.setAllianceColor(color)
            partnerToLoading.setAllianceColor(color)
        }
    }

    object UtilityPoses {
        @JvmField val cornerLoadingArea = red(pose(9.0, 130.0, 0.0)) //face away from driver
        @JvmField val cornerGardenArea = red(pose(9.0, 2.0, 0.0)) //face away from driver

        // Kept here (inside Constants.UtilityPoses) rather than at Constants
        // level: it is only used by isConfigured() below.
        private const val PLACEHOLDER_EPSILON = 1e-6

        @JvmStatic
        fun isCornerLoadingAreaConfigured(): Boolean = isConfigured(cornerLoadingArea)

        @JvmStatic
        fun isCornerGardenAreaConfigured(): Boolean = isConfigured(cornerGardenArea)

        @JvmStatic
        fun isConfigured(pose: Pose): Boolean {
            return !(abs(pose.x()) < PLACEHOLDER_EPSILON
                    && abs(pose.y()) < PLACEHOLDER_EPSILON
                    && abs(pose.heading()) < PLACEHOLDER_EPSILON)
        }

        fun init(color: AllianceColor) {
            cornerGardenArea.setAllianceColor(color)
            cornerLoadingArea.setAllianceColor(color)
        }
    }

    object ParkAutoStartPoses {
        // Park-auto test starts. x follows the hive-goal x-line (58.75 red /
        // 82.75 blue -- the goals share that x); y is wall-anchored.
        // redTippedStart was (32, 134): 10 in from the north wall, but on
        // the 141.5 field the 17 in body would overhang the wall
        // (134 + 8.5 = 142.5 > 141.5), so it keeps its 10 in wall distance
        // at y = 131.5. blueTippedStart mirrors it (32 in from the east
        // wall). blueUntippedStart's y = 130 is left as-is: its anchoring
        // (14 in from the north wall vs 46 in north of its goal) could not
        // be determined, and the pose still fits on the field.
        private val redUntippedStart = pose(58.75, 10.0, 0.0)
        private val redTippedStart = pose(32.0, 131.5, 0.0)
        private val blueUntippedStart = pose(82.75, 130.0, 180.0)
        private val blueTippedStart = pose(109.5, 10.0, 180.0)
        private val redDestination = pose(9.0, 104.0, 0.0)
        // Blue destination was (135, 38): 9 in from the east wall -- half
        // the robot width (8.5) + 0.5 in clearance. On the 141.5 field the
        // same wall distance is x = 132.5 (at 135 the body would overhang
        // the real east wall by 2 in); it is also the exact point-mirror of
        // the red destination's x (141.5 - 9). y stays 38, inside the blue
        // zone (21.5-45.5).
        private val blueDestination = pose(132.5, 38.0, 180.0)

        @JvmStatic fun redUntippedStart(): Pose = Pose.fromPedro(redUntippedStart)
        @JvmStatic fun redTippedStart(): Pose = Pose.fromPedro(redTippedStart)
        @JvmStatic fun blueUntippedStart(): Pose = Pose.fromPedro(blueUntippedStart)
        @JvmStatic fun blueTippedStart(): Pose = Pose.fromPedro(blueTippedStart)
        @JvmStatic fun destination(color: AllianceColor): Pose =
            if (color.isRed()) Pose.fromPedro(redDestination) else Pose.fromPedro(blueDestination)
    }

    object ParkPoses {
        // Park targets, red coordinates; blue mirrors point-wise (x/y)
        // with heading +180, like the other pose tables. The red loading
        // zone is x 0..12, y 96..120 (12x24), while the modelled body is
        // 17x17, so the whole body cannot literally fit inside the zone:
        // its 17 in width exceeds the zone's 12 in width at every heading.
        // Both targets instead sit clearly on their own side of the zone
        // with 1.5 in of clearance from the west wall, so the robot never
        // touches the wall and the partner can take the other side:
        // Upper centre (10, 111.5) puts the body at x 1.5..18.5,
        // y 103..120 (north edge flush with the zone top); Lower centre
        // (10, 90.5) puts it at x 1.5..18.5, y 82..99 (north edge 3 in
        // inside the zone bottom). Both overlap the zone, satisfying
        // PARK's at-least-partially-in wording; verified on robot
        // 2026-12-18. Heading 0 red (180
        // blue) is the existing park-target convention
        // (ParkAutoStartPoses.destination). Selected in ConfigOpMode,
        // stored in OpModeStorage.parkPosition.
        @JvmField val upper = red(pose(10.0, 111.5, 0.0))
        @JvmField val lower = red(pose(10.0, 90.5, 0.0))

        fun init(color: AllianceColor) {
            upper.setAllianceColor(color)
            lower.setAllianceColor(color)
        }

        /** The selected park target for the given alliance, explicitly
         * (not the global init color): ParkAuto selects its alliance
         * from its start pose, and Robot passes its own. */
        @JvmStatic
        fun poseFor(position: ParkPosition, color: AllianceColor): Pose =
            (if (position == ParkPosition.LOWER) lower else upper).forColor(color)
    }

    object FieldPoses {
        // Hive goals move with the hive bases: the bases shifted -1.25 in
        // in x (centre-based, 70.75 +/- 24) and did not move in y (50-94),
        // so the goal x values shift -1.25 and the y values stay.
        private val redTippedHiveGoal = pose(58.75, 72.0)
        private val redUntippedHiveGoal = pose(58.75, 60.0)
        private val blueTippedHiveGoal = mirrorPose(redTippedHiveGoal)
        private val blueUntippedHiveGoal = mirrorPose(redUntippedHiveGoal)

        @JvmStatic fun redTippedHiveGoal(): Pose = Pose.fromPedro(redTippedHiveGoal)
        @JvmStatic fun redUntippedHiveGoal(): Pose = Pose.fromPedro(redUntippedHiveGoal)
        @JvmStatic fun blueTippedHiveGoal(): Pose = Pose.fromPedro(blueTippedHiveGoal)
        @JvmStatic fun blueUntippedHiveGoal(): Pose = Pose.fromPedro(blueUntippedHiveGoal)
    }

    object FieldCoordinates {
        @JvmStatic fun redLoadingZone(): Array<Coordinate> = arrayOf(
            Coordinate(0.0, 120.0), Coordinate(12.0, 120.0), Coordinate(12.0, 96.0),
            Coordinate(0.0, 96.0), Coordinate(0.0, 120.0)
        )

        // Point-mirror of red (141.5-x, 141.5-y), matching the official field:
        // red is x 0-12, y 96-120 (12x24), so blue is x 129.5-141.5, y 21.5-45.5.
        @JvmStatic fun blueLoadingZone(): Array<Coordinate> = arrayOf(
            Coordinate(Field.SIZE_IN, 21.5), Coordinate(129.5, 21.5), Coordinate(129.5, 45.5),
            Coordinate(Field.SIZE_IN, 45.5), Coordinate(Field.SIZE_IN, 21.5)
        )

        @JvmStatic fun westHiveBase(): Array<Coordinate> = arrayOf(
            Coordinate(43.75, 50.0), Coordinate(49.75, 50.0), Coordinate(49.75, 94.0),
            Coordinate(43.75, 94.0), Coordinate(43.75, 50.0)
        )

        @JvmStatic fun eastHiveBase(): Array<Coordinate> = arrayOf(
            Coordinate(97.75, 94.0), Coordinate(91.75, 94.0), Coordinate(91.75, 50.0),
            Coordinate(97.75, 50.0), Coordinate(97.75, 94.0)
        )

        @JvmStatic fun westFlower(): Array<Coordinate> = arrayOf(
            Coordinate(0.0, 45.0), Coordinate(4.9, 45.0), Coordinate(4.9, 51.0),
            Coordinate(0.0, 51.0), Coordinate(0.0, 45.0)
        )

        @JvmStatic fun northFlower(): Array<Coordinate> = arrayOf(
            Coordinate(45.0, 136.6), Coordinate(51.0, 136.6), Coordinate(51.0, Field.SIZE_IN),
            Coordinate(45.0, Field.SIZE_IN), Coordinate(45.0, 136.6)
        )

        @JvmStatic fun eastFlower(): Array<Coordinate> = arrayOf(
            Coordinate(136.6, 93.0), Coordinate(Field.SIZE_IN, 93.0), Coordinate(Field.SIZE_IN, 99.0),
            Coordinate(136.6, 99.0), Coordinate(136.6, 93.0)
        )

        @JvmStatic fun southFlower(): Array<Coordinate> = arrayOf(
            Coordinate(93.0, 0.0), Coordinate(99.0, 0.0), Coordinate(99.0, 4.9),
            Coordinate(93.0, 4.9), Coordinate(93.0, 0.0)
        )
    }

    object Field {
        // Field size, inches: the real BIOBUZZ field is 141.5x141.5 (the
        // manual's 144 minus 1.25 in of boundary per side). Unifies
        // AStarPathfinder.FIELD_SIZE_IN (was 144.0) and the bare 144 /
        // 144.0 literals in Field.java.
        const val SIZE_IN = 141.5
        // From Field.TRANSIT_CLEARANCE_INCHES.
        const val TRANSIT_CLEARANCE_INCHES = 1.0

        object AStar {
            // From AStarPathfinder. The grid tiles the real field: 24 cells
            // per side, so each cell is SIZE_IN / 24 = 141.5 / 24 (~5.90 in),
            // not 6.0 in cells overhanging the field by 2.5 in.
            // Computed, so plain vals (not const vals). @JvmField so Java
            // call sites can use Constants.Field.AStar.CELLS_PER_SIDE etc.
            // directly instead of going through INSTANCE getters.
            const val CELLS_PER_SIDE = 24
            @JvmField val CELL_SIZE_IN = Field.SIZE_IN / CELLS_PER_SIDE
            const val EPSILON = 1e-9
            // Initial capacity of the open-set PriorityQueue.
            const val OPEN_SET_INITIAL_CAPACITY = 64
            @JvmField val DIAGONAL_COST = CELL_SIZE_IN * sqrt(2.0)
            @JvmField val SQRT2_MINUS_1 = sqrt(2.0) - 1.0
        }

        object Balls {
            // From Ball.POLLEN / Ball.NECTAR diameters (getDiameter()).
            const val POLLEN = 2.8
            const val NECTAR = 3.6
        }

        object AprilTags {
            // From BiobuzzAprilTags clusters (Cluster objects there); int
            // arrays here — Phase 2 reconciles the Cluster shape.
            // Official BIOBUZZ red 30-37, blue 38-45.
            // @JvmField so Java call sites can use them directly.
            @JvmField val RED_OPPOSITE = intArrayOf(30, 31, 32, 33)
            @JvmField val RED_AUDIENCE = intArrayOf(34, 35, 36, 37)
            @JvmField val BLUE_AUDIENCE = intArrayOf(38, 39, 40, 41)
            @JvmField val BLUE_OPPOSITE = intArrayOf(42, 43, 44, 45)
        }
    }

    object Intake {
        // From Intake.update(): FULL_POWER 1, LOW_POWER 0.7, REVERSE -0.5.
        // EJECTING is conditional in the source: -0.5 if the previous mode
        // was LOW_POWER, else -0.7. EJECT_POWER is the -0.7 branch.
        const val FULL_POWER = 1.0
        const val LOW_POWER = 1
        const val REVERSE_POWER = -0.7
        const val EJECT_POWER = -0.7
        // CachedMotor cache interval in the Intake constructor.
        const val CACHE_INTERVAL_S = 0.1

        object Deployer {
            // From Intake.DEPLOYER_* (public static double there — freezing
            // them here removes that mutability; nothing writes them today).
            const val GROUND_POSITION = 0.20313725590705872
            const val TRANSLATION_FACTOR = -0.1584313739836216
            const val DEPLOYED_POSITION = 0.22
            const val STOWED_POSITION = 0.6666666680574418
        }
    }

    object Transfer {
        // From Transfer: POLLEN_KICK_TIME_MS, CachedMotor interval, and the
        // per-mode powers in update().
        const val POLLEN_KICK_TIME_MS = 300.0
        const val CACHE_INTERVAL_S = 0.01
        const val KICK_ONE_POWER = 0.5
        const val SHOOT_ALL_POWER = 1
        const val PANIC_SHOOT_POWER = 1.0
        const val SLOW_POWER = 0.5
        const val REVERSE_EJECT_POWER = -0.7
        const val BLOCK_POWER = -0.05
    }

    object Shooter {
        object SmartFlywheel {
            // Single leaf for the 28 ticks/rev used by both motors
            // (Shooter MAIN_/COUNTER_ROLLER_PARAMS = Params(28, 1)) and by
            // ProjectileShotCalc.TICKS_PER_REV — ShotCalc references this
            // leaf, it does not get its own copy.
            const val TICKS_PER_REV = 28

            object Main {
                // From Shooter.mainConstants (DoubleFlywheelFullVelocityConstants).
                const val KP = 0.00545791
                const val KI = 0.00810202
                const val KD = 0.00245114
                const val KS = 0.144501
                const val KV = 0.00512021
                const val KA = 0.00584196
                const val TOLERANCE_TICKS_PER_SEC = 30.0
                const val INTEGRAL_LIMIT_TICKS = 30.8565
                const val NOMINAL_VOLTAGE = 12.0
            }

            object Counter {
                // From Shooter.counterConstants.
                const val KP = 0.00897372
                const val KI = 0.0308260
                const val KD = 0.00174155
                const val KS = 3.15347
                const val KV = 0.00487241
                const val KA = 0.00650123
                const val TOLERANCE_TICKS_PER_SEC = 30.0
                const val INTEGRAL_LIMIT_TICKS = 8.11004
                const val NOMINAL_VOLTAGE = 12.0
            }

            // Shooter.upToSpeed() enter tolerance: both wheels within
            // 40 ticks/s of target (raised from 20, review finding 7,
            // 2026-12-28: at 20 the gate flickered false for ~1 s
            // after aligning in sim). Hysteresis: once up to speed,
            // it stays up to speed until either wheel's error exceeds
            // the exit tolerance below, so measurement noise around
            // the enter band cannot drop the gate mid-feed. These
            // differ from the 30.0 controller tolerances above on
            // purpose: the controller tolerance is its at-target
            // band, this is the feed gate.
            const val UP_TO_SPEED_TOLERANCE_TICKS_PER_SEC = 40
            const val UP_TO_SPEED_EXIT_TOLERANCE_TICKS_PER_SEC = 60
            // DoubleFlywheelFullVelocityController's compensation
            // validity window [0.75 * nominal, 1.20 * nominal] =
            // [9.0, 14.4] V at 12 V: readings outside it are discarded
            // for nominal, so a fresh 14.5 V pack runs ~21% hot.
            // RESTORED 2027-01-01 at Shlok's direction (the 2026-12-29
            // clamp fix is reverted): the shot table was tuned with
            // the discard behaviour. Do not re-clamp without retuning.
            const val MIN_VALID_COMPENSATION_RATIO = 0.75
            const val MAX_VALID_COMPENSATION_RATIO = 1.20
            // CachedMotor power-change threshold (not a time interval,
            // despite the name): writes are skipped when |delta power|
            // is below this, unless the sign flips.
            const val MOTOR_CACHE_INTERVAL_S = 0.005
            // Breakaway floor (2026-12-28, raised 2026-12-29): while
            // a wheel is below this fraction of a nonzero velocity
            // target, motor power is full. The first floor, 0.65
            // below half target, still left the wheel stalled in
            // auto at normal battery voltage -- it only spun up on
            // a 14.5 V battery -- so breakaway torque at ~13 V
            // needs more than 0.65 power (8.5 V effective) against
            // this shooter's static friction, whatever the
            // controller asks for. Voltage compensation is not the
            // lever: nominal is 12.0 V, so at 13 V it scales
            // feedback by only 12/13 and feedforward volts by 1/13.
            // Full power until 85% of target is plain bang-bang
            // spin-up; the near controller takes over for the last
            // 15% (~110 ticks/sec at shot targets) so it can settle
            // without a full-power overshoot through the feed gate.
            // Target 0 never floors.
            const val BREAKAWAY_MIN_POWER = 1.0
            const val BREAKAWAY_UNTIL_FRACTION = 0.85
        }

        object ShotCalc {
            const val GRAVITY_IN_PER_S2 = 386.09
            const val LAUNCH_ANGLE_DEG = 64.0
            const val LAUNCH_HEIGHT_IN = 12.0
            const val GOAL_HEIGHT_IN = 59.55
            const val WHEEL_RADIUS_IN = 2.83
            const val COUNTER_ROLLER_RATIO = 0.9
        }

        object Table {
            // From TableShotCalc.shooterMap / counterRollerMap, same entries
            // in the same order. Source lists are static mutable ArrayLists;
            // these are read-only listOf — no mutation sites exist outside
            // TableShotCalc (only read by interpolate()), so nothing is lost.
            // Counter table is non-monotonic (940 at 40 in, 880 at 69.5 in)
            // and needs re-measuring — kept as-is.
            // Fully-qualified TableEntry: no new import was added to this file.
            // @JvmField so Java call sites can use them directly.
            @JvmField val shooterMap = listOf(
                TableShotCalc.TableEntry(36.9, 760.0),
                TableShotCalc.TableEntry(53.5, 780.0),
                TableShotCalc.TableEntry(59.6, 800.0),
                TableShotCalc.TableEntry(69.5, 880.0),
                TableShotCalc.TableEntry(72.5, 900.0)
            )
            @JvmField val counterRollerMap = listOf(
                TableShotCalc.TableEntry(30.0, 600.0),
                TableShotCalc.TableEntry(53.0, 680.0),
                TableShotCalc.TableEntry(60.0, 820.0),
                TableShotCalc.TableEntry(69.5, 840.0),
                TableShotCalc.TableEntry(72.5, 860.0)
            )
        }

        // Shoot-on-the-move tuning defaults. Live values are the
        // Dashboard Vars in util/shotcalc/SotmTuning.java (same pattern as
        // TeleOp.AutoFire: defaults here, live Var in Java); sweep them
        // live in the SOTM Tuning OpMode, then bake winners back here.
        object Sotm {
            // Fraction of robot velocity the ball effectively inherits
            // after drag; 1.0 = old exact-vector behavior, 0 = stationary
            // compensation. Top-team fits land 0.83-0.96; start 0.9.
            const val INHERITANCE_GAIN = 1.10
            // Feed command -> ball exit, transfer included. Release pose
            // is predicted this far ahead (was one loop dt). Measure by
            // slow-mo; 100-200 ms is typical.
            const val RELEASE_DELAY_SEC = 0.30
            // EMA weight on the newest velocity sample (1 = raw).
            const val VELOCITY_FILTER_ALPHA = 0.35
            // Below this filtered speed SOTM treats the robot as still.
            const val VELOCITY_DEADBAND_IN_PER_SEC = 2.0
            // Drive scale while auto-align/auto-fire is held.
            const val DRIVE_SPEED_CAP_WHILE_ALIGNING = 0.7
            // Auto-fire feed gate: max |heading rate|.
            const val HEADING_RATE_GATE_DEG_PER_SEC = 50.0
            // Shooter exit offset from robot center, robot frame
            // (forward/left, in). 0 until tape-measured; enables the
            // omega x r tangential velocity term.
            const val SHOOTER_OFFSET_FORWARD_IN = -3.8
            const val SHOOTER_OFFSET_LEFT_IN = 0.0
            // Turn-power feedforward per rad/s of aim-heading rate
            // (bearing rotation from translation), non-hold align path.
            // 0 = off until swept in the SOTM Tuning OpMode; the
            // omega*releaseDelay predicted-error lead is always on
            // with SOTM. (Replaced EFFECTIVE_WHEEL_RADIUS_IN: the
            // coupled solver scales table ticks by ratio, so no
            // ticks<->launch-speed radius conversion remains.)
            const val HEADING_RATE_FEEDFORWARD = 0.0
            // Coupled-solve feasibility cap: a moving shot needing
            // more than this multiple of the stationary wheel speed
            // is "do not shoot" (extreme closing speed at close
            // range solves mathematically at absurd wheel speeds).
            const val MAX_LAUNCH_SPEED_RATIO = 1.5
        }

        object Aimer {
            // From AutoAimerCalculator.calculateTurningPower(): gain 1.0 on
            // both branches, clamped to ±1.0.
            const val TURNING_POWER_GAIN = 1.0
            const val TURNING_POWER_MAX = 1.0
        }
    }

    object Drivetrain {
        // From DrivetrainCommands (source names POSITION_TOLERANCE,
        // HEADING_TOLERANCE, LINEAR_VELOCITY_TOLERANCE,
        // ANGULAR_VELOCITY_TOLERANCE — renamed here with units). These are
        // the TeamCode tolerances, NOT the vendored Pedro values, which stay
        // in pedro/Constants.java.
        const val POSITION_TOLERANCE_IN = 0.1
        const val HEADING_TOLERANCE_RAD = 0.007
        const val LINEAR_VELOCITY_TOLERANCE_IN_PER_SEC = 0.1
        const val ANGULAR_VELOCITY_TOLERANCE_RAD_PER_SEC = 0.1
    }

    object Vision {
        // Vision.java's numeric statics (DETECTOR_PIPELINE_INDEX,
        // MAX_RESULT_STALENESS_MS, MIN_HIVE_TAG_AREA,
        // HIVE_CLUSTER_AREA_MARGIN, and the ARDUCAM_* intrinsics /
        // resolution / detector class names) are NOT moved here: Vision.java
        // is @Config, so those are live Dashboard tunables, and freezing them
        // as const val would remove that tunability. They stay in Vision.java.
        //
        // Localization is deleted (2026-12-06): no CamTransform, no field
        // pose estimate, no reliability/ambiguity. Vision is ArduCam tags
        // (hive state, tag-seen, tx) plus the Limelight detector (balls).
    }

    object Tree {
        object Shoot {
            // From TreeShooterCommands. Heading/angular tolerances are kept
            // as degree primitives (const val); the source converts with
            // Math.toRadians at use — Phase 2 converts at the call site.
            // SHOOT_APPROACH_TIMEOUT_MS is a SEPARATE 10000 ms leaf from
            // Timings.gardenIntakeTimeoutMs (5000 ms): different meaning.
            const val SHOOT_SETTLE_MS = 1500.0
            // Bounded VISION-phase wait before the tree switches sides
            // (or feeds blind). Deliberately NOT
            // Timings.hiveLineupTimeoutTime (10 s, the plain legs'
            // lineup wait): the camera warmed up on the approach leg
            // and tags normally appear in <1 s, so 2 s here is ample,
            // and a 10 s wait after arriving at the wrong side puts
            // the switch decision so late that the park interrupt
            // cancels it -- the robot never switches. The settle phase
            // before VISION adds up to SHOOT_SETTLE_MS on top.
            // Cut 2000 -> 1500 (2026-12-28 speed cuts), then to 0
            // same day at Shlok's word: switch immediately. The
            // decision is made on the first VISION tick from the
            // latest result; camera warmed on approach and through
            // the settle phase, so no lineup wait is paid at all.
            // Kept as a leaf so budgets include it honestly.
            const val VISION_WAIT_MS = 0.0
            // Bounded grace on the VISION decision ONLY while the
            // ArduCam is still "warming" (resumed, no post-resume
            // frame processed yet). The tag rule reads the latest
            // result, which is empty until the first frame lands,
            // so deciding then always switched (~5.6 s) on a late
            // resume. A streaming camera pays nothing (review
            // finding 13, 2026-12-28). Not in the switch budget: it
            // is spent before the budget check reads time remaining.
            const val VISION_WARMING_GRACE_MS = 500.0
            const val SETTLE_DWELL_MS = 150.0
            const val POSITION_TOLERANCE_IN = 2.0
            const val HEADING_TOLERANCE_DEG = 3.0
            const val LINEAR_SPEED_TOLERANCE_IN_PER_SEC = 2.0
            const val ANGULAR_SPEED_TOLERANCE_DEG_PER_SEC = 5.0
            const val SHOOT_APPROACH_TIMEOUT_MS = 10000.0
            // Garden-intake return timeout in the tree leg. Cut
            // 10000 (SHOOT_APPROACH) -> 6000 (2026-12-28), matching
            // the plain delegate's longCrossedFollowTimeoutMs bound
            // for the 138.3 in return: a slow return no longer burns
            // 10 s before settle/vision. Preload approach and
            // recovery keep SHOOT_APPROACH_TIMEOUT_MS.
            const val GARDEN_RETURN_TIMEOUT_MS = 6000.0
            // Conservative approach speed for budgeting the one
            // recovery drive back to the shoot pose when an approach
            // leg times out short of it (past the 7 in switch
            // tolerance, no tag): recovery + switch + feed + park
            // must all fit, else the batch blind-feeds as before.
            const val RECOVERY_SPEED_IN_PER_SEC = 25.0
        }

        object SideSwitch {
            // From TreeShooterCommands.
            const val SWITCH_POSITION_TOLERANCE_IN = 7.0
            const val SWITCH_TRAVERSE_TIMEOUT_MS = 10000.0
            // Measured turn-in + corridor + turn-out in the sim plant
            // (4.5-4.7 s both directions, 2026-12-20). The VISION phase
            // only starts a side switch when this plus the post-switch
            // vision wait, the feed, and the park drive from the other
            // side all fit in the time remaining; otherwise it feeds
            // blind from the current side instead of turning toward a
            // switch the park interrupt would cancel mid-corridor.
            const val CORRIDOR_BUDGET_MS = 4700.0
        }

        // Conservative no-tag leg durations for GardenSolo's time
        // budget: a leg is only started when its budget plus the park
        // estimate fits in the time remaining, so the cycle parks
        // directly instead of repositioning toward a leg it cannot
        // finish (2026-12-20: reposition at 8.7 s remaining toward a
        // north-flower leg, park interrupt 4.5 s later). Budgets
        // include both 2 s vision waits and a possible side switch;
        // with tags seen legs run several seconds faster, so these
        // err toward parking early. Garden/preload/reposition are
        // measured in the sim plant; the rest are estimates to tune
        // from match logs.
        object LegBudgetSec {
            const val SHOOT_PRELOADS = 5.5
            const val GARDEN_TO_LOADING = 15.5
            const val NORTH_FLOWER = 9.0
            const val LOADING_TO_GARDEN = 15.0
            const val WEST_FLOWER = 16.0
            const val GARDEN = 15.0
            const val WEST_FLOWER_TO_GARDEN = 16.0
            const val REPOSITION = 4.7
        }
    }

    object Lights {
        const val STRIP_12_LEDS = 12
        const val STRIP_6_LEDS = 6

        object Events {
            // From Lights event methods: blink/pulse period, primary-color
            // on-time (blink only), and the playEventAnimation duration.
            // Same numbers in different events are SEPARATE leaves.
            const val REZERO_PERIOD_MS = 300
            const val REZERO_ON_TIME_MS = 150
            const val REZERO_DURATION_MS = 600
            const val INTAKE_ON_PERIOD_MS = 600
            const val INTAKE_ON_DURATION_MS = 600
            const val INTAKE_OFF_PERIOD_MS = 400
            const val INTAKE_OFF_ON_TIME_MS = 200
            const val INTAKE_OFF_DURATION_MS = 400
            const val DEPLOYER_TOGGLE_PERIOD_MS = 300
            const val DEPLOYER_TOGGLE_ON_TIME_MS = 150
            const val DEPLOYER_TOGGLE_DURATION_MS = 600
            const val EJECT_START_PERIOD_MS = 200
            const val EJECT_START_ON_TIME_MS = 100
            const val EJECT_START_DURATION_MS = 1000
            const val SHOOT_START_PERIOD_MS = 100
            const val SHOOT_START_DURATION_MS = 800
            const val REVERSE_OUTTAKE_PERIOD_MS = 200
            const val REVERSE_OUTTAKE_ON_TIME_MS = 100
            const val REVERSE_OUTTAKE_DURATION_MS = 1000
            const val PANIC_START_PERIOD_MS = 400
            const val PANIC_START_DURATION_MS = 1500
            const val PARK_START_DIM_FACTOR = 4.0f
            const val PARK_START_SPEED = 0.4f
            const val PARK_START_PERIOD_MS = 1000
            const val PARK_START_DURATION_MS = 1000
        }

        object TransferDisplay {
            // From Lights.ballColorAnimation / shootReadyAnimation (period
            // 500 each) and the 1.4 dim factor in displayTransferColor().
            const val BALL_COLOR_PERIOD_MS = 500
            const val SHOOT_READY_PERIOD_MS = 500
            const val DIM_FACTOR = 1.4
        }

        object TeamSine {
            // Shared by the team-color / alliance-color / park sine waves
            // (Lights.teamColorAnimation, displayAllianceColor, onParkStart
            // all use dim 4.0, speed 0.4, period 1000).
            const val DIM_FACTOR = 4.0f
            const val SPEED = 0.4f
            const val PERIOD_MS = 1000
        }

        object Blinkin {
            // Shared servo-pulse values from both Blinkin drivers
            // (FtcBlinkinLedDriver SERVO_PULSE_MIN/MAX_US + NORMAL_PULSE_BASE_US,
            // RevBlinkinLedDriver @ServoType bounds + PATTERN_OFFSET 10).
            const val SERVO_PULSE_MIN_US = 500
            const val SERVO_PULSE_MAX_US = 2500
            const val NORMAL_PULSE_BASE_US = 1005
            const val PATTERN_STEP_US = 10
            // RevBlinkinLedDriver.PULSE_WIDTH_INCREMENTOR, as declared
            // (servo-position units; 0.0005 per step). Its computed
            // BASE_SERVO_POSITION (505 * incrementor) stays driver-local.
            const val PULSE_WIDTH_INCREMENTOR = 0.0005
            // FtcBlinkinLedDriver.DEFAULT_FRAME_DURATION_MS (that driver only).
            const val DEFAULT_FRAME_DURATION_MS = 25
        }
    }

    object Robot {
        object Battery {
            // From Robot: low-power threshold/tolerance, and the 300 ms
            // cached-voltage refresh (cur - lastBatteryTime < 300).
            const val LOW_POWER_VOLTAGE_THRESHOLD = 11.0
            const val LOW_POWER_VOLTAGE_TOLERANCE = 0.25
            const val CACHE_MS = 300
        }

        object AutoPark {
            // Automatic parking starts when the time remaining reaches the
            // estimated park-path travel time plus this safety margin. The
            // estimate is refreshed at most twice per second, and only in
            // the final ESTIMATE_WINDOW_SEC, so A* does not run every loop.
            const val SAFETY_SEC = 0.7
            const val ESTIMATE_WINDOW_SEC = 12.0
            const val ESTIMATE_REFRESH_SEC = 0.5
            // Used only when the park path or its estimate cannot be
            // generated; this was the old fixed automatic-park window.
            const val FALLBACK_START_TIME_REMAINING_SEC = 5.0
        }

        object Park {
            const val CLEARANCE_TIMEOUT_MS = 3500.0
            const val ALIGN_TIMEOUT_MS = 2500.0
            const val SETTLE_DWELL_MS = 150.0
            const val LINEAR_SPEED_TOLERANCE_IN_PER_SEC = 2.0
            const val ANGULAR_SPEED_TOLERANCE_DEG_PER_SEC = 5.0
            // One shared leaf replacing the 9 PARK_RETRY_INTERVAL_SEC
            // declarations (8 autos + MainTeleOp), all 0.5 s.
            const val RETRY_INTERVAL_SEC = 0.5
            // Arrival at the selected park pose, not merely overlapping
            // the loading zone: overlap starts as soon as any part of the
            // 17 in body crosses the zone edge, long before the centre
            // reaches the target. Half an inch / five degrees is well
            // inside the follower's own 0.1 in end constraint once it
            // settles, while still tolerating normal hold correction.
            const val ARRIVAL_POSITION_TOLERANCE_IN = 0.5
            const val ARRIVAL_HEADING_TOLERANCE_DEG = 5.0
            // After the park settles, the leave off the wall gets this
            // long to finish before the auto ends anyway. The leave move
            // is only ~3.5 in (park edge 1.5 in from the wall, touch
            // margin 5 in), so this is generous; it exists so a stalled
            // leave cannot hold the OpMode open past its usefulness.
            // The match clock still ends the OpMode first if it expires.
            const val LEAVE_AFTER_PARK_TIMEOUT_SEC = 4.0
        }

        object Drive {
            // From Robot.update(): drivePowers.scale(0.7) and the
            // auto-align dampening. NOTE: the source scales by 0.7 in BOTH
            // branches (!isBatteryLowPower ? 0.7 : 0.7) — the low-power
            // branch does nothing (inventory discrepancy #6); kept as-is.
            // INPUT_DEADBAND is the 0.1 in hasInput(DriveVector, 0.1).
            const val SCALE = 0.7
            const val INPUT_DEADBAND = 0.1
            const val AUTO_ALIGN_DAMPENING = 1.0
        }

        object Lights {
            // From Robot.update(): flash red at <= 7 s remaining; the
            // one-minute window is 58-61 s remaining.
            const val FLASH_RED_SECONDS_REMAINING = 7.0
            const val ONE_MINUTE_WINDOW_START_SEC = 58
            const val ONE_MINUTE_WINDOW_END_SEC = 61
        }
    }

    object TeleOp {
        object Controls {
            // From Controls.kt: right/left trigger >= 0.5 (both sites).
            const val TRIGGER_THRESHOLD = 0.5
        }

        object AutoFire {
            // Default/min/max of MainTeleOp's Dashboard Var<Double>
            // AUTO_FIRE_HEADING_TOLERANCE_DEGREES (doubleVar(..., 3.0, 0.0,
            // 180.0)). The live Var itself stays in MainTeleOp — only its
            // numeric args are recorded here; Phase 2 may wire the Var's
            // constructor to these leaves.
            const val HEADING_TOLERANCE_DEG_DEFAULT = 3.0
            const val MIN = 0.0
            const val MAX = 180.0
        }

        // Live driver trims (DriverTrims, wired in MainTeleOp): one press
        // steps the trim, clamped so a held/mashed button cannot dial in a
        // wild offset mid-match.
        object Trims {
            const val SPEED_STEP_PERCENT = 2
            const val SPEED_MAX_PERCENT = 100
            const val HEADING_STEP_DEG = 1
            const val HEADING_MAX_DEG = 10
        }

        // MainTeleOp stop with at most this much of the 2:00 TeleOp timer
        // left (timer starts at START) ends the match: OpModeStorage.endMatch
        // resets alliance to RED and pose to the garden start. An earlier stop
        // (wrong TeleOp INIT'd, crash/disconnect restart) keeps the alliance
        // and saves the pose so the re-INIT resumes the match; a stop before
        // START changes nothing. Covers a START pressed late by this much.
        const val END_MATCH_WINDOW_SEC = 10.0
    }

    /**
     * Overflow for constants that cannot be easily classified into a
     * subsystem above. Timing-like values go here; other values go in
     * AutoValues. Prefer a subsystem home when one fits — this object is a
     * last resort, not a dumping ground. Currently empty: nothing found
     * during the move needed it.
     */
    object AutoTimings

    /**
     * Overflow for constants that cannot be easily classified into a
     * subsystem above. See AutoTimings. Currently empty: nothing found
     * during the move needed it.
     */
    object AutoValues
}

private fun alliance(red: Pose, blu: Pose): AlliancePose {
    return AlliancePose(red, blu, AllianceColor.RED)
}

private fun pose(x: Double, y: Double, heading: Double): Pose {
    return PoseFactory.deg(x, y, heading)
}
private fun pose(x: Double, y: Double): Pose {
    return PoseFactory.of(x, y)
}
private fun pose(): Pose{return pose(0.0,0.0,0.0)}


private val mirrorFactory = PoseFactory({pose -> PoseFactory.of(Constants.Field.SIZE_IN - pose.x(), Constants.Field.SIZE_IN - pose.y(),
    MathUtils.units.normalizeHeading(pose.heading() + PI, MathUtils.AngleUnit.RADIANS, MathUtils.HeadingNormSettings.POSITIVE))})
private fun mirrorPose(red: Pose) = mirrorFactory.create(red)


private fun red(red: Pose): AlliancePose {
    return AlliancePose(red, mirrorPose(red), AllianceColor.RED)
}
