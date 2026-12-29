package org.firstinspires.ftc.teamcode.util.game;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.Curve;
import com.pedropathing.paths.curves.CompoundCurve;
import com.pedropathing.paths.curves.bezier.BezierCurve;

import org.firstinspires.ftc.teamcode.util.math.MathUtils;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

/**
 * Port of v1 {@code library.IntakeBallPath} from the {@code old} branch
 * (Shlok, 2026-12-23: "port it as is"), adapted only where the current
 * codebase forces it:
 *
 * <ul>
 *   <li>Input is {@link BallDetection} (current Vision API) instead of
 *   raw {@code LLResultTypes.DetectorResult}; lens height / mount angle
 *   come from {@link Config} because current Vision has no such
 *   getters. A zero lens height disables ty ranging; area ranging
 *   also requires a measured positive scale.</li>
 *   <li>Pedro 3.0.2 has no PathBuilder/PathChain: the curve-through
 *   branch is {@code Paths.through(...).tangent()}, the adaptive-handle
 *   branch is explicit cubic segments in one {@link CompoundCurve}.
 *   Both are a single {@link Path}, tangent heading throughout, so the
 *   follower brakes once at the final ball.</li>
 *   <li>Lateral sign: tx &gt; 0 is camera-right and current
 *   {@link MathUtils#offsetPoseInRobotFrame} lateral &gt; 0 is
 *   robot-left, so lateral = -forward * tan(tx). (v1's frame transform
 *   went through the old FTC coordinate system; this is the one sign
 *   that had to change for the path to aim at the ball instead of its
 *   mirror.)</li>
 * </ul>
 *
 * <p>Defaults are conservative bench-test limits, not measured robot
 * calibration: one ball, 2–12 in forward, at most 3 in lateral.
 * Planning is locked until {@link Config#distanceCalibrated} is confirmed.
 * Measure the camera mount or area-distance scale before unlocking;
 * an estimated or artificially reduced scale is not a safety limit.
 *
 * <p>Selection is v1's: score every candidate (confidence, area,
 * lateral penalty), dedupe within {@code mergeDistanceInches}, then a
 * forward-ordered DP picks the sequence of up to {@code numBalls}
 * balls with the best quality minus turn/gap penalties — the path
 * that gets the most balls, not a single target.
 */
public final class IntakeBallPath {

    /** Bench-test defaults, dashboard-overridable via BallFollowTestOpMode. */
    public static final class Config {
        public boolean distanceCalibrated = false;
        /** 0 = unmeasured. Set to distanceInches * sqrt(areaPercent / 100). */
        public double areaDistanceScale = 0.0;
        public double minConfidence = 0.70;
        /** Fraction of frame: 0.0001 = 0.01 percent, not 1 percent. */
        public double minTargetArea = 0.0001;
        public double minForwardDistanceInches = 2.0;
        public double maxForwardDistanceInches = 12.0;
        public double maxLateralOffsetInches = 3.0;
        public double mergeDistanceInches = 2.5;
        public double curveThroughMaxTurnRadians = Math.toRadians(70);
        public double curveThroughMaxSpacingRatio = 1.8;
        public double adaptiveHandleFraction = 1.0 / 3.0;
        public double scoreConfidenceWeight = 0.45;
        public double scoreAreaWeight = 0.35;
        public double scoreLateralWeight = 0.20;
        public double scoreTurnWeight = 0.90;
        public double scoreGapWeight = 0.04;
        /** Balls to collect in one path. Conservative bench default: one. */
        public int numBalls = 1;
        /** Lens height above floor, inches. 0 = unmeasured, area fallback only. */
        public double lensHeightInches = 0.0;
        /** Mount angle degrees, v1 sign convention. 0 = unmeasured. */
        public double mountAngleDegrees = 0.0;
    }

    public static final class Diagnostics {
        public String status = "Waiting for detections";
        public int candidateCount;
    }

    /** A planned path plus the ball poses it visits, in order. */
    public static final class Result {
        public final Path path;
        public final List<Pose> ballPoses;
        public final Pose endPose;

        Result(Path path, List<Pose> ballPoses) {
            this.path = path;
            this.ballPoses = ballPoses;
            this.endPose = ballPoses.get(ballPoses.size() - 1);
        }
    }

    static final class DetectionCandidate {
        final Pose fieldPose;
        final double forwardDistance;
        /** Robot-frame lateral, + = left. */
        final double lateralOffset;
        final double qualityScore;

        DetectionCandidate(Pose fieldPose, double forwardDistance,
                           double lateralOffset, double qualityScore) {
            this.fieldPose = fieldPose;
            this.forwardDistance = forwardDistance;
            this.lateralOffset = lateralOffset;
            this.qualityScore = qualityScore;
        }
    }

    private IntakeBallPath() {
    }

    /**
     * Plan one path through up to {@code config.numBalls} detected
     * balls, or null when no detection survives the gates. Detections
     * must already be filtered to the target class by the caller.
     */
    public static Result generate(Pose robotPose, List<BallDetection> detections,
                                  Config config) {
        return generate(robotPose, detections, config, new Diagnostics());
    }

    public static Result generate(Pose robotPose, List<BallDetection> detections,
                                  Config config, Diagnostics diagnostics) {
        requireFiniteConfig(config);
        diagnostics.candidateCount = 0;
        diagnostics.status = "No detections";
        if (!config.distanceCalibrated) {
            diagnostics.status = "Calibration required: driving locked";
            return null;
        }
        if (robotPose == null || detections == null || detections.isEmpty()
                || config.numBalls <= 0) {
            if (robotPose == null) diagnostics.status = "Robot pose unavailable";
            if (config.numBalls <= 0) diagnostics.status = "Ball count must be positive";
            return null;
        }
        List<DetectionCandidate> candidates = buildCandidates(robotPose, detections, config, diagnostics);
        if (candidates.isEmpty()) {
            return null;
        }
        List<DetectionCandidate> selected = selectBestSequence(candidates, Math.min(config.numBalls, candidates.size()), config);
        if (selected.isEmpty()) {
            diagnostics.status = "No forward-ordered ball sequence";
            return null;
        }
        Path path = buildSmoothPath(robotPose, selected, config);
        if (path == null) {
            diagnostics.status = "No nonzero path segments";
            return null;
        }
        List<Pose> ballPoses = new ArrayList<>();
        for (DetectionCandidate c : selected) ballPoses.add(c.fieldPose);
        diagnostics.status = "Planned balls: " + ballPoses.size();
        return new Result(path, ballPoses);
    }

    /**
     * Every gate compares with {@code <} or {@code >}, which is false for
     * NaN, so a non-finite threshold would silently pass every detection.
     */
    private static void requireFiniteConfig(Config config) {
        if (config == null) throw new IllegalArgumentException("IntakeBallPath config is null");
        double[] values = {
                config.areaDistanceScale, config.minConfidence, config.minTargetArea,
                config.minForwardDistanceInches, config.maxForwardDistanceInches,
                config.maxLateralOffsetInches, config.mergeDistanceInches,
                config.curveThroughMaxTurnRadians, config.curveThroughMaxSpacingRatio,
                config.adaptiveHandleFraction, config.scoreConfidenceWeight,
                config.scoreAreaWeight, config.scoreLateralWeight, config.scoreTurnWeight,
                config.scoreGapWeight, config.lensHeightInches, config.mountAngleDegrees};
        for (double value : values) {
            if (!Double.isFinite(value)) {
                throw new IllegalArgumentException("IntakeBallPath config values must be finite");
            }
        }
    }

    static List<DetectionCandidate> buildCandidates(
            Pose robotPose, List<BallDetection> detections, Config config) {
        return buildCandidates(robotPose, detections, config, new Diagnostics());
    }

    private static List<DetectionCandidate> buildCandidates(
            Pose robotPose, List<BallDetection> detections, Config config, Diagnostics diagnostics) {
        List<DetectionCandidate> candidates = new ArrayList<>();
        for (BallDetection d : detections) {
            DetectionCandidate candidate = toCandidate(robotPose, d, config, diagnostics);
            if (candidate != null) candidates.add(candidate);
        }
        candidates.sort(Comparator.comparingDouble(
                (DetectionCandidate c) -> c.qualityScore).reversed());

        List<DetectionCandidate> deduped = new ArrayList<>();
        for (DetectionCandidate candidate : candidates) {
            boolean duplicate = false;
            for (DetectionCandidate existing : deduped) {
                if (MathUtils.distance(candidate.forwardDistance, candidate.lateralOffset,
                        existing.forwardDistance, existing.lateralOffset)
                        < config.mergeDistanceInches) {
                    duplicate = true;
                    break;
                }
            }
            if (!duplicate) deduped.add(candidate);
        }
        deduped.sort(Comparator.comparingDouble(c -> c.forwardDistance));
        diagnostics.candidateCount = deduped.size();
        if (!deduped.isEmpty()) diagnostics.status = "Candidates accepted: " + deduped.size();
        return deduped;
    }

    private static DetectionCandidate toCandidate(
            Pose robotPose, BallDetection detection, Config config, Diagnostics diagnostics) {
        if (detection == null
                || !Double.isFinite(detection.confidencePercent)
                || !Double.isFinite(detection.targetAreaPercent)
                || !Double.isFinite(detection.targetXDegrees)
                || !Double.isFinite(detection.targetYDegrees)) {
            diagnostics.status = "Null or nonfinite detection";
            return null;
        }
        double confidence = detection.confidencePercent / 100.0;
        double area = detection.targetAreaPercent / 100.0;
        if (confidence < 0 || confidence > 1 || area <= 0 || area > 1) {
            diagnostics.status = "Detection confidence/area outside valid percent range";
            return null;
        }
        if (confidence < config.minConfidence) {
            diagnostics.status = String.format(Locale.US, "Confidence %.3f below %.3f",
                    confidence, config.minConfidence);
            return null;
        }
        if (area < config.minTargetArea) {
            diagnostics.status = String.format(Locale.US, "Area %.5f%% below %.5f%%",
                    detection.targetAreaPercent, config.minTargetArea * 100.0);
            return null;
        }

        double forwardDistance = estimateForwardDistanceInches(
                detection.targetYDegrees, area, config);
        if (!Double.isFinite(forwardDistance)
                || forwardDistance < config.minForwardDistanceInches
                || forwardDistance > config.maxForwardDistanceInches) {
            diagnostics.status = String.format(Locale.US,
                    "Forward %.2f in outside [%.2f, %.2f]; check calibration",
                    forwardDistance, config.minForwardDistanceInches,
                    config.maxForwardDistanceInches);
            return null;
        }

        // tx > 0 = ball to camera's right; robot-frame lateral + = left.
        double lateralOffset = -forwardDistance
                * Math.tan(Math.toRadians(detection.targetXDegrees));
        if (!Double.isFinite(lateralOffset)
                || Math.abs(lateralOffset) > config.maxLateralOffsetInches) {
            diagnostics.status = String.format(Locale.US, "Lateral %.2f in exceeds +/-%.2f",
                    lateralOffset, config.maxLateralOffsetInches);
            return null;
        }

        Pose fieldPose = MathUtils.offsetPoseInRobotFrame(
                robotPose, forwardDistance, lateralOffset);
        return new DetectionCandidate(fieldPose, forwardDistance, lateralOffset,
                scoreCandidate(confidence, area, lateralOffset, config));
    }

    /** Ranging preview for calibration telemetry; NaN means no usable calibration. */
    public static double estimateForwardDistanceInches(
            double targetYDegrees, double normalizedArea, Config config) {
        double heightDelta = Ball.POLLEN.getRadius() - config.lensHeightInches;
        double angleRadians = Math.toRadians(config.mountAngleDegrees + targetYDegrees);
        double tangent = Math.tan(angleRadians);

        if (config.lensHeightInches > 0
                && Math.abs(heightDelta) > MathUtils.EPSILON
                && Math.abs(tangent) > MathUtils.EPSILON) {
            double tyDistance = heightDelta / tangent;
            if (Double.isFinite(tyDistance) && tyDistance > 0) {
                return tyDistance;
            }
        }
        if (Double.isFinite(config.areaDistanceScale) && config.areaDistanceScale > 0
                && Double.isFinite(normalizedArea) && normalizedArea > 0) {
            return config.areaDistanceScale / Math.sqrt(normalizedArea);
        }
        return Double.NaN;
    }

    private static double scoreCandidate(
            double confidence, double area, double lateralOffset, Config config) {
        double lateralPenalty = Math.min(
                Math.abs(lateralOffset) / config.maxLateralOffsetInches, 1.0);
        return config.scoreConfidenceWeight * confidence
                + config.scoreAreaWeight * Math.min(area, 1.0)
                - config.scoreLateralWeight * lateralPenalty;
    }

    /** v1 forward-ordered DP: best sequence of exactly desiredCount, else best single. */
    static List<DetectionCandidate> selectBestSequence(
            List<DetectionCandidate> candidates, int desiredCount, Config config) {
        if (desiredCount <= 0 || candidates.isEmpty()) return new ArrayList<>();

        int candidateCount = candidates.size();
        double[][] bestScores = new double[desiredCount + 1][candidateCount];
        double[][] arrivalHeadings = new double[desiredCount + 1][candidateCount];
        int[][] previousIndices = new int[desiredCount + 1][candidateCount];

        for (int len = 0; len <= desiredCount; len++) {
            for (int i = 0; i < candidateCount; i++) {
                bestScores[len][i] = Double.NEGATIVE_INFINITY;
                previousIndices[len][i] = -1;
            }
        }

        for (int i = 0; i < candidateCount; i++) {
            DetectionCandidate candidate = candidates.get(i);
            double headingFromRobot = MathUtils.headingBetween(
                    0.0, 0.0, candidate.forwardDistance, candidate.lateralOffset);
            bestScores[1][i] = candidate.qualityScore
                    - config.scoreTurnWeight * Math.abs(headingFromRobot);
            arrivalHeadings[1][i] = headingFromRobot;
        }

        for (int len = 2; len <= desiredCount; len++) {
            for (int current = 0; current < candidateCount; current++) {
                DetectionCandidate currentCandidate = candidates.get(current);
                for (int previous = 0; previous < current; previous++) {
                    if (!Double.isFinite(bestScores[len - 1][previous])) continue;
                    DetectionCandidate previousCandidate = candidates.get(previous);
                    if (currentCandidate.forwardDistance
                            <= previousCandidate.forwardDistance) continue;

                    double segmentHeading = MathUtils.headingBetween(
                            previousCandidate.forwardDistance,
                            previousCandidate.lateralOffset,
                            currentCandidate.forwardDistance,
                            currentCandidate.lateralOffset);
                    double turnPenalty = config.scoreTurnWeight * Math.abs(MathUtils.headingDelta(
                            arrivalHeadings[len - 1][previous], segmentHeading));
                    double gapPenalty = config.scoreGapWeight * MathUtils.distance(
                            currentCandidate.forwardDistance,
                            currentCandidate.lateralOffset,
                            previousCandidate.forwardDistance,
                            previousCandidate.lateralOffset);
                    double score = bestScores[len - 1][previous]
                            + currentCandidate.qualityScore
                            - turnPenalty - gapPenalty;

                    if (score > bestScores[len][current]) {
                        bestScores[len][current] = score;
                        arrivalHeadings[len][current] = segmentHeading;
                        previousIndices[len][current] = previous;
                    }
                }
            }
        }

        int bestEndIndex = -1;
        double bestEndScore = Double.NEGATIVE_INFINITY;
        for (int i = 0; i < candidateCount; i++) {
            if (bestScores[desiredCount][i] > bestEndScore) {
                bestEndScore = bestScores[desiredCount][i];
                bestEndIndex = i;
            }
        }

        if (bestEndIndex < 0) {
            int bestSingleIndex = -1;
            double bestSingleScore = Double.NEGATIVE_INFINITY;
            for (int i = 0; i < candidateCount; i++) {
                if (bestScores[1][i] > bestSingleScore) {
                    bestSingleScore = bestScores[1][i];
                    bestSingleIndex = i;
                }
            }
            if (bestSingleIndex < 0) return new ArrayList<>();
            List<DetectionCandidate> bestSingle = new ArrayList<>();
            bestSingle.add(candidates.get(bestSingleIndex));
            return bestSingle;
        }

        List<DetectionCandidate> bestSequence = new ArrayList<>();
        int index = bestEndIndex;
        for (int len = desiredCount; len >= 1 && index >= 0; len--) {
            bestSequence.add(0, candidates.get(index));
            index = previousIndices[len][index];
        }
        return bestSequence;
    }

    private static Path buildSmoothPath(
            Pose robotPose, List<DetectionCandidate> selected, Config config) {
        List<Pose> waypoints = new ArrayList<>();
        waypoints.add(new Pose(robotPose.x(), robotPose.y()));
        for (DetectionCandidate candidate : selected) {
            waypoints.add(candidate.fieldPose);
        }
        if (waypoints.size() < 2) return null;
        if (waypoints.size() == 2) return buildAdaptiveHandlePath(waypoints, config);
        if (shouldUseCurveThrough(waypoints, config)) {
            return Paths.through(waypoints.toArray(new Pose[0])).tangent();
        }
        return buildAdaptiveHandlePath(waypoints, config);
    }

    static boolean shouldUseCurveThrough(List<Pose> waypoints, Config config) {
        return MathUtils.maxTurnAngle(waypoints) <= config.curveThroughMaxTurnRadians
                && MathUtils.maxSpacingRatio(waypoints)
                        <= config.curveThroughMaxSpacingRatio;
    }

    static Path buildAdaptiveHandlePath(List<Pose> waypoints, Config config) {
        Pose[] tangents = MathUtils.smoothTangents(waypoints);
        double[] handleLengths = MathUtils.adaptiveHandleLengths(
                waypoints, config.adaptiveHandleFraction);
        List<Curve> segments = new ArrayList<>();
        for (int i = 0; i < waypoints.size() - 1; i++) {
            Pose start = waypoints.get(i);
            Pose end = waypoints.get(i + 1);
            if (start.distance(end) < MathUtils.EPSILON) continue;
            Pose control1 = MathUtils.addScaled(start, tangents[i], handleLengths[i]);
            Pose control2 = MathUtils.addScaled(end, tangents[i + 1], -handleLengths[i + 1]);
            segments.add(new BezierCurve(start, control1, control2, end));
        }
        if (segments.isEmpty()) return null;
        return Paths.path(new CompoundCurve(segments)).tangent();
    }
}
