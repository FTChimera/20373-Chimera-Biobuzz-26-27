package org.firstinspires.ftc.teamcode.sim.solversscope;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.planners.Constants;

/**
 * Pedro Pathing pose to SolversScope FTC log frame.
 *
 * <p>Pedro: inches, origin at the field corner, +X to the audience's
 * right, +Y away from the audience, heading 0 along +X, CCW positive.
 * SolversScope's FTC frame (setup.md part 6; the Center/Rotated system
 * that is default for FTC 2026-27 fields): meters, origin at the field
 * center, +X toward the audience, +Y toward the blue wall, heading 0
 * along +X, CCW positive.
 *
 * <p>The conversion is NextFTC's Pedro-doc formula, the reverse of
 * Pedro's own FTC conversion (a 90-degree rotation plus the origin
 * shift): with C the field center in inches,
 *
 * <pre>
 *   xFtc = C - yPedro
 *   yFtc = xPedro - C
 *   hFtc = hPedro + PI/2
 * </pre>
 *
 * <p>Chimera's field is 141.5 in (Constants.Field.SIZE_IN), so C is
 * 70.75 in, not the 144-field 72 in. That keeps the drawing aligned
 * with every other pose in this codebase, which is anchored to the
 * 141.5 field; the 1.25 in offset from the official field center is
 * the same one the code already carries everywhere else.
 */
public final class PedroToFtc {
    /** Field center in inches for Chimera's 141.5 in field. */
    public static final double FIELD_CENTER_IN = Constants.Field.SIZE_IN / 2;
    public static final double INCHES_PER_METER = 39.3700787;

    /** A pose in SolversScope's FTC log frame (meters, radians). */
    public static final class FtcPose {
        public final double xMeters;
        public final double yMeters;
        public final double headingRadians;

        public FtcPose(double xMeters, double yMeters, double headingRadians) {
            this.xMeters = xMeters;
            this.yMeters = yMeters;
            this.headingRadians = headingRadians;
        }
    }

    private PedroToFtc() {
    }

    public static FtcPose convert(Pose pedroPose) {
        double xMeters = (FIELD_CENTER_IN - pedroPose.y()) / INCHES_PER_METER;
        double yMeters = (pedroPose.x() - FIELD_CENTER_IN) / INCHES_PER_METER;
        double heading = normalize(pedroPose.heading() + Math.PI / 2);
        return new FtcPose(xMeters, yMeters, heading);
    }

    /** Normalize to (-PI, PI]. */
    static double normalize(double heading) {
        double normalized = Math.atan2(Math.sin(heading), Math.cos(heading));
        // atan2 returns -PI for an input of PI; keep the branch cut at +PI.
        return normalized == -Math.PI ? Math.PI : normalized;
    }
}
