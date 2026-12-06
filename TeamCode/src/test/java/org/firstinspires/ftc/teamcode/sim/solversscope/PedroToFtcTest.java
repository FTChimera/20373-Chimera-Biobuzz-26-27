package org.firstinspires.ftc.teamcode.sim.solversscope;

import com.pedropathing.math.Pose;

import org.junit.Test;

import static org.junit.Assert.*;

/**
 * Checks {@link PedroToFtc} against hand-computed conversions. The
 * formula is xFtc = C - yPedro, yFtc = xPedro - C, hFtc = hPedro + PI/2
 * with C = 70.75 in (Chimera's 141.5 in field center), then inches to
 * meters. Cross-checked against the FTC-frame statements in
 * SolversScope's setup.md ("+X toward the audience, +Y toward the
 * blue wall") and its autoShotExtract log-to-sim map (x, y) -&gt; (y, -x),
 * which is the inverse of this map composed with the sim frame.
 */
public class PedroToFtcTest {
    private static final double EPS_M = 1e-9;

    @Test public void fieldCenterMapsToOriginFacingAudience() {
        PedroToFtc.FtcPose pose = PedroToFtc.convert(new Pose(70.75, 70.75, 0));
        assertEquals(0.0, pose.xMeters, EPS_M);
        assertEquals(0.0, pose.yMeters, EPS_M);
        // Pedro heading 0 is +X (toward the blue wall): FTC +Y, i.e. 90 deg.
        assertEquals(Math.PI / 2, pose.headingRadians, 1e-12);
    }

    @Test public void redGardenStart() {
        // Red garden start (9, 25, 0): near the audience wall, audience-left.
        PedroToFtc.FtcPose pose = PedroToFtc.convert(new Pose(9.0, 25.0, 0));
        assertEquals(45.75 / 39.3700787, pose.xMeters, EPS_M);
        assertEquals(-61.75 / 39.3700787, pose.yMeters, EPS_M);
        assertEquals(Math.PI / 2, pose.headingRadians, 1e-12);
    }

    @Test public void blueGardenStartIsThe180DegreeMirror() {
        // Blue garden start is the 180-degree mirror of red's:
        // (141.5 - 9, 141.5 - 25, PI) = (132.5, 116.5, PI).
        PedroToFtc.FtcPose pose = PedroToFtc.convert(new Pose(132.5, 116.5, Math.PI));
        assertEquals(-45.75 / 39.3700787, pose.xMeters, EPS_M);
        assertEquals(61.75 / 39.3700787, pose.yMeters, EPS_M);
        // PI + PI/2 = 3PI/2, normalized to -PI/2 (facing the red wall).
        assertEquals(-Math.PI / 2, pose.headingRadians, 1e-12);
    }

    @Test public void cornerMapsToFieldCorner() {
        PedroToFtc.FtcPose pose = PedroToFtc.convert(new Pose(0, 0, 0));
        assertEquals(70.75 / 39.3700787, pose.xMeters, EPS_M);
        assertEquals(-70.75 / 39.3700787, pose.yMeters, EPS_M);
    }

    @Test public void headingWrapsToMinusPiToPi() {
        // 3PI/2 + PI/2 = 2PI -> 0, not 2PI.
        PedroToFtc.FtcPose pose = PedroToFtc.convert(new Pose(70.75, 70.75, 3 * Math.PI / 2));
        assertEquals(0.0, pose.headingRadians, 1e-12);
    }
}
