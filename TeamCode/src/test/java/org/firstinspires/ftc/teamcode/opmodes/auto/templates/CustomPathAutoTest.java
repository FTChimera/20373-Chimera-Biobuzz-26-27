package org.firstinspires.ftc.teamcode.opmodes.auto.templates;

import static org.junit.Assert.assertEquals;

import com.pedropathing.paths.Path;
import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.math.Pose;

import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.planners.CommonKt;
import org.firstinspires.ftc.teamcode.testing.FtcSimulationRule;
import org.junit.After;
import org.junit.Rule;
import org.junit.Test;

public class CustomPathAutoTest {
    @Rule public final FtcSimulationRule simulation = new FtcSimulationRule();

    @After public void restoreAlliance() {
        OpModeStorage.allianceColor.set(AllianceColor.RED);
        CommonKt.init(AllianceColor.RED);
    }

    @Test public void redPoseMirrorsForBlue() {
        CustomPathAuto auto = new CustomPathAuto();
        OpModeStorage.allianceColor.set(AllianceColor.RED);
        Pose red = auto.redPose(30, 100, 90);
        assertEquals(30, red.x(), 1e-9);
        assertEquals(100, red.y(), 1e-9);
        assertEquals(Math.PI / 2, red.heading(), 1e-9);

        OpModeStorage.allianceColor.set(AllianceColor.BLUE);
        Pose blue = auto.redPose(30, 100, 90);
        assertEquals(141.5 - 30, blue.x(), 1e-9);
        assertEquals(141.5 - 100, blue.y(), 1e-9);
        assertEquals(Math.PI / 2 + Math.PI, blue.heading(), 1e-9);
    }

    @Test public void examplePathEndsAtMirroredPose() {
        OpModeStorage.allianceColor.set(AllianceColor.BLUE);
        CommonKt.init(AllianceColor.BLUE);
        Path path = new CustomPathAuto().buildPath();
        assertEquals(141.5 - 30, path.endPose().x(), 1e-9);
        assertEquals(141.5 - 100, path.endPose().y(), 1e-9);
    }
}
