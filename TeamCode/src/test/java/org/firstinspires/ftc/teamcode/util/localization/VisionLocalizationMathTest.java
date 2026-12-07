package org.firstinspires.ftc.teamcode.util.localization;

import static org.junit.Assert.assertEquals;

import com.rmsftc.utils.AllianceColor;
import org.firstinspires.ftc.teamcode.util.game.Field;
import org.junit.Test;

public class VisionLocalizationMathTest {
    @Test
    public void mapsClustersToHiveStateByAlliance() {
        assertEquals(Field.HiveState.UNTIPPED, VisionLocalizationMath.clusterToFieldHiveState(true, AllianceColor.RED));
        assertEquals(Field.HiveState.TIPPED, VisionLocalizationMath.clusterToFieldHiveState(false, AllianceColor.RED));
        assertEquals(Field.HiveState.TIPPED, VisionLocalizationMath.clusterToFieldHiveState(true, AllianceColor.BLUE));
        assertEquals(Field.HiveState.UNTIPPED, VisionLocalizationMath.clusterToFieldHiveState(false, AllianceColor.BLUE));
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsUnknownAllianceForClusterMapping() {
        VisionLocalizationMath.clusterToFieldHiveState(true, AllianceColor.UNKNOWN);
    }
}
