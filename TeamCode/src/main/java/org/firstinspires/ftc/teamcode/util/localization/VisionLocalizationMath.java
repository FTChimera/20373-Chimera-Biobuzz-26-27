package org.firstinspires.ftc.teamcode.util.localization;

import com.rmsftc.utils.AllianceColor;
import org.firstinspires.ftc.teamcode.util.game.Field;

// NOTE: this class used to hold the Limelight relocalization math
// (toFieldPose, normalizeRadians). Localization is deleted (2026-12-06):
// the pose comes only from the Pinpoint localizer. What remains is the
// hive-state cluster mapping, which is inference from the ArduCam's tag
// clusters, not localization.
public final class VisionLocalizationMath {
    private VisionLocalizationMath() {
    }

    public static Field.HiveState clusterToFieldHiveState(boolean allianceClusterDetected, AllianceColor allianceColor) {
        if (allianceColor == null || allianceColor.isUnknown()) {
            throw new IllegalArgumentException("Alliance color must be RED or BLUE.");
        }
        if (allianceClusterDetected) {
            return allianceColor.isRed() ? Field.HiveState.UNTIPPED : Field.HiveState.TIPPED;
        }
        return allianceColor.isRed() ? Field.HiveState.TIPPED : Field.HiveState.UNTIPPED;
    }
}
