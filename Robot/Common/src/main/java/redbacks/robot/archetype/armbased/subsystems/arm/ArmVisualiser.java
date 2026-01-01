package redbacks.robot.archetype.armbased.subsystems.arm;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;
import arachne4.lib.Constants;
import arachne4.lib.color.ColorUtil;
import arachne4.lib.math.ArachneMath;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import redbacks.robot.archetype.armbased.subsystems.arm.Arm.ArmAngles;

public class ArmVisualiser {
    private static final ArmConstants CONSTANTS = Constants.get(ArmConstants.class);

    private static final double CANVAS_WIDTH = 4, CANVAS_HEIGHT = 3;

    private final String visualiserName;

    private final LoggedMechanism2d mechanism = new LoggedMechanism2d(CANVAS_WIDTH, CANVAS_HEIGHT, new Color8Bit(Color.kGray));

    private final LoggedMechanismRoot2d bottomPivot = mechanism.getRoot(
        "Bottom Pivot CoR",
        CANVAS_WIDTH / 2 + CONSTANTS.bottomPivotX().in(Units.Meters),
        CONSTANTS.bottomPivotZ().in(Units.Meters));

    private final LoggedMechanismLigament2d bottomStage;
    private final LoggedMechanismRoot2d topPivot;
    private final LoggedMechanismLigament2d topStage;

    /**
     * @param visualiserName A descriptor for this visualiser, e.g. "Actual" or "Target"
     * @param initialAngle The initial pivot angle to display
     * @param color The color of the visualiser
     */
    public ArmVisualiser(String visualiserName, ArmAngles angles, Color color) {
        this.visualiserName = visualiserName;

        this.bottomStage = bottomPivot.append(
            new LoggedMechanismLigament2d(
                "Bottom Pivot Line",
                CONSTANTS.lowerArmLength().in(Units.Meters),
                angles.lowerPivot().in(Units.Radians),
                10,
                new Color8Bit(color)));

        Translation2d upperArmPivotPos = getUpperArmPivotPos(angles.lowerPivot());
        this.topPivot = mechanism.getRoot("Top Pivot CoR", CANVAS_WIDTH / 2 + upperArmPivotPos.getX(), upperArmPivotPos.getY());

        this.topStage = topPivot.append(
            new LoggedMechanismLigament2d(
                "Top Pivot Line",
                CONSTANTS.upperArmLength().in(Units.Meters),
                angles.upperPivot().in(Units.Radians),
                10,
                new Color8Bit(ColorUtil.shift(color, 0.1f, 1, 1))));
    }

    /**
     * @param bottomAngle The current angle of the bottom pivot
     * @param topAngle The current angle of the top pivot
     */
    public void update(ArmAngles angles) {
        bottomStage.setAngle(ArachneMath.toRotation2d(angles.lowerPivot()));

        Translation2d upperArmPivotPos = getUpperArmPivotPos(angles.lowerPivot());
        topPivot.setPosition(CANVAS_WIDTH / 2 + upperArmPivotPos.getX(), upperArmPivotPos.getY());
        topStage.setAngle(ArachneMath.toRotation2d(angles.upperPivot()));

        Logger.recordOutput(String.format("Arm/%s/Mechanism", visualiserName), mechanism);
        Logger.recordOutput(String.format("Arm/%s/BottomAngle", visualiserName), angles.lowerPivot());
        Logger.recordOutput(String.format("Arm/%s/TopAngle", visualiserName), angles.upperPivot());
    }

    private Translation2d getUpperArmPivotPos(Angle lowerArmAngle) {
        return new Translation2d(
            CONSTANTS.bottomPivotX().in(Units.Meters) + CONSTANTS.lowerArmLength().in(Units.Meters) * ArachneMath.cos(lowerArmAngle),
            CONSTANTS.bottomPivotZ().in(Units.Meters) + CONSTANTS.lowerArmLength().in(Units.Meters) * ArachneMath.sin(lowerArmAngle));
    }
}
