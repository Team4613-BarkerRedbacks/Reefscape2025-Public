package redbacks.robot.archetype.armbased.subsystems.arm;

import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import redbacks.lib.math.characteristics.GearRatio;
import redbacks.robot.archetype.armbased.subsystems.arm.Arm.ArmAngles;
import redbacks.robot.archetype.armbased.subsystems.arm.Arm.ArmMotionConstraints;

public interface ArmConstants {
    String inputsLoggingKey();

    Distance bottomPivotX();
    Distance bottomPivotZ();

    Distance lowerArmLength();
    Distance upperArmLength();

    GearRatio gearRatioLow();
    GearRatio gearRatioHigh();

    ArmMotionConstraints motionConstraintsForPositiveMotion();
    ArmMotionConstraints motionConstraintsForNegativeMotion();
    ArmMotionConstraints motionConstraintsForClimb();
    ArmMotionConstraints motionConstraintsForGround();

    Angle minimumAngleLow();
    Angle maximumAngleLow();

    Angle minimumAngleHigh();
    Angle maximumAngleHigh();

    Angle minimumUpperAngleFromLower();
    Angle maximumUpperAngleFromLower();

    Angle toleranceLow();
    Angle toleranceHigh();

    ArmAngles startingPosition();

    ArmAngles intakeFromHumanPlayerPosition();
    ArmAngles intakeCoralFromGroundPosition();
    ArmAngles coralLevel1Position();
    ArmAngles coralLevel2Position();
    ArmAngles coralLevel3Position();
    ArmAngles coralPreAlignPosition();
    ArmAngles holdAlgaePosition();
    ArmAngles stowWithAlgae();
    ArmAngles releaseAlgaePosition();
    ArmAngles descoreAlgaeL2Position();
    ArmAngles descoreAlgaeL3Position();
    ArmAngles preClimbPosition();
    ArmAngles climbPosition();
    ArmAngles unBeachPosition();
    ArmAngles lollipopPosition();
    ArmAngles shootAlgaePosition();
    ArmAngles algaeFromGround();
    ArmAngles algaeFromGroundWaypoint();

    InterpolatingTreeMap<Distance, ArmAngles> l2DynamicPositions();
    InterpolatingTreeMap<Distance, ArmAngles> l3DynamicPositions();
    Distance maxInterpolationDistance();

    double detectionDurationBeforeAutoMoveSeconds();
    double maximumVelocityForGroundOffsetDegreesPerSec();

    double climbWheelPower();
}
