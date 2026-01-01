package redbacks.robot.willow.subsystems.arm;

import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import arachne4.lib.Constants.RobotConstants;
import arachne4.lib.math.Interpolators;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.math.interpolation.Interpolator;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import redbacks.field.GameConstants;
import redbacks.lib.math.characteristics.GearRatio;
import redbacks.lib.math.characteristics.MotionConstraints.AngularMotionConstraints;
import redbacks.lib.math.characteristics.PidfConfig;
import redbacks.robot.archetype.armbased.subsystems.arm.Arm.ArmAngles;
import redbacks.robot.archetype.armbased.subsystems.arm.Arm.ArmMotionConstraints;
import redbacks.robot.archetype.armbased.subsystems.arm.ArmConstants;
import redbacks.robot.willow.Willow;

@RobotConstants(Willow.class)
public class WillowArmConstants implements ArmConstants {
    @Override
    public String inputsLoggingKey() {
        return KEY;
    }
    static final String KEY = "Arm";

    @Override
    public Distance bottomPivotX() {
        return BOTTOM_PIVOT_X;
    }
    public static final Distance BOTTOM_PIVOT_X = Units.Meters.of(0.30052);

    @Override
    public Distance bottomPivotZ() {
        return BOTTOM_PIVOT_Z;
    }
    public static final Distance BOTTOM_PIVOT_Z = Units.Meters.of(0.46063);

    @Override
    public double detectionDurationBeforeAutoMoveSeconds() {
        return DETECTION_DURATION_BEFORE_MOVE_SECONDS;
    }
    static final double DETECTION_DURATION_BEFORE_MOVE_SECONDS = 0.5;

    @Override
    public double maximumVelocityForGroundOffsetDegreesPerSec() {
        return MAXIMUM_VELOCITY_FOR_GROUND_OFFSET_DEGREES_PER_SEC;
    }
    static final double MAXIMUM_VELOCITY_FOR_GROUND_OFFSET_DEGREES_PER_SEC = 5;

    //-----------------------------------------
    // Arm Low Constants
    //-----------------------------------------

    @Override
    public GearRatio gearRatioLow() {
        return GEAR_RATIO_LOW;
    }
    static final GearRatio GEAR_RATIO_LOW = new GearRatio(80d * 36d / 12d, 1);

    @Override
    public Distance lowerArmLength() {
        return LOWER_ARM_LENGTH;
    }
    static final Distance LOWER_ARM_LENGTH = Units.Meters.of(0.550);

    @Override
    public Angle minimumAngleLow() {
        return MINIMUM_ANGLE_LOW;
    }
    static final Angle HARD_STOP_ANGLE_LOW = Units.Degrees.of(0);
    static final Angle MINIMUM_ANGLE_LOW = HARD_STOP_ANGLE_LOW.plus(Units.Degrees.of(1));

    @Override
    public Angle maximumAngleLow() {
        return MAXIMUM_ANGLE_LOW;
    }
    static final Angle MAXIMUM_ANGLE_LOW = Units.Degrees.of(210);

    @Override
    public Angle toleranceLow() {
        return TOLERANCE_LOW;
    }
    static final Angle TOLERANCE_LOW = Units.Degrees.of(0.5);

    //-----------------------------------------
    // Arm High Constants
    //-----------------------------------------

    @Override
    public GearRatio gearRatioHigh() {
        return GEAR_RATIO_HIGH;
    }
    static final GearRatio GEAR_RATIO_HIGH = new GearRatio(100d * 42d / 36d, 1);

    @Override
    public Distance upperArmLength() {
        return UPPER_ARM_LENGTH;
    }
    static final Distance UPPER_ARM_LENGTH = Units.Meters.of(0.424);

    @Override
    public Angle minimumAngleHigh() {
        return MINIMUM_ANGLE_HIGH;
    }
    static final Angle HARD_STOP_ANGLE_HIGH = Units.Degrees.of(-90);
    static final Angle MINIMUM_ANGLE_HIGH = HARD_STOP_ANGLE_HIGH.plus(Units.Degrees.of(1));

    @Override
    public Angle maximumAngleHigh() {
        return MAXIMUM_ANGLE_HIGH;
    }
    static final Angle MAXIMUM_ANGLE_HIGH = MAXIMUM_ANGLE_LOW;

    @Override
    public Angle toleranceHigh() {
        return TOLERANCE_HIGH;
    }
    static final Angle TOLERANCE_HIGH = Units.Degrees.of(2);

    //-----------------------------------------
    // Relative Angles
    //-----------------------------------------

    @Override
    public Angle minimumUpperAngleFromLower() {
        return MINIMUM_UPPER_ANGLE_FROM_LOWER;
    }
    static final Angle MINIMUM_UPPER_ANGLE_FROM_LOWER = Units.Degrees.of(-180);

    @Override
    public Angle maximumUpperAngleFromLower() {
        return MAXIMUM_UPPER_ANGLE_FROM_LOWER;
    }
    static final Angle MAXIMUM_UPPER_ANGLE_FROM_LOWER = Units.Degrees.of(2);

    //-----------------------------------------
    // Motion Constraints
    //-----------------------------------------

    @Override
    public ArmMotionConstraints motionConstraintsForPositiveMotion() {
        return MOTION_CONSTRAINTS_FOR_POSITIVE;
    }
    static final ArmMotionConstraints MOTION_CONSTRAINTS_FOR_POSITIVE = new ArmMotionConstraints(
        new AngularMotionConstraints(
            Units.RotationsPerSecond.of(0.6),
            Units.RotationsPerSecondPerSecond.of(0.6)),
        new AngularMotionConstraints(
            Units.RotationsPerSecond.of(0.75),
            Units.RotationsPerSecondPerSecond.of(0.75)));

    @Override
    public ArmMotionConstraints motionConstraintsForNegativeMotion() {
        return MOTION_CONSTRAINTS_FOR_NEGATIVE;
    }
    static final ArmMotionConstraints MOTION_CONSTRAINTS_FOR_NEGATIVE = new ArmMotionConstraints(
        new AngularMotionConstraints(
            Units.RotationsPerSecond.of(0.75),
            Units.RotationsPerSecondPerSecond.of(0.75)),
        new AngularMotionConstraints(
            Units.RotationsPerSecond.of(0.75),
            Units.RotationsPerSecondPerSecond.of(0.75)));

    @Override
    public ArmMotionConstraints motionConstraintsForClimb() {
        return MOTION_CONSTRAINTS_FOR_CLIMB;
    }
    static final ArmMotionConstraints MOTION_CONSTRAINTS_FOR_CLIMB = new ArmMotionConstraints(
        new AngularMotionConstraints(
            Units.RotationsPerSecond.of(0.2),
            Units.RotationsPerSecondPerSecond.of(1.5)),
        MOTION_CONSTRAINTS_FOR_POSITIVE.upperArm());

    @Override
    public ArmMotionConstraints motionConstraintsForGround() {
        return MOTION_CONSTRAINTS_FOR_GROUND;
    }
    static final ArmMotionConstraints MOTION_CONSTRAINTS_FOR_GROUND = new ArmMotionConstraints(
        new AngularMotionConstraints(
            Units.RotationsPerSecond.of(1),
            Units.RotationsPerSecondPerSecond.of(1)),
        new AngularMotionConstraints(
            Units.RotationsPerSecond.of(0.75),
            Units.RotationsPerSecondPerSecond.of(0.75)));

    //-----------------------------------------
    // Hardware Config
    //-----------------------------------------

    static final PidfConfig PID_CONFIG_LOW = new PidfConfig(0.2, 0.3, 0, 0.4 / 40);
    static final PidfConfig PID_CONFIG_HIGH = new PidfConfig(0.2, 0.2, 0, 0.4 / 40);

    static final Angle LOWER_ARM_ENCODER_OFFSET = Units.Degrees.of(-221.2 + 90);
    static final Angle UPPER_ARM_ENCODER_OFFSET = Units.Degrees.of(-166.5);

    static final TalonFXConfiguration MOTOR_CONFIG_LOW = new TalonFXConfiguration()
        .withMotionMagic(
            MOTION_CONSTRAINTS_FOR_POSITIVE.lowerArm().createMotionMagicConfigs(GEAR_RATIO_LOW))
        .withMotorOutput(
            new MotorOutputConfigs()
                .withInverted(InvertedValue.Clockwise_Positive));

    static final TalonFXConfiguration MOTOR_CONFIG_HIGH = new TalonFXConfiguration()
        .withMotionMagic(
            MOTION_CONSTRAINTS_FOR_POSITIVE.upperArm().createMotionMagicConfigs(GEAR_RATIO_HIGH))
        .withMotorOutput(
            new MotorOutputConfigs()
                .withInverted(InvertedValue.CounterClockwise_Positive));

    //-----------------------------------------
    // Arm Position
    //-----------------------------------------

    @Override
    public ArmAngles holdAlgaePosition() {
        return HOLD_ALGAE;
    }
    public static final ArmAngles HOLD_ALGAE = new ArmAngles(Units.Degrees.of(179), Units.Degrees.of(55));

    @Override
    public ArmAngles releaseAlgaePosition() {
        return RELEASE_ALGAE;
    }
    public static final ArmAngles RELEASE_ALGAE = new ArmAngles(Units.Degrees.of(173), Units.Degrees.of(62));

    @Override
    public ArmAngles descoreAlgaeL2Position() {
        return DESCORE_ALGAE_L2;
    }
    public static final ArmAngles DESCORE_ALGAE_L2 = new ArmAngles(Units.Degrees.of(98), Units.Degrees.of(-26));

    @Override
    public ArmAngles descoreAlgaeL3Position() {
        return DESCORE_ALGAE_L3;
    }
    public static final ArmAngles DESCORE_ALGAE_L3 = new ArmAngles(Units.Degrees.of(98), Units.Degrees.of(18));

    @Override
    public ArmAngles stowWithAlgae() {
        return STOW_WITH_ALGAE;
    }
    static final ArmAngles STOW_WITH_ALGAE = new ArmAngles(Units.Degrees.of(145), Units.Degrees.of(10));

    @Override
    public ArmAngles algaeFromGround() {
        return ALGAE_FROM_GROUND;
    }
    static final ArmAngles ALGAE_FROM_GROUND = new ArmAngles(Units.Degrees.of(176), Units.Degrees.of(184));

    @Override
    public ArmAngles coralLevel1Position() {
        return CORAL_LEVEL_1;
    }
    public static final ArmAngles CORAL_LEVEL_1 = new ArmAngles(Units.Degrees.of(178.5), Units.Degrees.of(34.5));

    @Override
    public ArmAngles coralLevel2Position() {
        return CORAL_LEVEL_2;
    }
    public static final ArmAngles CORAL_LEVEL_2 = new ArmAngles(Units.Degrees.of(110.19), Units.Degrees.of(-27.62));

    @Override
    public ArmAngles coralLevel3Position() {
        return CORAL_LEVEL_3;
    }
    public static final ArmAngles CORAL_LEVEL_3 = new ArmAngles(Units.Degrees.of(102.38), Units.Degrees.of(26.49));

    @Override
    public ArmAngles coralPreAlignPosition() {
        return CORAL_PRE_ALIGN;
    }
    public static final ArmAngles CORAL_PRE_ALIGN = new ArmAngles(Units.Degrees.of(156), Units.Degrees.of(-15));

    @Override
    public ArmAngles intakeFromHumanPlayerPosition() {
        return INTAKE_FROM_HUMAN_PLAYER;
    }
    public static final ArmAngles INTAKE_FROM_HUMAN_PLAYER = new ArmAngles(Units.Degrees.of(151), Units.Degrees.of(-9));

    @Override
    public ArmAngles intakeCoralFromGroundPosition() {
        return INTAKE_FROM_GROUND;
    }
    static final ArmAngles INTAKE_FROM_GROUND = new ArmAngles(Units.Degrees.of(207), Units.Degrees.of(75));

    @Override
    public ArmAngles startingPosition() {
        return STARTING_POSITION;
    }
    public static final ArmAngles STARTING_POSITION = INTAKE_FROM_HUMAN_PLAYER;

    @Override
    public ArmAngles preClimbPosition() {
        return PRE_CLIMB_POSITION;
    }
    public static final ArmAngles PRE_CLIMB_POSITION = new ArmAngles(Units.Degrees.of(114), Units.Degrees.of(90));

    @Override
    public ArmAngles climbPosition() {
        return CLIMB_POSITION;
    }
    public static final ArmAngles CLIMB_POSITION = new ArmAngles(Units.Degrees.of(195), Units.Degrees.of(90));

    @Override
    public ArmAngles unBeachPosition() {
        return UNBEACH_POSITION;
    }
    public static final ArmAngles UNBEACH_POSITION = new ArmAngles(Units.Degrees.of(202.5), Units.Degrees.of(49.5));

    @Override
    public ArmAngles lollipopPosition() {
        return LOLLIPOP_POSITION;
    }
    public static final ArmAngles LOLLIPOP_POSITION = new ArmAngles(Units.Degrees.of(202.5), Units.Degrees.of(49.5));

    @Override
    public ArmAngles shootAlgaePosition() {
        return SHOOT_POSITION;
    }
    public static final ArmAngles SHOOT_POSITION = new ArmAngles(Units.Degrees.of(120), Units.Degrees.of(71));

    @Override
    public double climbWheelPower() {
        return CLIMB_WHEEL_POWER;
    }
    static final double CLIMB_WHEEL_POWER = -0.3;

    @Override
    public ArmAngles algaeFromGroundWaypoint() {
        return ALGAE_FROM_GROUND_WAYPOINT;
    }
    static final ArmAngles ALGAE_FROM_GROUND_WAYPOINT = new ArmAngles(
        INTAKE_FROM_HUMAN_PLAYER.lowerPivot(),
        INTAKE_FROM_HUMAN_PLAYER.lowerPivot().minus(Units.Degrees.of(10)));

    //-----------------------------------------
    // Interpolating Tree
    //-----------------------------------------

    static Interpolator<Angle> angleInterpolator = Interpolators.forMeasure();
    static Interpolator<ArmAngles> armAnglesInterpolator = (startValue, endValue, t) -> new ArmAngles(
        angleInterpolator.interpolate(startValue.lowerPivot(), endValue.lowerPivot(), t),
        angleInterpolator.interpolate(startValue.upperPivot(), endValue.upperPivot(), t));

    @Override
    public InterpolatingTreeMap<Distance, ArmAngles> l2DynamicPositions() {
        return L2_DYNAMIC_POSITIONS;
    }
    static final InterpolatingTreeMap<Distance, ArmAngles> L2_DYNAMIC_POSITIONS = new InterpolatingTreeMap<>(
        Interpolators.forMeasure(),
        armAnglesInterpolator) {
        {
            put(GameConstants.FLAT_AGAINST_REEF_DISTANCE, CORAL_LEVEL_2);
            put(GameConstants.ONE_CORAL_DISTANCE, new ArmAngles(Units.Degrees.of(108.19), Units.Degrees.of(-20.62)));
            put(GameConstants.TWO_CORAL_DISTANCE, new ArmAngles(Units.Degrees.of(102.19), Units.Degrees.of(-15.62)));
        }
    };

    @Override
    public InterpolatingTreeMap<Distance, ArmAngles> l3DynamicPositions() {
        return L3_DYNAMIC_POSITIONS;
    }
    static final InterpolatingTreeMap<Distance, ArmAngles> L3_DYNAMIC_POSITIONS = new InterpolatingTreeMap<>(
        Interpolators.forMeasure(),
        armAnglesInterpolator) {
        {
            put(GameConstants.FLAT_AGAINST_REEF_DISTANCE, CORAL_LEVEL_3);
            put(GameConstants.ONE_CORAL_DISTANCE, new ArmAngles(Units.Degrees.of(100.38), Units.Degrees.of(27.49)));
            put(GameConstants.TWO_CORAL_DISTANCE, new ArmAngles(Units.Degrees.of(94.38), Units.Degrees.of(27.49)));
        }
    };

    @Override
    public Distance maxInterpolationDistance() {
        return GameConstants.TWO_CORAL_DISTANCE;
    }
}
