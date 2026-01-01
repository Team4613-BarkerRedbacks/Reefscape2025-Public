package redbacks.robot.willow.subsystems.drivetrain;

import java.util.Map;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.GyroTrimConfigs;
import com.ctre.phoenix6.configs.MountPoseConfigs;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.Pigeon2FeaturesConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import arachne4.lib.Constants.RobotConstants;
import arachne4.lib.math.Interpolators;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import redbacks.lib.hardware.mechanism.drivetrain.SmartSwerveDrivetrain.SwerveDrivePoseEstimatorConfig;
import redbacks.lib.math.characteristics.GearRatio;
import redbacks.lib.math.characteristics.MotionConstraints.AngularMotionConstraints;
import redbacks.lib.math.characteristics.PidConfig;
import redbacks.lib.math.characteristics.PidConfig.ContinuousInputBounds;
import redbacks.lib.math.characteristics.ProfiledPidConfig;
import redbacks.robot.subsystems.drivetrain.DrivetrainConstants;
import redbacks.robot.willow.Willow;

@RobotConstants(Willow.class)
public class WillowDrivetrainConstants implements DrivetrainConstants {
    // Controls
    private final double JOYSTICK_DEADZONE_RADIUS = 0.1,
            JOYSTICK_EXPONENT_FOR_LINEAR = 2.5,
            JOYSTICK_EXPONENT_FOR_ROTATION = 2;

    // Drivetrain
    private final LinearVelocity MAX_LINEAR_VELOCITY = Units.MetersPerSecond.of(4.5);
    private final AngularVelocity MAX_ROTATIONAL_VELOCITY = Units.RotationsPerSecond.of(1.42);
    private final AngularVelocity MAX_ROTATIONAL_VELOCITY_WHILE_MOVING = Units.RotationsPerSecond.of(2);
    private final InterpolatingTreeMap<LinearVelocity, AngularVelocity> LINEAR_SPEED_TO_ROTATIONAL_MAX_SPEED = Interpolators
        .interpolateOver(
            Interpolators.forMeasure(),
            Interpolators.forMeasure(),
            Map.of(
                Units.MetersPerSecond.zero(),
                MAX_ROTATIONAL_VELOCITY,
                MAX_LINEAR_VELOCITY.div(0.5),
                MAX_ROTATIONAL_VELOCITY_WHILE_MOVING));

    // Dimensions
    private static final Distance ROBOT_WIDTH = Units.Meters.of(0.771); // Including 17cm bumpers
    private static final Distance ROBOT_LENGTH = Units.Meters.of(0.771); // Including 17cm bumpers

    public static final Distance ROBOT_OFFSET_X_FROM_EDGE = ROBOT_LENGTH.div(2),
            ROBOT_OFFSET_Y_FROM_EDGE = ROBOT_WIDTH.div(2),
            ROBOT_OFFSET_TO_FRONT = Units.Meters.of(0.0725 + 0.345 + 0.01);

    private final SwerveDrivePoseEstimatorConfig POSE_ESTIMATOR_CONFIG = new SwerveDrivePoseEstimatorConfig(
        VecBuilder.fill(0.1, 0.1, 0.1),
        VecBuilder.fill(2, 2, Double.POSITIVE_INFINITY));

    private final PidConfig LINEAR_PID_CONFIG = new PidConfig(2.2, 0.2, 0.4, null);

    private final PidConfig ROTATIONAL_PID_CONFIG = new PidConfig(10, 0, 0, null);

    private final LinearAcceleration MAX_ACCELERATION = Units.MetersPerSecondPerSecond.of(3.2);

    private static final AngularVelocity AUTO_MAX_ROTATIONAL_VELOCITY = Units.RotationsPerSecond.of(5);
    private static final AngularAcceleration AUTO_MAX_ROTATIONAL_ACCELERATION = AUTO_MAX_ROTATIONAL_VELOCITY.per(Units.Second);

    private static final ProfiledPidConfig TELEOP_ROTATIONAL_PID = new ProfiledPidConfig(
        10,
        0,
        0,
        new AngularMotionConstraints(Units.RotationsPerSecond.of(1), Units.RotationsPerSecondPerSecond.of(1.5))
            .createTrapezoidConstraints(Units.Radians),
        new ContinuousInputBounds(-Math.PI, Math.PI));

    private final double POSITION_TOLERANCE_METRES = 0.2,
            ROTATION_TOLERANCE_RADIANS = Math.toRadians(1.5);

    private final TrapezoidProfile.Constraints AUTO_ROTATION_MOTION_CONSTRAINTS = new TrapezoidProfile.Constraints(
        AUTO_MAX_ROTATIONAL_VELOCITY.in(Units.RadiansPerSecond),
        AUTO_MAX_ROTATIONAL_ACCELERATION.in(Units.RadiansPerSecondPerSecond));

    private final Pigeon2Configuration pigeonConfig = new Pigeon2Configuration()
        .withPigeon2Features(
            new Pigeon2FeaturesConfigs()
                .withEnableCompass(false))
        .withMountPose(
            new MountPoseConfigs()
                .withMountPosePitch(-0.80)
                .withMountPoseRoll(-0.05))
        .withGyroTrim(
            new GyroTrimConfigs()
                .withGyroScalarZ(0.81));

    @Override
    public double getJoystickDeadzoneRadius() {
        return JOYSTICK_DEADZONE_RADIUS;
    }

    @Override
    public double getJoystickExponentForLinear() {
        return JOYSTICK_EXPONENT_FOR_LINEAR;
    }

    @Override
    public double getJoystickExponentForRotation() {
        return JOYSTICK_EXPONENT_FOR_ROTATION;
    }

    @Override
    public Distance getWheelRadius() {
        return WillowTunerConstants.kWheelRadius;
    }

    // Gear Ratio Constants

    private final GearRatio DRIVE_GEAR_RATIO = new GearRatio(WillowTunerConstants.kDriveGearRatio, 1);
    @Override
    public GearRatio getDriveGearRatio() {
        return DRIVE_GEAR_RATIO;
    }

    private final GearRatio STEER_GEAR_RATIO = new GearRatio(WillowTunerConstants.kSteerGearRatio, 1);
    @Override
    public GearRatio getSteerGearRatio() {
        return STEER_GEAR_RATIO;
    }

    // --------------------   Module Constants   ------------------- //

    @Override
    public SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> getFrontLeftModuleConstants() {
        return WillowTunerConstants.FrontLeft;
    }

    @Override
    public SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> getFrontRightModuleConstants() {
        return WillowTunerConstants.FrontRight;
    }

    @Override
    public SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> getBackLeftModuleConstants() {
        return WillowTunerConstants.BackLeft;
    }

    @Override
    public SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> getBackRightModuleConstants() {
        return WillowTunerConstants.BackRight;
    }

    // ------------------------------------------------------------ //

    // Drivetrain Constants
    @Override
    public LinearVelocity getMaxLinearVelocity() {
        return MAX_LINEAR_VELOCITY;
    }

    @Override
    public AngularVelocity getMaxRotationalVelocity() {
        return MAX_ROTATIONAL_VELOCITY;
    }

    @Override
    public InterpolatingTreeMap<LinearVelocity, AngularVelocity> getLinearSpeedToRotationalMaxSpeed() {
        return LINEAR_SPEED_TO_ROTATIONAL_MAX_SPEED;
    }

    // Dimension Constants
    @Override
    public Distance getRobotWidth() {
        return ROBOT_WIDTH;
    }

    @Override
    public Distance getRobotLength() {
        return ROBOT_LENGTH;
    }

    @Override
    public Distance getRobotOffsetToFront() {
        return ROBOT_OFFSET_TO_FRONT;
    }

    @Override
    public Distance getRobotOffsetXFromEdge() {
        return ROBOT_OFFSET_X_FROM_EDGE;
    }

    @Override
    public Distance getRobotOffsetYFromEdge() {
        return ROBOT_OFFSET_Y_FROM_EDGE;
    }

    @Override
    public Distance getModuleDx() {
        return WillowTunerConstants.kFrontLeftXPos;
    }

    @Override
    public Distance getModuleDy() {
        return WillowTunerConstants.kFrontLeftYPos;
    }

    // Swerve Drive Pose Estimator Config Constants
    @Override
    public SwerveDrivePoseEstimatorConfig getPoseEstimatorConfig() {
        return POSE_ESTIMATOR_CONFIG;
    }

    // Constants
    @Override
    public double getLinearKp() {
        return LINEAR_PID_CONFIG.kP();
    }

    @Override
    public double getLinearKi() {
        return LINEAR_PID_CONFIG.kI();
    }

    @Override
    public double getLinearKd() {
        return LINEAR_PID_CONFIG.kD();
    }

    @Override
    public double getRotationalKp() {
        return ROTATIONAL_PID_CONFIG.kP();
    }

    @Override
    public double getRotationalKi() {
        return ROTATIONAL_PID_CONFIG.kI();
    }

    @Override
    public double getRotationalKd() {
        return ROTATIONAL_PID_CONFIG.kD();
    }

    @Override
    public AngularVelocity getAutoMaxRotationalVelocity() {
        return AUTO_MAX_ROTATIONAL_VELOCITY;
    }

    @Override
    public LinearAcceleration getMaxAcceleration() {
        return MAX_ACCELERATION;
    }

    @Override
    public AngularAcceleration getAutoMaxRotationalAcceleration() {
        return AUTO_MAX_ROTATIONAL_ACCELERATION;
    }

    @Override
    public double getPositionToleranceMetres() {
        return POSITION_TOLERANCE_METRES;
    }

    @Override
    public double getRotationToleranceRadians() {
        return ROTATION_TOLERANCE_RADIANS;
    }

    // Trapezoid Profile Constraints Constants
    @Override
    public TrapezoidProfile.Constraints getAutoRotationMotionConstraints() {
        return AUTO_ROTATION_MOTION_CONSTRAINTS;
    }

    // Pigeon Config
    @Override
    public Pigeon2Configuration getPigeonConfig() {
        return pigeonConfig;
    }

    @Override
    public ProfiledPidConfig getTeleopRotationalPid() {
        return TELEOP_ROTATIONAL_PID;
    }
}
