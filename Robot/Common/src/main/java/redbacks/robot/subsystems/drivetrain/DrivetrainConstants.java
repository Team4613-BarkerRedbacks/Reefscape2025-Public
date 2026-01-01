package redbacks.robot.subsystems.drivetrain;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import redbacks.lib.hardware.mechanism.drivetrain.SmartSwerveDrivetrain.SwerveDrivePoseEstimatorConfig;
import redbacks.lib.math.characteristics.GearRatio;
import redbacks.lib.math.characteristics.ProfiledPidConfig;

public interface DrivetrainConstants {
    String INPUTS_LOGGING_KEY = "Drivetrain";

    double getJoystickDeadzoneRadius();

    double getJoystickExponentForLinear();

    double getJoystickExponentForRotation();

    // -------------------   Module Constants   ------------------- //

    SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> getFrontLeftModuleConstants();
    SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> getFrontRightModuleConstants();
    SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> getBackLeftModuleConstants();
    SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> getBackRightModuleConstants();

    // ------------------------------------------------------------ //

    Distance getWheelRadius();

    // Gear Ratio Constants
    GearRatio getDriveGearRatio();

    GearRatio getSteerGearRatio();

    // Drivetrain Constants
    LinearVelocity getMaxLinearVelocity();

    AngularVelocity getMaxRotationalVelocity();

    InterpolatingTreeMap<LinearVelocity, AngularVelocity> getLinearSpeedToRotationalMaxSpeed();

    // Dimension Constants
    Distance getRobotWidth();
    Distance getRobotLength();

    Distance getRobotOffsetToFront();
    Distance getRobotOffsetXFromEdge();
    Distance getRobotOffsetYFromEdge();

    Distance getModuleDx();
    Distance getModuleDy();

    // Swerve Drive Pose Estimator Config Constants
    SwerveDrivePoseEstimatorConfig getPoseEstimatorConfig();

    // Pigeon Config
    Pigeon2Configuration getPigeonConfig();

    // Constants
    double getLinearKp();

    double getLinearKi();

    double getLinearKd();

    double getRotationalKp();

    double getRotationalKi();

    double getRotationalKd();

    ProfiledPidConfig getTeleopRotationalPid();

    AngularVelocity getAutoMaxRotationalVelocity();

    LinearAcceleration getMaxAcceleration();

    AngularAcceleration getAutoMaxRotationalAcceleration();

    double getPositionToleranceMetres();

    double getRotationToleranceRadians();

    // Trapezoid Profile Constraints Constants
    TrapezoidProfile.Constraints getAutoRotationMotionConstraints();
}
