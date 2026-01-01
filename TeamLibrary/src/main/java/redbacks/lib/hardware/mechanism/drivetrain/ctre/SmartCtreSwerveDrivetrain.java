package redbacks.lib.hardware.mechanism.drivetrain.ctre;

import java.util.stream.Stream;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.hardware.traits.CommonTalon;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModule.SteerRequestType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest.ApplyRobotSpeeds;
import arachne4.lib.scheduler.Scheduler;
import arachne4.lib.scheduler.SchedulerProviderBase;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import redbacks.lib.hardware.mechanism.drivetrain.SmartSwerveDrivetrain;

public class SmartCtreSwerveDrivetrain<DriveMotorT extends CommonTalon, SteerMotorT extends CommonTalon, EncoderT extends ParentDevice>
        extends SchedulerProviderBase
        implements
        SmartSwerveDrivetrain {
    private final SwerveDrivetrain<TalonFX, TalonFX, CANcoder> drivetrain;

    public SmartCtreSwerveDrivetrain(
            Scheduler scheduler,
            SwerveDrivetrainConstants drivetrainConstants,
            Pigeon2Configuration pigeon2Configuration,
            double odometryUpdateFrequency,
            Matrix<N3, N1> odometryStandardDeviation,
            Matrix<N3, N1> visionStandardDeviation,
            @SuppressWarnings("unchecked") SwerveModuleConstants<
                TalonFXConfiguration,
                TalonFXConfiguration,
                CANcoderConfiguration>... modules) {
        super(scheduler);

        this.drivetrain = new SwerveDrivetrain<TalonFX, TalonFX, CANcoder>(
            TalonFX::new,
            TalonFX::new,
            CANcoder::new,
            drivetrainConstants,
            odometryUpdateFrequency,
            odometryStandardDeviation,
            visionStandardDeviation,
            modules);
        drivetrain.getPigeon2()
            .getConfigurator()
            .apply(pigeon2Configuration);
    }

    {
        registerHandler(Scheduler.EXECUTE, this::printPigeon);
    }
    private void printPigeon() {
        SmartDashboard.putNumber(
            "Raw Pigeon",
            drivetrain.getPigeon2()
                .getYaw()
                .getValue()
                .in(Units.Degrees));
    }

    // ----------------------------------------
    // Requests
    // ----------------------------------------

    private final ApplyRobotSpeeds chassisSpeedsRequest = new ApplyRobotSpeeds()
        .withDriveRequestType(DriveRequestType.Velocity)
        .withSteerRequestType(SteerRequestType.MotionMagicExpo);

    @Override
    public void driveWithVelocity(ChassisSpeeds speeds) {
        drivetrain.setControl(chassisSpeedsRequest.withSpeeds(speeds));
    }

    // ----------------------------------------
    // Odometry
    // ----------------------------------------

    @Override
    public Pose2d getPosition() {
        return drivetrain.getState().Pose;
    }

    @Override
    public void setPosition(Pose2d position) {
        drivetrain.resetPose(position);
    }

    @Override
    public SwerveDriveKinematics getKinematics() {
        return drivetrain.getKinematics();
    }

    @Override
    public SwerveModulePosition[] getModulePositions() {
        return Stream.of(drivetrain.getModules())
            .map(module -> module.getPosition(true))
            .toArray(SwerveModulePosition[]::new);
    }

    @Override
    public void addVisionMeasurement(Pose2d visionCalculatedPositionMetres, double timestampSeconds) {
        drivetrain.addVisionMeasurement(visionCalculatedPositionMetres, timestampSeconds);
    }

    @Override
    public void addVisionMeasurementWithStdDev(Pose2d visionCalculatedPositionMetres, double timestampSeconds, Vector<N3> stdDevMetres) {
        drivetrain.addVisionMeasurement(visionCalculatedPositionMetres, timestampSeconds, stdDevMetres);
    }

    // ----------------------------------------
    // Velocity calculation and caching
    // ----------------------------------------

    private ChassisSpeeds fieldRelativeVelocities;

    {
        registerHandler(Scheduler.PRE_EXECUTE, this::updateFieldRelativeVelocities);
    }
    private void updateFieldRelativeVelocities() {
        fieldRelativeVelocities = ChassisSpeeds.fromFieldRelativeSpeeds(
            drivetrain.getState().Speeds,
            drivetrain.getState().Pose
                .getRotation()
                .unaryMinus());
    }

    @Override
    public ChassisSpeeds getVelocityMetresAndRadiansPerSec() {
        return fieldRelativeVelocities;
    }

    @Override
    public void telemetry() {
        logModule("FL", 0);
        logModule("FR", 1);
        logModule("BL", 2);
        logModule("BR", 3);
    }

    private final void logModule(String modulePlace, int moduleIndex) {
        var module = drivetrain.getModule(moduleIndex);

        SmartDashboard.putNumber(
            modulePlace + " Module Angle",
            getCurrentAngle(module));

        SmartDashboard.putNumber(
            modulePlace + " Module Target Angle",
            getTargetAngle(module));

        SmartDashboard.putNumber(
            modulePlace + " Angle Offset",
            getAngleOffset(module));
    }

    private final double getCurrentAngle(SwerveModule<TalonFX, TalonFX, CANcoder> module) {
        return module
            .getPosition(false).angle.getDegrees();
    }

    private final double getTargetAngle(SwerveModule<TalonFX, TalonFX, CANcoder> module) {
        return module
            .getTargetState().angle.getDegrees();
    }

    private final double getAngleOffset(SwerveModule<TalonFX, TalonFX, CANcoder> module) {
        return MathUtil.inputModulus(
            getTargetAngle(module) - getCurrentAngle(module),
            -180,
            180);
    }
}
