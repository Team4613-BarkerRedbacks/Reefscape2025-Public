package redbacks.robot.subsystems.drivetrain;

import java.util.function.Supplier;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import arachne4.lib.Constants;
import arachne4.lib.math.geometry.FieldCoordinateSystem.CoordinateConvention;
import arachne4.lib.scheduler.Scheduler;
import arachne4.lib.scheduler.SchedulerProvider;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import redbacks.lib.hardware.mechanism.drivetrain.SmartSwerveDrivetrain;
import redbacks.lib.hardware.mechanism.drivetrain.ctre.SmartCtreSwerveDrivetrain;
import redbacks.robot.CommonConstants;

public class DrivetrainHardware extends DrivetrainIO {
    private static final DrivetrainConstants CONSTANTS = Constants.get(DrivetrainConstants.class);

    private final SmartSwerveDrivetrain drivetrain;

    public DrivetrainHardware(SchedulerProvider schedulerProvider, Supplier<CoordinateConvention> coordinateConventionSupplier) {
        super(schedulerProvider.getScheduler(), coordinateConventionSupplier);

        drivetrain = new SmartCtreSwerveDrivetrain<>(
            getScheduler(),
            new SwerveDrivetrainConstants()
                .withCANBusName(CommonConstants.CANIVORE_BUS_NAME)
                .withPigeon2Id(0),
            CONSTANTS.getPigeonConfig(),
            250,
            CONSTANTS.getPoseEstimatorConfig()
                .stateStdDevsMetresMetresRadians(),
            CONSTANTS.getPoseEstimatorConfig()
                .visionStdDevsMetresMetresRadians(),
            CONSTANTS.getFrontLeftModuleConstants(),
            CONSTANTS.getBackLeftModuleConstants(),
            CONSTANTS.getBackRightModuleConstants(),
            CONSTANTS.getFrontRightModuleConstants());
    }

    {
        registerHandler(Scheduler.EXECUTE, this::addModulesToDashboard);
    }
    private void addModulesToDashboard() {
        drivetrain.telemetry();
    }

    @Override
    public void updateInputs() {
        inputs.position = drivetrain.getPosition();
        inputs.velocityMetresAndRadiansPerSec = drivetrain.getVelocityMetresAndRadiansPerSec();
        inputs.modulePositions = drivetrain.getModulePositions();
    }

    @Override
    public void driveWithVelocity(ChassisSpeeds robotRelativeSpeeds) {
        drivetrain.driveWithVelocity(robotRelativeSpeeds);
        SmartDashboard.putNumber(
            "Drivetrain Target Speed MPS",
            Math.hypot(robotRelativeSpeeds.vxMetersPerSecond, robotRelativeSpeeds.vyMetersPerSecond));
    }

    @Override
    public void setCurrentPosition(Pose2d pose) {
        drivetrain.setPosition(pose);
        inputs.position = pose;
    }

    @Override
    public void addVisionMeasurement(Pose2d pose, double timestampSeconds) {
        drivetrain.addVisionMeasurement(pose, timestampSeconds);
    }

    @Override
    public void addVisionMeasurementWithStdDev(Pose2d pose, double timestampSeconds, double stdDevMetres) {
        drivetrain.addVisionMeasurementWithStdDev(
            pose,
            timestampSeconds,
            VecBuilder.fill(stdDevMetres, stdDevMetres, Double.POSITIVE_INFINITY));
    }

    @Override
    public SwerveDriveKinematics getKinematics() {
        return drivetrain.getKinematics();
    }
}
