package redbacks.robot.archetype.dualcamera.subsystems.drivetrain.behaviours;

import static redbacks.field.FieldLocations.*;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import arachne4.lib.Constants;
import arachne4.lib.math.geometry.FieldCoordinateSystem;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import redbacks.field.FieldLocations;
import redbacks.lib.hardware.vision.limelight.RawFiducialData;
import redbacks.lib.math.characteristics.VelocityProfiledPIDController;
import redbacks.robot.CommonConstants;
import redbacks.robot.archetype.dualcamera.subsystems.drivetrain.CameraIO;
import redbacks.robot.archetype.dualcamera.subsystems.drivetrain.DualCameraConstants;
import redbacks.robot.subsystems.drivetrain.DrivetrainConstants;
import redbacks.robot.subsystems.drivetrain.DrivetrainIO;
import redbacks.robot.subsystems.drivetrain.behaviours.DrivetrainBehaviour;

public class SnapToReefInAutoBehaviour extends DrivetrainBehaviour {
    private static final DrivetrainConstants CONSTANTS = Constants.get(DrivetrainConstants.class);
    private static final DualCameraConstants CAMERA_CONSTANTS = Constants.get(DualCameraConstants.class);

    private final CameraIO cameraIO;

    private final AngularVelocity MAX_ROTATIONAL_VELOCITY = Units.RotationsPerSecond.of(10);
    private final AngularAcceleration MAX_ROTATIONAL_ACCELERATION = Units.RotationsPerSecondPerSecond.of(40);

    private int targetTagId;
    private Pose3d targetTag;
    private boolean isAtTarget = false;

    final SwerveDrivePoseEstimator poseEstimator;

    final VelocityProfiledPIDController xController = new VelocityProfiledPIDController(
        3,
        1,
        0,
        new TrapezoidProfile.Constraints(
            CONSTANTS.getMaxLinearVelocity().in(Units.MetersPerSecond),
            CONSTANTS.getMaxAcceleration().in(Units.MetersPerSecondPerSecond) * 2),
        CommonConstants.LOOP_PERIOD.in(Units.Seconds));

    final VelocityProfiledPIDController yController = new VelocityProfiledPIDController(
        3,
        1,
        0,
        new TrapezoidProfile.Constraints(
            CONSTANTS.getMaxLinearVelocity().in(Units.MetersPerSecond),
            CONSTANTS.getMaxAcceleration().in(Units.MetersPerSecondPerSecond) * 2),
        CommonConstants.LOOP_PERIOD.in(Units.Seconds));

    final ProfiledPIDController rotationController = new ProfiledPIDController(
        7,
        0,
        0.3,
        new TrapezoidProfile.Constraints(
            MAX_ROTATIONAL_VELOCITY.in(Units.RadiansPerSecond),
            MAX_ROTATIONAL_ACCELERATION.in(Units.RadiansPerSecondPerSecond)),
        CommonConstants.LOOP_PERIOD.in(Units.Seconds));

    private final double X_TOLERANCE = 0.03;
    private final double Y_TOLERANCE = 0.03;

    private double previousXError = 0;
    private double previousYError = 0;

    private boolean tagFound = false;

    private final boolean targetIsLeft;

    private double currentOffsetToFront = 0;

    public SnapToReefInAutoBehaviour(DrivetrainIO io, CameraIO cameraIO, boolean targetIsLeft) {
        super(io);

        this.cameraIO = cameraIO;
        this.targetIsLeft = targetIsLeft;

        rotationController.enableContinuousInput(-Math.PI, Math.PI);

        poseEstimator = new SwerveDrivePoseEstimator(
            io.getKinematics(),
            new Rotation2d(),
            new SwerveModulePosition[] {
                new SwerveModulePosition(),
                new SwerveModulePosition(),
                new SwerveModulePosition(),
                new SwerveModulePosition()
            },
            new Pose2d(),
            CONSTANTS.getPoseEstimatorConfig().stateStdDevsMetresMetresRadians(),
            CONSTANTS.getPoseEstimatorConfig().visionStdDevsMetresMetresRadians());
    }

    public void setAutoAlignConfig(int tagId, double offset) {
        Alliance alliance = DriverStation.getAlliance().orElse(Alliance.Red);

        currentOffsetToFront = CONSTANTS.getRobotOffsetToFront().in(Units.Meters) + offset;
        tagFound = false;
        isAtTarget = false;
        targetTagId = tagId;
        targetTag = APRIL_TAGS.get(targetTagId).in(alliance);

        rotationController.reset(io.inputs.position.getRotation().getRadians());
        rotationController.setGoal(targetTag.toPose2d().getRotation().getRadians() + Math.PI);

        checkIfTargetFound();
    }

    private void checkIfTargetFound() {
        if (getTargetRawData(getRawFiducialData()).isPresent()) {
            tagFound = true;
            Translation2d tagError = getErrorFromTag(getTargetRawData(getRawFiducialData()).get());

            xController.reset(
                tagError.getX(),
                ChassisSpeeds.fromFieldRelativeSpeeds(
                    io.inputs.velocityMetresAndRadiansPerSec,
                    targetTag.getRotation().toRotation2d().plus(Rotation2d.k180deg)).vxMetersPerSecond);
            xController.setGoal(0);

            yController.reset(
                tagError.getY(),
                ChassisSpeeds.fromFieldRelativeSpeeds(
                    io.inputs.velocityMetresAndRadiansPerSec,
                    targetTag.getRotation().toRotation2d().plus(Rotation2d.k180deg)).vyMetersPerSecond);
            yController.setGoal(0);
        }
    }

    private RawFiducialData[] getRawFiducialData() {
        return targetIsLeft ? cameraIO.inputs.rightRawFiducialData : cameraIO.inputs.leftRawFiducialData;
    }

    private Optional<RawFiducialData> getTargetRawData(RawFiducialData[] rawFiducialData) {
        for (RawFiducialData data : rawFiducialData) {
            if (data.tagId() == targetTagId) {
                return Optional.of(data);
            }
        }
        return Optional.empty();
    }

    @Override
    public void acceptDriverInputs(double forward, double left, double rotate) {
        updateAutoAlign();
    }

    public void updateAutoAlign() {
        Logger.recordOutput("tagFound", tagFound);
        if (!tagFound) {
            approachTagEstimation();
            checkIfTargetFound();
        }
        else {
            poseEstimator.update(io.inputs.position.getRotation(), io.inputs.modulePositions);
            calculateAlignmentVelocity();
        }
    }

    private void approachTagEstimation() {
        double yVelocity = Math.signum(getErrorFromPoseEstimation().getY()) > 0 ? -0.5 : 0.5;

        double rotationVelocity = rotationController.calculate(io.inputs.position.getRotation().getRadians());
        io.driveWithVelocity(new ChassisSpeeds(0, yVelocity, rotationVelocity));
    }

    private void logPose(Pose2d pose, String key) {
        Logger.recordOutput(
            key,
            FieldLocations.FIELD_COORDINATE_SYSTEM.convert(
                pose,
                COORDINATE_CONVENTIONS.in(DriverStation.getAlliance().orElse(Alliance.Red)),
                FieldCoordinateSystem.DEFAULT_ORIGIN));
    }

    private Translation2d getCameraPositionRobotRelative(Rotation2d robotHeading) {
        Translation2d cameraOffsetFromRobot = getCameraOffset();
        cameraOffsetFromRobot = cameraOffsetFromRobot.rotateBy(robotHeading);
        return cameraOffsetFromRobot;
    }

    private Translation2d getCameraOffset() {
        return targetIsLeft
            ? CAMERA_CONSTANTS.rightCameraOffsetFromRobot().getTranslation().toTranslation2d()
            : CAMERA_CONSTANTS.leftCameraOffsetFromRobot().getTranslation().toTranslation2d();
    }

    private Pose2d getRobotPoseFromVision(Translation2d errorFromTag) {
        Rotation2d currentHeading = io.inputs.position.getRotation();

        double cameraOffsetXFromRobot = getCameraOffset().getX();
        errorFromTag = new Translation2d(
            errorFromTag.getX() - (currentOffsetToFront - cameraOffsetXFromRobot),
            errorFromTag.getY());

        Translation2d tagPosition = targetTag.getTranslation().toTranslation2d();
        Translation2d tagCameraRelative = errorFromTag.rotateBy(currentHeading);
        Translation2d cameraRobotRelative = getCameraPositionRobotRelative(currentHeading);

        Translation2d robotPosition = tagPosition.plus(tagCameraRelative).minus(cameraRobotRelative);

        return new Pose2d(robotPosition, currentHeading);
    }

    private Translation2d getErrorFromPoseEstimation() {
        double cameraOffsetXFromRobot = getCameraOffset().getX();

        Pose2d aprilTagPosition = targetTag.toPose2d();
        Translation2d cameraPosition = poseEstimator.getEstimatedPosition()
            .getTranslation()
            .plus(getCameraPositionRobotRelative(io.inputs.position.getRotation()));

        Translation2d cameraToTag = cameraPosition.minus(aprilTagPosition.getTranslation());
        Translation2d rotatedCameraToTag = cameraToTag.rotateBy(
            Rotation2d.fromRadians(-aprilTagPosition.getRotation().getRadians() + Math.PI));

        Translation2d edgeOfRobotToTag = new Translation2d(
            rotatedCameraToTag.getX() + (currentOffsetToFront - cameraOffsetXFromRobot),
            rotatedCameraToTag.getY());

        return edgeOfRobotToTag;
    }

    private void calculateAlignmentVelocity() {
        SmartDashboard.putNumber("target Tag", targetTagId);

        RawFiducialData[] rawFiducialData = getRawFiducialData();

        Translation2d errorFromTag;

        Translation2d dtErrorFromTag = getErrorFromPoseEstimation();
        Logger.recordOutput("error X dt", dtErrorFromTag.getX());
        Logger.recordOutput("error Y dt", dtErrorFromTag.getY());

        if (getTargetRawData(rawFiducialData).isPresent()) {
            errorFromTag = getErrorFromTag(getTargetRawData(rawFiducialData).get());
            poseEstimator.addVisionMeasurement(
                getRobotPoseFromVision(errorFromTag),
                rawFiducialData[0].timestampSeconds(),
                VecBuilder.fill(0, 0, Double.POSITIVE_INFINITY));
            Logger.recordOutput("error X tag", errorFromTag.getX());
            Logger.recordOutput("error Y tag", errorFromTag.getY());
            Logger.recordOutput("Is Tag Visible", true);
        }
        else {
            errorFromTag = dtErrorFromTag;
            Logger.recordOutput("Is Tag Visible", false);
        }

        logPose(poseEstimator.getEstimatedPosition(), "Alignment Position Estimation");

        Logger.recordOutput("previous error x", previousXError);
        Logger.recordOutput("previous error y", previousYError);

        isAtTarget = (Math.abs(errorFromTag.getX()) < X_TOLERANCE && Math.abs(errorFromTag.getY()) < Y_TOLERANCE)
            || (Math.abs(previousXError - errorFromTag.getX()) <= 0.001
                && Math.abs(previousYError - errorFromTag.getY()) <= 0.001
                && Math.abs(errorFromTag.getX()) + Math.abs(errorFromTag.getY()) <= 0.2);
        previousXError = errorFromTag.getX();
        previousYError = errorFromTag.getY();

        ChassisSpeeds robotRelativeVelocity = ChassisSpeeds.fromFieldRelativeSpeeds(
            io.inputs.velocityMetresAndRadiansPerSec,
            targetTag.getRotation().toRotation2d().plus(Rotation2d.k180deg));

        double xVelocity = xController.calculate(
            errorFromTag.getX(),
            robotRelativeVelocity.vxMetersPerSecond);

        double yVelocity = yController.calculate(
            errorFromTag.getY(),
            robotRelativeVelocity.vyMetersPerSecond);

        double rotationVelocity = rotationController.calculate(io.inputs.position.getRotation().getRadians());

        io.driveWithVelocity(new ChassisSpeeds(xVelocity, yVelocity, rotationVelocity));
    }

    public Translation2d getErrorFromTag(RawFiducialData targetFiducials) {
        double txnc = Math.toRadians(targetFiducials.txnc());

        double cameraHeight = CAMERA_CONSTANTS.rightCameraOffsetFromRobot().getZ();
        double tagToCameraHeightDifference = cameraHeight - targetTag.getTranslation().getZ();
        double planarDistanceToTag = Math.sqrt(Math.pow(targetFiducials.distanceToTag(), 2) - Math.pow(tagToCameraHeightDifference, 2));

        double yErrorMeters = planarDistanceToTag * Math.sin(txnc);
        double xErrorMeters = planarDistanceToTag * Math.cos(txnc);

        if (targetIsLeft) yErrorMeters -= 0.02;

        double cameraOffsetXFromRobot = getCameraOffset().getX();
        xErrorMeters = xErrorMeters - (currentOffsetToFront - cameraOffsetXFromRobot);

        return new Translation2d(-xErrorMeters, yErrorMeters);
    }

    public boolean isAtTarget() {
        return isAtTarget;
    }
}
