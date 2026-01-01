package redbacks.robot.archetype.dualcamera.subsystems.drivetrain.behaviours;

import static redbacks.field.FieldLocations.*;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import arachne4.lib.Constants;
import arachne4.lib.math.geometry.FieldCoordinateSystem;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.Pair;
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
import edu.wpi.first.units.measure.Distance;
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

public class SnapToReefBehaviour extends DrivetrainBehaviour {
    private static final DrivetrainConstants CONSTANTS = Constants.get(DrivetrainConstants.class);
    private static final DualCameraConstants CAMERA_CONSTANTS = Constants.get(DualCameraConstants.class);

    private final AngularVelocity MAX_ROTATIONAL_VELOCITY = Units.RotationsPerSecond.of(10);
    private final AngularAcceleration MAX_ROTATIONAL_ACCELERATION = Units.RotationsPerSecondPerSecond.of(40);

    private final double Y_ALIGNMENT_DEADZONE = 0.01;
    private final double Y_ALIGNMENT_ALIVEZONE = 0.1;

    private final double ROT_ALIGNMENT_DEADZONE = Math.toRadians(3);
    private final double ROT_ALIGNMENT_ALIVEZONE = Math.toRadians(15);

    private final double LOOK_AHEAD_PREDICTION_SECONDS = 0.3;

    final SwerveDrivePoseEstimator poseEstimator;

    final VelocityProfiledPIDController yController = new VelocityProfiledPIDController(
        5,
        1,
        0,
        new TrapezoidProfile.Constraints(
            CONSTANTS.getMaxLinearVelocity().in(Units.MetersPerSecond),
            CONSTANTS.getMaxAcceleration().in(Units.MetersPerSecondPerSecond) * 3),
        CommonConstants.LOOP_PERIOD.in(Units.Seconds));

    final ProfiledPIDController rotationController = new ProfiledPIDController(
        7,
        0,
        0.3,
        new TrapezoidProfile.Constraints(
            MAX_ROTATIONAL_VELOCITY.in(Units.RadiansPerSecond),
            MAX_ROTATIONAL_ACCELERATION.in(Units.RadiansPerSecondPerSecond)),
        CommonConstants.LOOP_PERIOD.in(Units.Seconds));

    private final CameraIO cameraIO;

    private boolean tagFound;
    private int targetTagId;
    private Pose3d targetTag;

    private boolean yErrorPrioritised = true;
    private Distance lastPerpendicularError;

    private final boolean targetIsLeft;

    public SnapToReefBehaviour(DrivetrainIO io, CameraIO cameraIO, boolean targetIsLeft) {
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

    public void onEnterMode() {
        poseEstimator.resetPosition(io.inputs.position.getRotation(), io.inputs.modulePositions, io.inputs.position);

        Alliance alliance = DriverStation.getAlliance().orElse(Alliance.Red);

        tagFound = false;
        targetTagId = getPredictedTargetTag(alliance);
        targetTag = APRIL_TAGS.get(targetTagId).in(alliance);

        rotationController.reset(io.inputs.position.getRotation().getRadians());
        rotationController.setGoal(targetTag.toPose2d().getRotation().getRadians() + Math.PI);

        checkIfTargetFound(getRawFiducialData());
    }

    private int getPredictedTargetTag(Alliance alliance) {
        int lowestReefTag = 6;
        int highestReefTag = 11;

        if (alliance == Alliance.Blue) {
            lowestReefTag = 17;
            highestReefTag = 22;
        }

        Translation2d currentPosition = io.inputs.position.getTranslation();
        ChassisSpeeds currentVelocity = io.inputs.velocityMetresAndRadiansPerSec;

        Translation2d futurePositionRobotRelative = new Translation2d(currentVelocity.vxMetersPerSecond, currentVelocity.vyMetersPerSecond)
            .times(LOOK_AHEAD_PREDICTION_SECONDS);

        Translation2d predictedPosition = currentPosition.plus(futurePositionRobotRelative);

        logPose(new Pose2d(predictedPosition, io.inputs.position.getRotation()), "estimated future pose");

        double minError = Double.POSITIVE_INFINITY;
        int closestTag = lowestReefTag;

        for (int tagId = lowestReefTag; tagId <= highestReefTag; tagId++) {
            double error = APRIL_TAGS.get(tagId).in(alliance).toPose2d().getTranslation().getDistance(predictedPosition);

            if (error < minError) {
                minError = error;
                closestTag = tagId;
            }
        }

        return closestTag;
    }

    private RawFiducialData[] getRawFiducialData() {
        return targetIsLeft ? cameraIO.inputs.rightRawFiducialData : cameraIO.inputs.leftRawFiducialData;
    }

    private void checkIfTargetFound(RawFiducialData[] rawFiducialData) {
        Translation2d errorFromTag = getTargetRawData(rawFiducialData)
            .map(this::getErrorFromTag)
            .orElse(getErrorFromPoseEstimation());

        tagFound = true;

        yController.reset(
            errorFromTag.getY(),
            ChassisSpeeds.fromFieldRelativeSpeeds(
                io.inputs.velocityMetresAndRadiansPerSec,
                targetTag.getRotation().toRotation2d().plus(Rotation2d.k180deg)).vyMetersPerSecond);
        yController.setGoal(0);
    }

    private Optional<RawFiducialData> getTargetRawData(RawFiducialData[] rawFiducialData) {
        for (RawFiducialData data : rawFiducialData) {
            if (data.tagId() == targetTagId) {
                return Optional.of(data);
            }
        }
        return Optional.empty();
    }

    private Translation2d getCameraPositionRobotRelative(Rotation2d robotHeading) {
        Translation2d cameraOffsetFromRobot = targetIsLeft
            ? CAMERA_CONSTANTS.rightCameraOffsetFromRobot().getTranslation().toTranslation2d()
            : CAMERA_CONSTANTS.leftCameraOffsetFromRobot().getTranslation().toTranslation2d();
        cameraOffsetFromRobot = cameraOffsetFromRobot.rotateBy(robotHeading);
        return cameraOffsetFromRobot;
    }

    private Pose2d getPoseFromVision(RawFiducialData targetTagFiducialData) {
        Rotation2d fieldRelativeTagHeading = io.inputs.position.getRotation().minus(Rotation2d.fromDegrees(targetTagFiducialData.txnc()));
        Translation2d cameraToTag = new Translation2d(targetTagFiducialData.distanceToTag(), fieldRelativeTagHeading);
        Translation2d cameraPosRobotRel = getCameraPositionRobotRelative(io.inputs.position.getRotation());
        Translation2d robotToTag = cameraToTag.plus(cameraPosRobotRel);
        Translation2d robotPositionFieldRelative = APRIL_TAGS.get(targetTagFiducialData.tagId())
            .in(DriverStation.getAlliance().orElse(Alliance.Red))
            .getTranslation()
            .toTranslation2d()
            .minus(robotToTag);
        return new Pose2d(robotPositionFieldRelative, io.inputs.position.getRotation());
    }

    @Override
    public void acceptDriverInputs(double forward, double left, double rotate) {
        poseEstimator.update(io.inputs.position.getRotation(), io.inputs.modulePositions);

        RawFiducialData[] rawFiducialData = getRawFiducialData();
        getTargetRawData(rawFiducialData).ifPresent(
            data -> poseEstimator.addVisionMeasurement(getPoseFromVision(data), rawFiducialData[0].timestampSeconds()));

        if (tagFound) logPose(poseEstimator.getEstimatedPosition(), "Snap pose estimate");

        calculateAlignmentVelocity(forward, left, rotate);
    }

    private void logPose(Pose2d pose, String key) {
        Logger.recordOutput(
            key,
            FieldLocations.FIELD_COORDINATE_SYSTEM.convert(
                pose,
                COORDINATE_CONVENTIONS.in(DriverStation.getAlliance().orElse(Alliance.Red)),
                FieldCoordinateSystem.DEFAULT_ORIGIN));
    }

    private Translation2d getErrorFromPoseEstimation() {
        Pose2d aprilTagPosition = targetTag.toPose2d();
        Translation2d cameraPosition = io.inputs.position
            .getTranslation()
            .plus(getCameraPositionRobotRelative(io.inputs.position.getRotation()));

        Translation2d cameraToTag = cameraPosition.minus(aprilTagPosition.getTranslation());
        Translation2d rotatedCameraToTag = cameraToTag.rotateBy(
            Rotation2d.fromRadians(-aprilTagPosition.getRotation().getRadians() + Math.PI));
        return rotatedCameraToTag;
    }

    private boolean compareRelativeError(double yError, double rotError) {
        double percentageYError = (yError - Y_ALIGNMENT_DEADZONE) / (Y_ALIGNMENT_ALIVEZONE - Y_ALIGNMENT_DEADZONE);
        double percentageRotError = (rotError - ROT_ALIGNMENT_DEADZONE) / (ROT_ALIGNMENT_ALIVEZONE - ROT_ALIGNMENT_DEADZONE);

        if (percentageYError >= percentageRotError + (1 / 5)) yErrorPrioritised = true;
        else if (percentageRotError >= percentageYError + (1 / 5)) yErrorPrioritised = false;

        return yErrorPrioritised;
    }

    private Pair<Boolean, Boolean> getPrioritisedError(double yError, double rotError) {
        boolean shouldYAlign = yError > Y_ALIGNMENT_DEADZONE;
        boolean shouldRotAlign = rotError > ROT_ALIGNMENT_DEADZONE;

        if (yError < Y_ALIGNMENT_ALIVEZONE
            && yError > Y_ALIGNMENT_DEADZONE
            && rotError < ROT_ALIGNMENT_ALIVEZONE
            && rotError > ROT_ALIGNMENT_DEADZONE) {
            shouldYAlign = compareRelativeError(yError, rotError);
            shouldRotAlign = !shouldYAlign;
        }

        return new Pair<Boolean, Boolean>(shouldYAlign, shouldRotAlign);
    }

    private void calculateAlignmentVelocity(double forward, double left, double rotate) {
        SmartDashboard.putNumber("target Tag", targetTagId);

        RawFiducialData[] rawFiducialData = getRawFiducialData();
        if (!tagFound) checkIfTargetFound(rawFiducialData);

        Rotation2d currentHeading = io.inputs.position.getRotation();

        Translation2d stick = new Translation2d(left, forward).rotateBy(currentHeading);

        double xVelocity = CONSTANTS.getMaxLinearVelocity().in(Units.MetersPerSecond) * stick.getY();
        double rotationVelocity = rotationController.calculate(currentHeading.getRadians());
        double yVelocity;

        if (tagFound) {
            Translation2d errorFromTag = getTargetRawData(rawFiducialData)
                .map(this::getErrorFromTag)
                .orElse(getErrorFromPoseEstimation());

            Pair<Boolean, Boolean> prioritisedError = getPrioritisedError(
                Math.abs(errorFromTag.getY()),
                Math.abs(MathUtil.angleModulus(rotationController.getGoal().position - currentHeading.getRadians())));

            if (!prioritisedError.getFirst()) yVelocity = 0;
            else yVelocity = yController.calculate(
                errorFromTag.getY(),
                ChassisSpeeds.fromFieldRelativeSpeeds(
                    io.inputs.velocityMetresAndRadiansPerSec,
                    targetTag.getRotation().toRotation2d().plus(Rotation2d.k180deg)).vyMetersPerSecond);
            if (!prioritisedError.getSecond()) rotationVelocity = 0;

            lastPerpendicularError = errorFromTag.getMeasureX();
        }
        else {
            yVelocity = CONSTANTS.getMaxLinearVelocity().in(Units.MetersPerSecond) * stick.getX();
            lastPerpendicularError = getErrorFromPoseEstimation().getMeasureX();
        }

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

        double cameraOffsetXFromRobot = targetIsLeft
            ? CAMERA_CONSTANTS.rightCameraOffsetFromRobot().getX()
            : CAMERA_CONSTANTS.leftCameraOffsetFromRobot().getX();

        return new Translation2d(
            xErrorMeters - (CONSTANTS.getRobotOffsetXFromEdge().in(Units.Meters) - cameraOffsetXFromRobot),
            yErrorMeters);
    }

    public Distance getLastPerpendicularErrorToReef() {
        return lastPerpendicularError;
    }
}
