package redbacks.robot.archetype.dualcamera.subsystems.drivetrain.behaviours;

import static redbacks.field.FieldLocations.*;
import org.littletonrobotics.junction.Logger;
import arachne4.lib.Constants;
import arachne4.lib.math.geometry.FieldCoordinateSystem;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import redbacks.field.FieldLocations;
import redbacks.robot.CommonConstants;
import redbacks.robot.subsystems.drivetrain.DrivetrainConstants;
import redbacks.robot.subsystems.drivetrain.DrivetrainIO;
import redbacks.robot.subsystems.drivetrain.behaviours.DrivetrainBehaviour;

public class SnapToReefL1Behaviour extends DrivetrainBehaviour {
    private static final DrivetrainConstants CONSTANTS = Constants.get(DrivetrainConstants.class);

    private final AngularVelocity MAX_ROTATIONAL_VELOCITY = Units.RotationsPerSecond.of(10);
    private final AngularAcceleration MAX_ROTATIONAL_ACCELERATION = Units.RotationsPerSecondPerSecond.of(40);

    final ProfiledPIDController rotationController = new ProfiledPIDController(
        7,
        0,
        0.3,
        new TrapezoidProfile.Constraints(
            MAX_ROTATIONAL_VELOCITY.in(Units.RadiansPerSecond),
            MAX_ROTATIONAL_ACCELERATION.in(Units.RadiansPerSecondPerSecond)),
        CommonConstants.LOOP_PERIOD.in(Units.Seconds));

    private int targetTagId;
    private Pose3d targetTag;

    private final boolean targetIsLeft;

    public SnapToReefL1Behaviour(DrivetrainIO io, boolean targetIsLeft) {
        super(io);

        this.targetIsLeft = targetIsLeft;

        rotationController.enableContinuousInput(-Math.PI, Math.PI);
    }

    public void onEnterMode() {
        Alliance alliance = DriverStation.getAlliance().orElse(Alliance.Red);

        targetTagId = getPredictedTargetTag(alliance);
        targetTag = APRIL_TAGS.get(targetTagId).in(alliance);

        Angle rotationGoalOffset = Units.Degrees.of(targetIsLeft ? 30 : -30);

        rotationController.reset(io.inputs.position.getRotation().getRadians());
        rotationController.setGoal(targetTag.toPose2d().getRotation().getRadians() + rotationGoalOffset.in(Units.Radians));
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

        double lookAheadTime = 0.3;

        Translation2d distanceTravelled = new Translation2d(currentVelocity.vxMetersPerSecond, currentVelocity.vyMetersPerSecond).times(
            lookAheadTime);

        Translation2d futurePosition = currentPosition.plus(distanceTravelled);

        Pose2d futurePose = new Pose2d(futurePosition, io.inputs.position.getRotation());

        logPose(futurePose, "estimated future pose");

        double minError = Double.POSITIVE_INFINITY;
        int closestTag = lowestReefTag;

        for (int tagId = lowestReefTag; tagId <= highestReefTag; tagId++) {
            double error = APRIL_TAGS.get(tagId).in(alliance).toPose2d().getTranslation().getDistance(futurePosition);

            if (error < minError) {
                minError = error;
                closestTag = tagId;
            }
        }

        return closestTag;
    }

    @Override
    public void acceptDriverInputs(double forward, double left, double rotate) {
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

    private void calculateAlignmentVelocity(double forward, double left, double rotate) {
        SmartDashboard.putNumber("target Tag", targetTagId);

        Rotation2d currentHeading = io.inputs.position.getRotation();

        Translation2d stick = new Translation2d(left, forward).rotateBy(currentHeading.unaryMinus());

        double xVelocity = CONSTANTS.getMaxLinearVelocity().in(Units.MetersPerSecond) * stick.getY();
        double yVelocity = CONSTANTS.getMaxLinearVelocity().in(Units.MetersPerSecond) * stick.getX();
        double rotationVelocity = rotationController.calculate(currentHeading.getRadians());

        io.driveWithVelocity(new ChassisSpeeds(-xVelocity, -yVelocity, rotationVelocity));
    }
}
