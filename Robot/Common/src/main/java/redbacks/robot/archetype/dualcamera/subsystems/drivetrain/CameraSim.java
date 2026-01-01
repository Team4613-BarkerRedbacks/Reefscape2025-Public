package redbacks.robot.archetype.dualcamera.subsystems.drivetrain;

import java.util.ArrayList;
import java.util.List;
import arachne4.lib.Constants;
import arachne4.lib.scheduler.Scheduler;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import redbacks.field.FieldLocations;
import redbacks.lib.hardware.vision.limelight.MegatagData;
import redbacks.lib.hardware.vision.limelight.RawFiducialData;
import redbacks.robot.subsystems.drivetrain.DrivetrainIO;

public class CameraSim extends CameraIO {
    private static final DualCameraConstants CAMERA_CONSTANTS = Constants.get(DualCameraConstants.class);

    private final DrivetrainIO drivetrainIO;

    static final double CAMERA_SIM_RANGE = 3;

    public CameraSim(Scheduler scheduler, DrivetrainIO drivetrainIO) {
        super(scheduler);

        this.drivetrainIO = drivetrainIO;
    }

    @Override
    public void updateInputs() {
        RawFiducialData[] leftCameraRawFiducials = getVisibleTags(CAMERA_CONSTANTS.leftCameraOffsetFromRobot());
        RawFiducialData[] rightCameraRawFiducials = getVisibleTags(CAMERA_CONSTANTS.rightCameraOffsetFromRobot());
        inputs.leftRawFiducialData = leftCameraRawFiducials;
        inputs.rightRawFiducialData = rightCameraRawFiducials;
        inputs.leftMegatag2 = rawFiducialsToMegatagData(leftCameraRawFiducials);
        inputs.rightMegatag2 = rawFiducialsToMegatagData(rightCameraRawFiducials);
    }

    private MegatagData rawFiducialsToMegatagData(RawFiducialData[] rawFiducials) {
        double totalDistanceFromTags = 0;
        for (RawFiducialData rawFiducial : rawFiducials) {
            totalDistanceFromTags += rawFiducial.distanceToTag();
        }
        return new MegatagData(
            drivetrainIO.inputs.position,
            0,
            0,
            totalDistanceFromTags / rawFiducials.length,
            rawFiducials.length);
    }

    private Pose2d getCameraPositionFieldRelative(Pose2d cameraOffsetFromRobot, Pose2d robotFieldRelative) {
        Pose2d cameraPositionRotated = cameraOffsetFromRobot.rotateBy(robotFieldRelative.getRotation());

        Translation2d cameraPositionFieldRelative = robotFieldRelative
            .getTranslation()
            .plus(cameraPositionRotated.getTranslation());

        return new Pose2d(cameraPositionFieldRelative, cameraPositionRotated.getRotation());
    }

    private Pose2d getAprilTagCameraRelative(Pose2d cameraFieldRelative, Pose2d aprilTagPosition) {
        Translation2d aprilTagPositionRelativeToCamera = aprilTagPosition
            .getTranslation()
            .minus(cameraFieldRelative.getTranslation());

        return new Pose2d(aprilTagPositionRelativeToCamera, aprilTagPositionRelativeToCamera.getAngle());
    }

    private RawFiducialData[] getVisibleTags(Pose3d cameraOffsetFromRobot) {
        List<RawFiducialData> rawFiducialData = new ArrayList<>();

        Alliance alliance = DriverStation.getAlliance().orElse(Alliance.Red);

        for (var entry : FieldLocations.APRIL_TAGS.entrySet()) {
            Pose3d aprilTagPosition = entry.getValue().in(alliance);

            Pose2d currentPose = drivetrainIO.inputs.position;
            Pose2d cameraFieldRelative = getCameraPositionFieldRelative(cameraOffsetFromRobot.toPose2d(), currentPose);

            Pose2d aprilTagPose = aprilTagPosition.toPose2d();
            Pose2d aprilTagCameraRelative = getAprilTagCameraRelative(cameraFieldRelative, aprilTagPose);

            double directionToTag = aprilTagCameraRelative.getRotation().getRadians();
            double planarDistanceToTag = aprilTagCameraRelative.getTranslation().getNorm();
            double geodesicDistanceToTag = Math.hypot(
                planarDistanceToTag,
                Math.abs(cameraOffsetFromRobot.getZ() - aprilTagPosition.getTranslation().getZ()));

            double cameraHeadingDifference = MathUtil.angleModulus(cameraFieldRelative.getRotation().getRadians() - directionToTag);
            double tagHeadingDifference = MathUtil.angleModulus(aprilTagPose.getRotation().getRadians() + Math.PI - directionToTag);

            if (Math.abs(cameraHeadingDifference) <= CAMERA_CONSTANTS.horizontalFov().in(Units.Radians) / 2
                && geodesicDistanceToTag <= CAMERA_SIM_RANGE
                && Math.abs(tagHeadingDifference) < Math.PI / 2) {
                rawFiducialData.add(
                    new RawFiducialData(
                        entry.getKey(),
                        geodesicDistanceToTag,
                        Math.toDegrees(cameraHeadingDifference),
                        Timer.getFPGATimestamp()));
            }
        }

        return rawFiducialData.toArray(RawFiducialData[]::new);
    }
}
