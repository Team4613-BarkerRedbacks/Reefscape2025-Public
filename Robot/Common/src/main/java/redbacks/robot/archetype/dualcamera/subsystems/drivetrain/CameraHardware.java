package redbacks.robot.archetype.dualcamera.subsystems.drivetrain;

import java.util.function.Supplier;
import arachne4.lib.Constants;
import arachne4.lib.math.geometry.FieldCoordinateSystem.CoordinateConvention;
import arachne4.lib.scheduler.SchedulerProvider;
import edu.wpi.first.wpilibj.Timer;
import redbacks.field.FieldLocations;
import redbacks.lib.hardware.vision.limelight.Limelight3G;
import redbacks.robot.archetype.dualcamera.DualCameraRobot;

public class CameraHardware extends CameraIO {
    private static final DualCameraConstants CAMERA_CONSTANTS = Constants.get(DualCameraConstants.class);

    private final Limelight3G leftCamera, rightCamera;
    private final Supplier<CoordinateConvention> coordinateConventionSupplier;

    public CameraHardware(SchedulerProvider schedulerProvider, DualCameraRobot robot) {
        super(schedulerProvider.getScheduler());

        this.coordinateConventionSupplier = robot::getCoordinateConvention;

        leftCamera = new Limelight3G(
            getScheduler(),
            FieldLocations.FIELD_COORDINATE_SYSTEM,
            "limelight-left",
            CAMERA_CONSTANTS.leftCameraOffsetFromRobot(),
            robot::getYawPositionAndVelocity);

        rightCamera = new Limelight3G(
            getScheduler(),
            FieldLocations.FIELD_COORDINATE_SYSTEM,
            "limelight-right",
            CAMERA_CONSTANTS.rightCameraOffsetFromRobot(),
            robot::getYawPositionAndVelocity);
    }

    @Override
    public void updateInputs() {
        inputs.leftMegatag = leftCamera.getMegatagEstimate(coordinateConventionSupplier.get()).orElse(null);
        inputs.leftMegatag2 = leftCamera.getMegatag2Estimate(coordinateConventionSupplier.get()).orElse(null);
        inputs.rightMegatag = rightCamera.getMegatagEstimate(coordinateConventionSupplier.get()).orElse(null);
        inputs.rightMegatag2 = rightCamera.getMegatag2Estimate(coordinateConventionSupplier.get()).orElse(null);

        inputs.leftRawFiducialData = leftCamera.getRawFiducials(
            inputs.leftMegatag != null ? inputs.leftMegatag.timestampSeconds() : Timer.getFPGATimestamp());

        inputs.rightRawFiducialData = rightCamera.getRawFiducials(
            inputs.rightMegatag != null ? inputs.rightMegatag.timestampSeconds() : Timer.getFPGATimestamp());
    }
}
