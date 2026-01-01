package redbacks.robot.archetype.dualcamera.subsystems.drivetrain;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.units.measure.Angle;

public interface DualCameraConstants {
    String inputsLoggingKey();

    Pose3d leftCameraOffsetFromRobot();
    Pose3d rightCameraOffsetFromRobot();

    Angle horizontalFov();

    double poseStdDevMetres();
}
