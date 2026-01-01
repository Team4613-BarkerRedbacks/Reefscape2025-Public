package redbacks.robot.archetype.dualcamera;

import redbacks.robot.archetype.dualcamera.subsystems.drivetrain.CameraIO;
import redbacks.robot.io.IOProvider;

public interface DualCameraIOProvider extends IOProvider {
    CameraIO getCameraIO();
}
