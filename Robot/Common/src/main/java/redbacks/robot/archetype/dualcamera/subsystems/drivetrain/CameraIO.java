package redbacks.robot.archetype.dualcamera.subsystems.drivetrain;

import org.littletonrobotics.junction.AutoLog;
import arachne4.lib.Constants;
import arachne4.lib.scheduler.Scheduler;
import edu.wpi.first.math.geometry.Pose2d;
import redbacks.lib.hardware.vision.limelight.MegatagData;
import redbacks.lib.hardware.vision.limelight.RawFiducialData;
import redbacks.lib.io.InputsProvider;

public abstract class CameraIO extends InputsProvider<CameraInputsAutoLogged> {
    private static final DualCameraConstants CAMERA_CONSTANTS = Constants.get(DualCameraConstants.class);

    @AutoLog
    public static class CameraInputs {
        public MegatagData leftMegatag = new MegatagData(new Pose2d(), 0, 0, 0, 0);
        public MegatagData leftMegatag2 = new MegatagData(new Pose2d(), 0, 0, 0, 0);
        public MegatagData rightMegatag = new MegatagData(new Pose2d(), 0, 0, 0, 0);
        public MegatagData rightMegatag2 = new MegatagData(new Pose2d(), 0, 0, 0, 0);
        public RawFiducialData[] leftRawFiducialData = new RawFiducialData[0];
        public RawFiducialData[] rightRawFiducialData = new RawFiducialData[0];
    }

    public CameraIO(Scheduler scheduler) {
        super(scheduler, CAMERA_CONSTANTS.inputsLoggingKey(), new CameraInputsAutoLogged());
    }

    public static class Empty extends CameraIO {
        public Empty(Scheduler scheduler) {
            super(scheduler);
        }

        @Override
        public void updateInputs() {}
    }
}
