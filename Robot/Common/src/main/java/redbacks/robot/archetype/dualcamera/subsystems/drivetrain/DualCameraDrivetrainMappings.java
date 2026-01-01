package redbacks.robot.archetype.dualcamera.subsystems.drivetrain;

import arachne4.lib.scheduler.SchedulerProvider;
import arachne4.lib.scheduler.mappings.ButtonMapping;
import redbacks.robot.subsystems.drivetrain.CommonDrivetrainMappings;

public class DualCameraDrivetrainMappings extends CommonDrivetrainMappings {
    public DualCameraDrivetrainMappings(SchedulerProvider schedulerProvider) {
        super(schedulerProvider);
    }

    public final ButtonMapping snapToReefLeft = mapping(() -> controllers.driver.getXButton());
    public final ButtonMapping snapToReefRight = mapping(() -> controllers.driver.getBButton());
}
