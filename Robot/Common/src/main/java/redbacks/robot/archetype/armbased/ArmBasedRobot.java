package redbacks.robot.archetype.armbased;

import arachne4.lib.scheduler.SchedulerProvider;
import redbacks.robot.archetype.dualcamera.DualCameraRobot;

public abstract class ArmBasedRobot extends DualCameraRobot {
    private final ArmBasedMappings mappings = new ArmBasedMappings(this);

    public ArmBasedRobot(SchedulerProvider schedulerProvider) {
        super(schedulerProvider);
    }

    public abstract boolean armIsAtTarget();
    public abstract boolean isClimberEngaged();
}
