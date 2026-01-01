package redbacks.robot.willow;

import arachne4.lib.scheduler.SchedulerProvider;
import arachne4.lib.scheduler.mappings.MappingManager;
import redbacks.robot.Controllers;
import redbacks.robot.archetype.armbased.subsystems.arm.ArmMappings;
import redbacks.robot.archetype.armbased.subsystems.intake.AlgaeShooterMappings;
import redbacks.robot.archetype.armbased.subsystems.intake.IntakeMappings;
import redbacks.robot.archetype.dualcamera.subsystems.drivetrain.DualCameraDrivetrainMappings;

public class WillowMappings extends MappingManager<Controllers> {
    public WillowMappings(SchedulerProvider schedulerProvider) {
        super(schedulerProvider, Controllers.getInstance());

        new DualCameraDrivetrainMappings(schedulerProvider);
        new IntakeMappings(schedulerProvider);
        new AlgaeShooterMappings(schedulerProvider);
        new ArmMappings(schedulerProvider);
    }
}
