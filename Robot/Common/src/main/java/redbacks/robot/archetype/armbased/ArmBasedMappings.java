package redbacks.robot.archetype.armbased;

import arachne4.lib.scheduler.SchedulerProvider;
import arachne4.lib.scheduler.mappings.ButtonMapping;
import arachne4.lib.scheduler.mappings.MappingManager;
import redbacks.robot.Controllers;

public class ArmBasedMappings extends MappingManager<Controllers> {
    public ArmBasedMappings(SchedulerProvider schedulerProvider) {
        super(schedulerProvider, Controllers.getInstance());
    }

    public final ButtonMapping takeAction = mapping(() -> Controllers.isTriggerPressed(controllers.driver.getRightTriggerAxis()));
}
