package redbacks.robot.archetype.armbased.subsystems.intake;

import arachne4.lib.scheduler.SchedulerProvider;
import arachne4.lib.scheduler.mappings.ButtonMapping;
import arachne4.lib.scheduler.mappings.MappingManager;
import redbacks.robot.Controllers;

public class AlgaeShooterMappings extends MappingManager<Controllers> {
    public AlgaeShooterMappings(SchedulerProvider schedulerProvider) {
        super(schedulerProvider, Controllers.getInstance());
    }

    public final ButtonMapping outtake = mapping(() -> controllers.operator.getStartButton());
}
